mod cache;
mod openxc7;
mod pll;
mod serial;

use crate::build_files::{source, Build, SourceFile};
use crate::link::Link;
use crate::progress::Progress;
use crate::protocol;
use crate::targets::{ClockPace, Session, Target, TARGET_GROUP};
use anyhow::{ensure, Context};
use mchprs_simulation::backend::CompileError;
use mchprs_syntax::flag::{Flag, FlagValues};
use openxc7::Summary;
use pll::PllSetting;
use serial::SerialLink;
use std::path::Path;
use tracing::info;

const PORT: Flag = Flag::valued(
    "port",
    "path",
    "The serial port of the board, if more than one is attached",
);

const SOURCES: &[SourceFile] = &[
    source!("targets/basys3", "board_pkg.sv"),
    source!("link", "bytes.sv"),
    source!("targets/basys3", "uart_rx.sv"),
    source!("targets/basys3", "uart_tx.sv"),
    source!("targets/basys3", "pll.sv"),
    source!("targets/basys3", "seven_segment.sv"),
    source!("targets/basys3", "basys3.sv"),
];

pub struct Basys3;

impl Target for Basys3 {
    fn switch(&self) -> Flag {
        Flag::switch(
            "basys3",
            None,
            "Run the circuit on a Digilent Basys 3 board",
        )
        .excluding_others_of(TARGET_GROUP)
    }

    fn flags(&self) -> &'static [Flag] {
        &[PORT]
    }

    fn stages(&self) -> &'static [&'static str] {
        &[
            "Finding board",
            "Composing tick",
            "Synthesizing",
            "Placing and routing",
            "Writing bitstream",
            "Programming",
            "Setting clock",
        ]
    }

    fn sources(&self) -> &'static [SourceFile] {
        SOURCES
    }

    fn bring_up(
        &self,
        build: &Build,
        flags: &FlagValues,
        progress: &mut Progress,
    ) -> Result<Session, CompileError> {
        let port_path = flags.text(&PORT).map(Path::new);

        progress.start("Finding board")?;
        let port = serial::find_port(port_path)?;
        let mut link = SerialLink::open(&port.path)
            .with_context(|| format!("could not open {}", port.path.display()))?;
        openxc7::detect(&port, build.directory(), progress)?;

        let build_id = build.id();
        let finished_build = cache::root()?
            .join("basys3")
            .join(openxc7::PART)
            .join(format!("{build_id:08x}"));
        if !finished_build.is_dir() {
            progress.start("Composing tick")?;
            build.compose_tick(progress)?;
            openxc7::build(build, progress)?;
            cache::store(&finished_build, build.directory(), &openxc7::FINISHED_BUILD)
                .with_context(|| format!("could not cache {}", finished_build.display()))?;
        }
        let summary = Summary::read(&finished_build)?;
        info!(
            "design takes {} LUTs and {} flip-flops in {} slices, of which the {} has {}",
            summary.luts,
            summary.flip_flops,
            summary.slices,
            openxc7::PART,
            openxc7::SLICES
        );

        progress.start("Programming")?;
        let bitstream = finished_build.join(openxc7::BITSTREAM);
        openxc7::program(&bitstream, &port, build.directory(), progress)?;
        link.discard_received()
            .context("could not discard what the board sent before")?;

        progress.start("Setting clock")?;
        let megahertz = summary.fmax_hertz / 1e6;
        let setting = PllSetting::fastest(summary.fmax_hertz).ok_or_else(|| {
            CompileError::Unsupported(format!(
                "the PLL of the board has no setting as slow as {megahertz:.3} MHz"
            ))
        })?;
        let clock_hertz = setting.output_hertz();
        info!(
            "The circuit reaches {megahertz:.3} MHz and is clocked at {:.3} MHz",
            clock_hertz / 1e6
        );
        configure_clock(&mut link, setting, build_id)?;

        Ok(Session {
            link: Box::new(link),
            clock_hertz,
            clock_pace: ClockPace::RealTime,
            keep_build_dir: false,
        })
    }
}

fn configure_clock(
    link: &mut SerialLink,
    setting: PllSetting,
    expected_build_id: u32,
) -> anyhow::Result<()> {
    let mut reply = [0u32; 1];
    link.send(protocol::encode_target(setting.target_argument()))
        .and_then(|()| link.receive(&mut reply))
        .context("the board did not lock its circuit clock")?;
    ensure!(
        reply[0] == expected_build_id,
        "the board answered clock setup with build {:08x}, not {:08x}",
        reply[0],
        expected_build_id
    );
    Ok(())
}
