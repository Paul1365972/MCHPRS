mod openxc7;
mod pll;
mod serial;

use crate::build_files::{source, Build, SourceFile};
use crate::cache;
use crate::link::Link;
use crate::progress::Progress;
use crate::protocol;
use crate::targets::{ClockPace, Session, Target, TARGET_GROUP};
use anyhow::{ensure, Context};
use mchprs_simulation::backend::CompileError;
use mchprs_syntax::flag::{Flag, FlagValues};
use openxc7::Summary;
use pll::{Pll, PllSetting};
use serial::SerialLink;
use std::path::Path;
use tracing::info;

const PORT: Flag = Flag::valued(
    "port",
    "path",
    "The serial port of the board, if more than one is attached",
);

const BOARD_PACKAGE: &str = "board_pkg.sv";

const SOURCES: [SourceFile; 6] = [
    source!("link/bytes.sv"),
    source!("targets/basys3/uart_rx.sv"),
    source!("targets/basys3/uart_tx.sv"),
    source!("targets/basys3/pll.sv"),
    source!("targets/basys3/seven_segment.sv"),
    source!("targets/basys3/basys3.sv"),
];

struct Board {
    part: &'static str,
    chip_database_device: &'static str,
    prjxray_family: &'static str,
    slices: u32,
    oscillator_hertz: u32,
    pll: Pll,
    openfpgaloader_board: &'static str,
    usb_manufacturer: &'static str,
    serial_interface_number: u8,
    baud: u32,
    top_module: &'static str,
    constraints: SourceFile<'static>,
}

const BOARD: Board = Board {
    part: "xc7a35tcpg236-1",
    // The XC7A35T uses the XC7A50T die.
    chip_database_device: "xc7a50t",
    prjxray_family: "artix7",
    // DS180 (XC7A35T slices) and Basys 3 reference manual (oscillator).
    slices: 5_200,
    oscillator_hertz: 100_000_000,
    pll: Pll {
        // With input dividers 3, 4 and 5, VCO runs at 1600, 1200 and 960 MHz.
        multiplier: 48,
        // DS181 v1.27.1 speed grade -1: Table 38 (PLL) and Table 32 (BUFG).
        vco_hertz: 800_000_000..=1_600_000_000,
        phase_detector_hertz: 19_000_000..=450_000_000,
        global_buffer_maximum_hertz: 464_000_000,
    },
    openfpgaloader_board: "basys3",
    usb_manufacturer: "Digilent",
    // FT2232HQ channel 0 is JTAG; channel 1 is UART.
    serial_interface_number: 1,
    // 100 MHz / 25 = 4 Mbaud = FT2232HQ 12 MHz / 3.
    baud: 4_000_000,
    top_module: "basys3",
    constraints: source!("targets/basys3/basys3.xdc"),
};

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

    fn bring_up(
        &self,
        build: &mut Build,
        flags: &FlagValues,
        progress: &mut Progress,
    ) -> Result<Session, CompileError> {
        let port_path = flags.text(&PORT).map(Path::new);

        progress.start("Finding board")?;
        let port = serial::find_port(&BOARD, port_path).map_err(failed)?;
        let mut link = SerialLink::open(&port.path, BOARD.baud)
            .with_context(|| format!("could not open {}", port.path.display()))
            .map_err(CompileError::Failed)?;
        openxc7::detect(&BOARD, &port, build.directory(), progress)?;

        let package_text = board_package(&BOARD);
        let package = SourceFile {
            path: BOARD_PACKAGE,
            text: &package_text,
        };
        build
            .add_sources([package].into_iter().chain(SOURCES))
            .and_then(|()| build.add_files([BOARD.constraints]))
            .context("could not write Basys 3 sources")
            .map_err(CompileError::Failed)?;

        let build_id = build.id();
        let finished_build = cache::root()
            .map_err(CompileError::Failed)?
            .join("basys3")
            .join(BOARD.part)
            .join(format!("{build_id:08x}"));
        if !finished_build.is_dir() {
            progress.start("Composing tick")?;
            build.compose_tick(progress)?;
            openxc7::build(build, &BOARD, progress)?;
            cache::store(&finished_build, build.directory(), &openxc7::FINISHED_BUILD)
                .with_context(|| format!("could not cache {}", finished_build.display()))
                .map_err(CompileError::Failed)?;
        }
        let summary = Summary::read(&finished_build)?;
        info!(
            "design takes {} LUTs and {} flip-flops in {} slices, of which the {} has {}",
            summary.luts, summary.flip_flops, summary.slices, BOARD.part, BOARD.slices
        );

        progress.start("Programming")?;
        let bitstream = finished_build.join(openxc7::BITSTREAM);
        openxc7::program(&bitstream, &BOARD, &port, build.directory(), progress)?;
        link.discard_received().map_err(failed)?;

        progress.start("Setting clock")?;
        let setting = fastest_setting(&BOARD, summary.fmax_hertz)?;
        let clock_hertz = BOARD.pll.output_hertz(setting, BOARD.oscillator_hertz);
        info!(
            "The circuit reaches {:.3} MHz and is clocked at {:.3} MHz",
            summary.fmax_hertz / 1e6,
            clock_hertz / 1e6
        );
        configure_clock(&mut link, setting, build_id).map_err(CompileError::Failed)?;

        Ok(Session {
            build_id,
            link: Box::new(link),
            clock_hertz,
            clock_pace: ClockPace::RealTime,
            keep_build_dir: false,
        })
    }
}

fn board_package(board: &Board) -> String {
    let oscillator_hertz = board.oscillator_hertz;
    let setting = board
        .pll
        .fastest_setting(oscillator_hertz, oscillator_hertz.into())
        .expect("board PLL reaches oscillator frequency");
    let pll_defs = pll::package_definitions();
    format!(
        "package board_pkg;\n    \
         localparam int OSCILLATOR_HERTZ = {oscillator_hertz};\n    \
         localparam int BAUD = {};\n    \
         localparam int PLL_MULTIPLIER = {};\n    \
         localparam int PLL_INPUT_DIVIDER = {};\n    \
         localparam int PLL_OUTPUT_DIVIDER = {};\n\
         {pll_defs}\
         endpackage\n",
        board.baud, board.pll.multiplier, setting.input_divider, setting.output_divider
    )
}

fn fastest_setting(board: &Board, hertz: f64) -> Result<PllSetting, CompileError> {
    board
        .pll
        .fastest_setting(board.oscillator_hertz, hertz)
        .ok_or_else(|| {
            let megahertz = hertz / 1e6;
            CompileError::Unsupported(format!(
                "the PLL of the board has no setting as slow as {megahertz:.3} MHz"
            ))
        })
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

fn failed(error: impl Into<anyhow::Error>) -> CompileError {
    CompileError::Failed(error.into())
}
