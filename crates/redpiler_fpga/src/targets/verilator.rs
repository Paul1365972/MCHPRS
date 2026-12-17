use crate::build_files::{source, Build, SourceFile};
use crate::link::ProcessLink;
use crate::process;
use crate::progress::Progress;
use crate::targets::{ClockPace, Session, Target, TARGET_GROUP};
use anyhow::Context;
use mchprs_simulation::backend::CompileError;
use mchprs_syntax::flag::{Flag, FlagValues};
use std::process::Command;

const OUTPUT: &str = "verilated";
const EXECUTABLE: &str = "simulation";
const SIMULATED_CLOCK_HERTZ: f64 = 100e6;

const SOURCES: &[SourceFile] = &[
    source!("link", "bytes.sv"),
    source!("targets/verilator", "top.sv"),
];

pub struct Verilator;

impl Target for Verilator {
    fn switch(&self) -> Flag {
        Flag::switch(
            "simulate",
            None,
            "Run the circuit in Verilator instead of on a board",
        )
        .excluding_others_of(TARGET_GROUP)
    }

    fn stages(&self) -> &'static [&'static str] {
        &["Composing tick", "Building simulation"]
    }

    fn sources(&self) -> &'static [SourceFile] {
        SOURCES
    }

    fn bring_up(
        &self,
        build: &Build,
        _: &FlagValues,
        progress: &mut Progress,
    ) -> Result<Session, CompileError> {
        progress.start("Composing tick")?;
        build.compose_tick(progress)?;

        progress.start("Building simulation")?;
        let directory = build.directory();
        let mut verilator = Command::new("verilator");
        verilator
            .current_dir(directory)
            .args(["--binary", "-j", "0", "--assert", "-Wno-PROCASSINIT"])
            .args(["--top-module", "top", "-Mdir", OUTPUT, "-o", EXECUTABLE])
            .args(build.sources());
        process::run(
            &mut verilator,
            &directory.join("verilator.log"),
            None,
            progress,
        )?;

        let executable = directory.join(OUTPUT).join(EXECUTABLE);
        let link = ProcessLink::spawn(&mut Command::new(&executable))
            .context("could not start simulation")?;
        Ok(Session {
            link: Box::new(link),
            clock_hertz: SIMULATED_CLOCK_HERTZ,
            clock_pace: ClockPace::Simulated,
            keep_build_dir: true,
        })
    }
}
