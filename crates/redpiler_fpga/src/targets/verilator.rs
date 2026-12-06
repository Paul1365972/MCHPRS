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

const SOURCES: [SourceFile; 3] = [
    source!("link/bytes.sv"),
    source!("targets/verilator/top.sv"),
    source!("targets/verilator/transitions.vlt"),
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

    fn bring_up(
        &self,
        build: &mut Build,
        _: &FlagValues,
        progress: &mut Progress,
    ) -> Result<Session, CompileError> {
        build
            .add_sources(SOURCES)
            .context("could not write simulation sources")
            .map_err(CompileError::Failed)?;

        progress.start("Composing tick")?;
        build.compose_tick(progress)?;

        progress.start("Building simulation")?;
        let directory = build.directory();
        // Yosys emits the entire state vector on one line of transitions.v.
        let token_limit = i32::MAX.to_string();
        let mut verilator = Command::new("verilator");
        verilator
            .current_dir(directory)
            .args(["--binary", "-j", "0", "--assert", "-Wno-PROCASSINIT"])
            .args(["--preproc-token-limit", &token_limit])
            .args(["--top-module", "top", "-Mdir", OUTPUT, "-o", EXECUTABLE])
            .args(build.files());
        process::run(
            &mut verilator,
            &directory.join("verilator.log"),
            None,
            progress,
        )?;

        let executable = directory.join(OUTPUT).join(EXECUTABLE);
        let link = ProcessLink::spawn(&mut Command::new(&executable))
            .context("could not start simulation")
            .map_err(CompileError::Failed)?;
        Ok(Session {
            link: Box::new(link),
            clock_hertz: SIMULATED_CLOCK_HERTZ,
            clock_pace: ClockPace::Simulated,
            keep_build_dir: true,
        })
    }
}
