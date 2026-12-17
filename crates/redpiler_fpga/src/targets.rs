mod basys3;
mod verilator;
mod xrt;

use crate::build_files::{Build, SourceFile};
use crate::link::Link;
use crate::progress::Progress;
use mchprs_simulation::backend::CompileError;
use mchprs_syntax::flag::{Flag, FlagValues};

pub const TARGET_GROUP: &str = "target";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClockPace {
    RealTime,
    Simulated,
}

pub struct Session {
    pub link: Box<dyn Link>,
    pub clock_hertz: f64,
    pub clock_pace: ClockPace,
    pub keep_build_dir: bool,
}

pub trait Target: Sync {
    fn switch(&self) -> Flag;

    fn flags(&self) -> &'static [Flag] {
        &[]
    }

    fn stages(&self) -> &'static [&'static str];

    fn sources(&self) -> &'static [SourceFile];

    fn bring_up(
        &self,
        build: &Build,
        flags: &FlagValues,
        progress: &mut Progress,
    ) -> Result<Session, CompileError>;
}

pub const DEFAULT_TARGET: &dyn Target = &basys3::Basys3;
pub const TARGETS: &[&dyn Target] = &[&basys3::Basys3, &verilator::Verilator, &xrt::Xrt];
