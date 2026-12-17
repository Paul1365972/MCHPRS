use anyhow::ensure;
use mchprs_redstone::input::Input;

// rtl/pkg.sv holds the same sizes, numbers and field order.

// Wider counters lengthen the carry chain on BatPU-1; 40 bits is ~1.1e12 ticks per run.
pub const COUNT_BITS: u32 = 40;
pub const MAX_COUNT: u64 = (1 << COUNT_BITS) - 1;
pub const HEADER_WORDS: usize = 3;
// sequencer.sv counts a period down from its start to 0 and restarts it in the clock after.
const PERIOD_RESTART_CLOCKS: u64 = 2;

const OPCODE_SHIFT: u32 = 0;
const CONTENTS_SHIFT: u32 = 2;
const MODE_SHIFT: u32 = 4;
const INPUT_KIND_SHIFT: u32 = 6;
const INPUT_VALUE_SHIFT: u32 = 8;
const ARGUMENT_SHIFT: u32 = 12;
const ARGUMENT_BITS: u32 = 64 - ARGUMENT_SHIFT;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum Opcode {
    Read = 0,
    Run = 1,
    ApplyInput = 2,
    Target = 3,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Contents {
    None = 0,
    Shown = 1,
    All = 2,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum ModeKind {
    Paused = 0,
    Unlimited = 1,
    Counted = 2,
    Periodic = 3,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum InputKind {
    Set = 0,
    Toggle = 1,
    Press = 2,
    Touch = 3,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Paused,
    Unlimited,
    Counted { ticks: u64 },
    Periodic { clocks_per_tick: u64 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request {
    Read(Contents),
    Run(Mode),
    ApplyInput { node: u32, input: Input },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    pub build_id: u32,
    pub ticks: u64,
}

impl Mode {
    pub fn counted(ticks: u64) -> anyhow::Result<Mode> {
        ensure!(
            ticks <= MAX_COUNT,
            "the board runs at most {MAX_COUNT} ticks at once"
        );
        Ok(Mode::Counted { ticks })
    }
}

pub fn encode_target(argument: u64) -> u64 {
    pack(Opcode::Target, Contents::None, argument)
}

impl Request {
    pub fn contents(self) -> Contents {
        match self {
            Request::Read(contents) => contents,
            Request::Run(_) => Contents::None,
            Request::ApplyInput { .. } => Contents::Shown,
        }
    }

    pub fn encode(self) -> u64 {
        let contents = self.contents();
        match self {
            Request::Read(_) => pack(Opcode::Read, contents, 0),
            Request::Run(mode) => {
                let (kind, count) = match mode {
                    Mode::Paused => (ModeKind::Paused, 0),
                    Mode::Unlimited => (ModeKind::Unlimited, 0),
                    Mode::Counted { ticks } => (ModeKind::Counted, ticks),
                    Mode::Periodic {
                        clocks_per_tick: ..=1,
                    } => (ModeKind::Unlimited, 0),
                    Mode::Periodic { clocks_per_tick } => {
                        (ModeKind::Periodic, clocks_per_tick - PERIOD_RESTART_CLOCKS)
                    }
                };
                assert!(count <= MAX_COUNT, "{self:?} exceeds COUNT_BITS");
                pack(Opcode::Run, contents, count) | u64::from(kind as u8) << MODE_SHIFT
            }
            Request::ApplyInput { node, input } => {
                let (kind, value) = match input {
                    Input::Set(strength) => (InputKind::Set, strength.get()),
                    Input::Toggle => (InputKind::Toggle, 0),
                    Input::Press => (InputKind::Press, 0),
                    Input::Touch(touched) => (InputKind::Touch, u8::from(touched)),
                };
                pack(Opcode::ApplyInput, contents, node.into())
                    | u64::from(kind as u8) << INPUT_KIND_SHIFT
                    | u64::from(value) << INPUT_VALUE_SHIFT
            }
        }
    }
}

fn pack(opcode: Opcode, contents: Contents, argument: u64) -> u64 {
    assert!(
        argument < 1 << ARGUMENT_BITS,
        "argument exceeds {ARGUMENT_BITS} bits"
    );
    u64::from(opcode as u8) << OPCODE_SHIFT
        | u64::from(contents as u8) << CONTENTS_SHIFT
        | argument << ARGUMENT_SHIFT
}

impl Header {
    pub fn decode([build_id, ticks_low, ticks_high]: [u32; HEADER_WORDS]) -> Header {
        Header {
            build_id,
            ticks: u64::from(ticks_low) | u64::from(ticks_high) << 32,
        }
    }
}
