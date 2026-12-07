use anyhow::ensure;
use mchprs_redstone::input::Input;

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
    ApplyInput {
        node: u32,
        input: Input,
        contents: Contents,
    },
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
    pack(
        Opcode::Target,
        Contents::None,
        ModeKind::Paused,
        InputKind::Set,
        0,
        argument,
    )
}

impl Request {
    pub fn contents(self) -> Contents {
        match self {
            Request::Read(contents) | Request::ApplyInput { contents, .. } => contents,
            Request::Run(_) => Contents::None,
        }
    }

    pub fn encode(self) -> u64 {
        let contents = self.contents();
        match self {
            Request::Read(_) => pack(
                Opcode::Read,
                contents,
                ModeKind::Paused,
                InputKind::Set,
                0,
                0,
            ),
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
                pack(Opcode::Run, contents, kind, InputKind::Set, 0, count)
            }
            Request::ApplyInput { node, input, .. } => {
                let (kind, value) = match input {
                    Input::Set(strength) => (InputKind::Set, strength.get()),
                    Input::Toggle => (InputKind::Toggle, 0),
                    Input::Press => (InputKind::Press, 0),
                    Input::Touch(touched) => (InputKind::Touch, u8::from(touched)),
                };
                pack(
                    Opcode::ApplyInput,
                    contents,
                    ModeKind::Paused,
                    kind,
                    value,
                    u64::from(node),
                )
            }
        }
    }
}

fn pack(
    opcode: Opcode,
    contents: Contents,
    mode: ModeKind,
    input_kind: InputKind,
    input_value: u8,
    argument: u64,
) -> u64 {
    assert!(
        argument < 1 << ARGUMENT_BITS,
        "argument exceeds {ARGUMENT_BITS} bits"
    );
    u64::from(opcode as u8) << OPCODE_SHIFT
        | u64::from(contents as u8) << CONTENTS_SHIFT
        | u64::from(mode as u8) << MODE_SHIFT
        | u64::from(input_kind as u8) << INPUT_KIND_SHIFT
        | u64::from(input_value & 0x0f) << INPUT_VALUE_SHIFT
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

pub fn package_definitions() -> String {
    format!(
        "    localparam int COUNT_BITS = {COUNT_BITS};\n    \
         localparam int ARGUMENT_BITS = {ARGUMENT_BITS};\n    \
         localparam int HEADER_WORDS = {HEADER_WORDS};\n\
         \n    \
         typedef enum logic [1:0] {{\n        \
             OP_READ = 2'd{op_read},\n        \
             OP_RUN = 2'd{op_run},\n        \
             OP_APPLY_INPUT = 2'd{op_apply_input},\n        \
             OP_TARGET = 2'd{op_target}\n    \
         }} opcode_t;\n\
         \n    \
         typedef enum logic [1:0] {{\n        \
             CONTENTS_NONE = 2'd{c_none},\n        \
             CONTENTS_SHOWN = 2'd{c_shown},\n        \
             CONTENTS_ALL = 2'd{c_all}\n    \
         }} contents_t;\n\
         \n    \
         typedef enum logic [1:0] {{\n        \
             MODE_PAUSED = 2'd{m_paused},\n        \
             MODE_UNLIMITED = 2'd{m_unlimited},\n        \
             MODE_COUNTED = 2'd{m_counted},\n        \
             MODE_PERIODIC = 2'd{m_periodic}\n    \
         }} mode_t;\n\
         \n    \
         typedef enum logic [1:0] {{\n        \
             INPUT_SET = 2'd{i_set},\n        \
             INPUT_TOGGLE = 2'd{i_toggle},\n        \
             INPUT_PRESS = 2'd{i_press},\n        \
             INPUT_TOUCH = 2'd{i_touch}\n    \
         }} input_kind_t;\n\
         \n    \
         typedef struct packed {{\n        \
             input_kind_t kind;\n        \
             logic [3:0] value;\n    \
         }} input_t;\n\
         \n    \
         typedef struct packed {{\n        \
             logic [ARGUMENT_BITS-1:0] argument;\n        \
             logic [3:0] input_value;\n        \
             input_kind_t input_kind;\n        \
             mode_t mode;\n        \
             contents_t contents;\n        \
             opcode_t opcode;\n    \
         }} request_t;\n",
        op_read = Opcode::Read as u8,
        op_run = Opcode::Run as u8,
        op_apply_input = Opcode::ApplyInput as u8,
        op_target = Opcode::Target as u8,
        c_none = Contents::None as u8,
        c_shown = Contents::Shown as u8,
        c_all = Contents::All as u8,
        m_paused = ModeKind::Paused as u8,
        m_unlimited = ModeKind::Unlimited as u8,
        m_counted = ModeKind::Counted as u8,
        m_periodic = ModeKind::Periodic as u8,
        i_set = InputKind::Set as u8,
        i_toggle = InputKind::Toggle as u8,
        i_press = InputKind::Press as u8,
        i_touch = InputKind::Touch as u8,
    )
}
