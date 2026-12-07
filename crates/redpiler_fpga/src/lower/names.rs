use crate::build_files::{source, SourceFile};
use strum::{Display, VariantArray};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, Display, VariantArray)]
#[strum(serialize_all = "snake_case")]
pub enum NodeModule {
    BinaryInput,
    StrengthInput,
    Button,
    Plate,
    Torch,
    Repeater,
    RepeaterPrioritized,
    RepeaterPrioritizedPulseFree,
    ComparatorOneBit,
    Comparator,
    Lamp,
    Trapdoor,
    RedstoneWire,
    NoteBlock,
}

impl NodeModule {
    pub fn source(self) -> SourceFile<'static> {
        match self {
            Self::BinaryInput => source!("nodes/binary_input.sv"),
            Self::StrengthInput => source!("nodes/strength_input.sv"),
            Self::Button => source!("nodes/button.sv"),
            Self::Plate => source!("nodes/plate.sv"),
            Self::Torch => source!("nodes/torch.sv"),
            Self::Repeater => source!("nodes/repeater.sv"),
            Self::RepeaterPrioritized => source!("nodes/repeater_prioritized.sv"),
            Self::RepeaterPrioritizedPulseFree => {
                source!("nodes/repeater_prioritized_pulse_free.sv")
            }
            Self::ComparatorOneBit => source!("nodes/comparator_one_bit.sv"),
            Self::Comparator => source!("nodes/comparator.sv"),
            Self::Lamp => source!("nodes/lamp.sv"),
            Self::Trapdoor => source!("nodes/trapdoor.sv"),
            Self::RedstoneWire => source!("nodes/redstone_wire.sv"),
            Self::NoteBlock => source!("nodes/note_block.sv"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, Display)]
#[strum(serialize_all = "SCREAMING_SNAKE_CASE")]
pub enum Parameter {
    Powered,
    Strength,
    High,
    Locked,
    Touched,
    Delay,
    PendingDelay,
    Pulsing,
    Subtract,
    FarValid,
    Far,
    Fires,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, Display)]
#[strum(serialize_all = "snake_case")]
pub enum FiringPort {
    Firing,
    FiringOff,
    FiringOn,
    FiringPulse,
    TickStart,
}
