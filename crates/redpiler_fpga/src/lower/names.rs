use strum::Display;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, Display)]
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
pub enum Strobe {
    Firing,
    FiringOff,
    FiringOn,
    FiringPulse,
    TickStart,
}
