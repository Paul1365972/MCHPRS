use crate::ticks::SimulationError;
use mchprs_redstone::input::InputError;

#[derive(Debug, thiserror::Error)]
pub enum ApplyInputError {
    #[error("the component {0}")]
    Refused(#[from] InputError),
    #[error(transparent)]
    Simulation(#[from] SimulationError),
}
