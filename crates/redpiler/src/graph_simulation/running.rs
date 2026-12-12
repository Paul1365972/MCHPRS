use super::block_map::BlockMap;
use crate::circuit::NodeId;
use mchprs_blocks::BlockPos;
use mchprs_redstone::input::InputError;
use mchprs_simulation::block_changes::BlockChanges;
use mchprs_simulation::ticks::SimulationError;
use mchprs_simulation::{Capabilities, Command, End, Event, Running, Update};
use std::mem;

/// A circuit's running simulation, addressed by the positions of its blocks. An input at a
/// position without a component is refused at once.
pub(super) struct GraphRunning {
    running: Box<dyn Running<NodeId>>,
    blocks: BlockMap,
    refused: Vec<BlockPos>,
    ticks: u64,
    behind: bool,
}

impl GraphRunning {
    pub(super) fn new(
        running: Box<dyn Running<NodeId>>,
        blocks: BlockMap,
        ticks: u64,
    ) -> GraphRunning {
        GraphRunning {
            running,
            blocks,
            refused: Vec::new(),
            ticks,
            behind: false,
        }
    }

    fn on_blocks(&mut self, update: Option<Update<NodeId>>) -> Update<BlockPos> {
        let refused = mem::take(&mut self.refused).into_iter();
        let mut events: Vec<_> = refused
            .map(|pos| Event::Refused(pos, InputError::NotAnInput))
            .collect();
        let mut changes = BlockChanges::default();
        if let Some(update) = update {
            self.blocks.record(&update.changes, &mut changes);
            self.ticks = update.ticks;
            self.behind = update.behind;
            events.extend(update.events.into_iter().filter_map(|event| {
                Some(match event {
                    Event::RunFinished => Event::RunFinished,
                    Event::RunInterrupted => Event::RunInterrupted,
                    Event::Halted(hit) => Event::Halted(hit),
                    Event::Refused(node, error) => {
                        Event::Refused(self.blocks.position(node)?, error)
                    }
                    Event::Shown(scope) => Event::Shown(scope),
                })
            }));
        }
        Update {
            changes,
            ticks: self.ticks,
            events,
            behind: self.behind,
        }
    }
}

impl Running<BlockPos> for GraphRunning {
    fn capabilities(&self) -> Capabilities {
        self.running.capabilities()
    }

    fn send(&mut self, command: Command<BlockPos>) {
        let command = match command {
            Command::Pause => Command::Pause,
            Command::Run(run) => Command::Run(run),
            Command::ApplyInput(pos, input) => match self.blocks.node_at(pos) {
                Some(node) => Command::ApplyInput(node, input),
                None => return self.refused.push(pos),
            },
            Command::Watch(watch) => Command::Watch(self.blocks.watch(watch)),
            Command::Show(scope) => Command::Show(scope),
        };
        self.running.send(command);
    }

    fn poll(&mut self) -> Result<Option<Update<BlockPos>>, SimulationError> {
        let update = self.running.poll()?;
        if update.is_none() && self.refused.is_empty() {
            return Ok(None);
        }
        Ok(Some(self.on_blocks(update)))
    }

    fn wait(&mut self) -> Result<Update<BlockPos>, SimulationError> {
        let update = match self.refused.is_empty() {
            true => Some(self.running.wait()?),
            false => None,
        };
        Ok(self.on_blocks(update))
    }

    fn stop(self: Box<Self>) -> Result<End<BlockPos>, SimulationError> {
        let GraphRunning {
            running,
            mut blocks,
            ..
        } = *self;
        Ok(blocks.end(running.stop()?))
    }
}
