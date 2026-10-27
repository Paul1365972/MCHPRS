use mchprs_blocks::signal_strength::SignalStrength;
use mchprs_redpiler::behavior::{InputStrengths, Outcome, Pending};
use mchprs_redpiler::circuit::{Circuit, InputKinds, Link, NodeId};
use mchprs_redpiler::graph::NodeState;
use mchprs_redpiler::nodes::{Changes, Snapshot};
use mchprs_redstone::input::Input;
use mchprs_redstone::tick_queue::{PendingTick, TickPriority};
use mchprs_simulation::input::ApplyInputError;
use mchprs_simulation::readback::Readback;
use mchprs_simulation::stepper;
use mchprs_simulation::ticks::{settle_until_hit, Ran, SimulationError};
use mchprs_simulation::watch::Watch;
use mchprs_simulation::{Capabilities, ChangeScope, End, Running, Simulation};
use std::collections::{BTreeMap, BTreeSet};
use std::mem;

#[derive(Debug)]
pub struct PhaseEngine {
    circuit: Circuit,
    input_kinds: InputKinds,
    states: Vec<NodeState>,
    scheduled_ticks: Vec<Option<u64>>,
    queues_by_tick: BTreeMap<(u64, TickPriority), Vec<NodeId>>,
    ticks: u64,
    changed: Vec<bool>,
    played_note: Vec<bool>,
}

impl PhaseEngine {
    pub fn new(circuit: &Circuit) -> PhaseEngine {
        let initial = circuit.initial();
        let mut engine = PhaseEngine {
            circuit: circuit.clone(),
            input_kinds: circuit.input_kinds(),
            states: initial.states,
            scheduled_ticks: vec![None; circuit.len()],
            queues_by_tick: BTreeMap::new(),
            ticks: 0,
            changed: vec![false; circuit.len()],
            played_note: vec![false; circuit.len()],
        };
        for (node, tick) in initial.pending_ticks {
            engine.schedule(node, tick);
        }
        engine
    }

    pub fn complete_snapshot(&self) -> Snapshot {
        let queues = self.queues_by_tick.iter();
        let pending_ticks = queues.flat_map(|(&(scheduled, priority), nodes)| {
            let delay = (scheduled - self.ticks) as u32;
            let tick = PendingTick { delay, priority };
            nodes.iter().map(move |&node| (node, tick))
        });
        Snapshot {
            states: self.states.clone(),
            pending_ticks: pending_ticks.collect(),
        }
    }

    fn run_tick(&mut self) {
        self.ticks += 1;
        for priority in TickPriority::ALL {
            let nodes = self.queues_by_tick.remove(&(self.ticks, priority));
            let nodes = nodes.unwrap_or_default();
            let outcomes: Vec<_> = nodes
                .iter()
                .map(|&node| (node, self.tick_outcome(node)))
                .collect();
            for node in nodes {
                self.scheduled_ticks[node.index()].take_if(|scheduled| *scheduled == self.ticks);
            }
            self.step(outcomes);
        }
    }

    fn step(&mut self, outcomes: Vec<(NodeId, Outcome)>) {
        let mut reached = BTreeSet::new();
        for (node, outcome) in outcomes {
            let old = self.states[node.index()].power;
            let new = outcome.state.power;
            self.set(node, outcome);
            let links = self.circuit.outputs(node).iter();
            let changed = links.filter(|link| carried(old, link) != carried(new, link));
            reached.extend(changed.map(|link| link.target));
        }
        let updated: Vec<_> = reached
            .into_iter()
            .map(|node| (node, self.update_outcome(node)))
            .collect();
        for (node, outcome) in updated {
            debug_assert!(
                self.circuit.outputs(node).is_empty()
                    || outcome.state.power == self.states[node.index()].power,
                "an update changes the power of a node that has outgoing links"
            );
            self.set(node, outcome);
        }
    }

    fn tick_outcome(&self, node: NodeId) -> Outcome {
        let kind = &self.circuit.node(node).kind;
        kind.tick(self.states[node.index()], self.inputs(node))
    }

    fn update_outcome(&self, node: NodeId) -> Outcome {
        let kind = &self.circuit.node(node).kind;
        let state = self.states[node.index()];
        kind.update(state, self.inputs(node), self.pending(node))
    }

    fn inputs(&self, node: NodeId) -> InputStrengths {
        let mut inputs = InputStrengths::default();
        for link in self.circuit.inputs(node) {
            let power = self.states[link.source.index()].power;
            inputs.raise(link.kind, carried(power, link));
        }
        inputs
    }

    fn pending(&self, node: NodeId) -> Pending {
        match self.scheduled_ticks[node.index()] {
            None => Pending::None,
            Some(scheduled) if scheduled == self.ticks => Pending::ThisTick,
            Some(_) => Pending::Later,
        }
    }

    fn set(&mut self, node: NodeId, outcome: Outcome) {
        let index = node.index();
        let old = mem::replace(&mut self.states[index], outcome.state);
        self.changed[index] |= old.shown() != outcome.state.shown();
        if let Some(tick) = outcome.schedule {
            self.schedule(node, tick);
        }
        self.played_note[index] |= outcome.plays_note;
    }

    fn schedule(&mut self, node: NodeId, tick: PendingTick) {
        let scheduled = self.ticks + u64::from(tick.delay);
        let queue = self.queues_by_tick.entry((scheduled, tick.priority));
        queue.or_default().push(node);
        self.scheduled_ticks[node.index()] = Some(scheduled);
    }

    fn is_idle(&self) -> bool {
        self.queues_by_tick.is_empty()
    }
}

impl Simulation<NodeId> for PhaseEngine {
    fn capabilities(&self) -> Capabilities {
        Capabilities {
            breakpoints: false,
            settling: true,
            write_back: true,
        }
    }

    fn ticks(&self) -> u64 {
        self.ticks
    }

    fn run(&mut self, ticks: u64) -> Result<Ran, SimulationError> {
        for _ in 0..ticks {
            self.run_tick();
        }
        Ok(Ran { ticks, stop: None })
    }

    fn settle(&mut self, limit: u64) -> Result<Ran, SimulationError> {
        Ok(settle_until_hit(self, limit, Self::is_idle, |engine| {
            engine.run_tick();
            None
        }))
    }

    fn apply_input(&mut self, node: NodeId, input: Input) -> Result<(), ApplyInputError> {
        let input = self.input_kinds.accept(node, input)?;
        let applied = input.apply(self.states[node.index()], self.pending(node));
        self.step(vec![(node, applied)]);
        Ok(())
    }

    fn watch(&mut self, _: Watch<NodeId>) -> Result<(), SimulationError> {
        Ok(())
    }

    fn show(&mut self, scope: ChangeScope, changes: &mut Changes) -> Result<(), SimulationError> {
        for node in self.circuit.ids() {
            let index = node.index();
            if scope == ChangeScope::Observed && !self.circuit.node(node).observed {
                continue;
            }
            if mem::take(&mut self.changed[index]) {
                changes.states.push((node, self.states[index]));
            }
            if mem::take(&mut self.played_note[index]) {
                changes.played_note_blocks.push(node);
            }
        }
        Ok(())
    }

    fn read(&mut self) -> Result<Readback<Snapshot>, SimulationError> {
        Ok(Readback::Complete(self.complete_snapshot()))
    }

    fn stop(mut self: Box<Self>) -> Result<End<NodeId>, SimulationError> {
        let mut changes = Changes::default();
        self.show(ChangeScope::Observed, &mut changes)?;
        Ok(End {
            changes,
            state: Readback::Complete(self.complete_snapshot()),
        })
    }

    fn start(self: Box<Self>) -> Result<Box<dyn Running<NodeId>>, SimulationError> {
        stepper::start(self, "phase")
    }
}

fn carried(power: SignalStrength, link: &Link) -> SignalStrength {
    power.saturating_sub(link.weight)
}
