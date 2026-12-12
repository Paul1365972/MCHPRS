//! The sets only grow, so the sweeps terminate. Correlations between inputs are not tracked.
//!
//! A node without a pending tick whose input links each carry one strength is never updated: it
//! keeps its output, even where that disagrees with its inputs.

use crate::behavior::{AcceptedInput, InputStrengths, Outcome, Pending};
use crate::graph::{Graph, LinkKind, Node, NodeIdx, NodeKind};
use crate::wiring::{IncomingLink, Wiring};
use itertools::{iproduct, Itertools};
use mchprs_blocks::signal_strength::SignalStrength;
use mchprs_redstone::input::Input;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SSSet(u16);

impl SSSet {
    pub const ZERO: SSSet = SSSet(1);

    const EMPTY: SSSet = SSSet(0);

    pub fn singleton(ss: u8) -> SSSet {
        SSSet(1 << ss)
    }

    pub fn contains(self, ss: u8) -> bool {
        self.0 & (1 << ss) != 0
    }

    pub fn is_single(self) -> bool {
        self.0.is_power_of_two()
    }

    pub fn min(self) -> u8 {
        debug_assert!(self.0 != 0);
        self.0.trailing_zeros() as u8
    }

    pub fn max(self) -> u8 {
        debug_assert!(self.0 != 0);
        15 - self.0.leading_zeros() as u8
    }

    pub fn union(self, other: SSSet) -> SSSet {
        SSSet(self.0 | other.0)
    }

    /// The strengths the stronger of two inputs from these sets can have
    pub fn combine(self, other: SSSet) -> SSSet {
        let threshold = self.min().max(other.min());
        SSSet((self.0 | other.0) & !((1 << threshold) - 1))
    }

    pub fn decay(self, distance: u8) -> SSSet {
        if distance > 15 {
            return SSSet::ZERO;
        }
        SSSet((self.0 >> distance) | (self.min() < distance) as u16)
    }

    fn strengths(self) -> impl Iterator<Item = SignalStrength> {
        SignalStrength::all().filter(move |power| self.contains(power.get()))
    }

    pub fn two_strengths(self) -> Option<[SignalStrength; 2]> {
        self.strengths().collect_array()
    }

    fn with(self, power: SignalStrength) -> SSSet {
        self.union(SSSet::singleton(power.get()))
    }
}

pub struct SSSets(Vec<Option<SSSet>>);

impl SSSets {
    pub fn of(&self, node_idx: NodeIdx) -> SSSet {
        self.at(node_idx.index())
    }

    pub fn at(&self, index: usize) -> SSSet {
        self.0[index].expect("every node of the analyzed wiring has a set")
    }

    pub fn inputs(&self, graph: &Graph, node_idx: NodeIdx) -> InputSets {
        collect_inputs(graph, &self.0, node_idx)
    }
}

pub struct InputSets {
    pub default: SSSet,
    pub side: SSSet,
    pub each_link_fixed: bool,
}

impl InputSets {
    pub fn never_update(&self, node: &Node) -> bool {
        self.each_link_fixed && !node.is_input() && node.pending_tick.is_none()
    }

    pub fn each(&self) -> impl Iterator<Item = InputStrengths> + '_ {
        self.default.strengths().flat_map(move |default| {
            self.side
                .strengths()
                .map(move |side| InputStrengths { default, side })
        })
    }
}

pub fn ss_sets<W: Wiring>(wiring: &W) -> SSSets {
    let nodes: Vec<W::Id> = wiring.ids().collect();
    let mut sets = vec![None; wiring.index_bound()];
    let mut dirty = vec![true; wiring.index_bound()];
    for &id in &nodes {
        let node = wiring.node(id);
        let initial = match node.is_input() {
            true => input_strengths(node),
            false => SSSet::singleton(node.state.power.get()),
        };
        sets[W::index(id)] = Some(initial);
    }

    let mut changed = true;
    while changed {
        changed = false;
        for &id in &nodes {
            let index = W::index(id);
            if !dirty[index] {
                continue;
            }
            dirty[index] = false;

            let inputs = collect_inputs(wiring, &sets, id);
            let node = wiring.node(id);
            if inputs.never_update(node) {
                continue;
            }
            let old = sets[index].unwrap();
            let new = old.union(evaluate(node, &inputs));
            if new == old {
                continue;
            }
            sets[index] = Some(new);
            changed = true;

            for target in wiring.targets_of(id) {
                dirty[W::index(target)] = true;
            }
        }
    }

    SSSets(sets)
}

fn collect_inputs<W: Wiring>(wiring: &W, sets: &[Option<SSSet>], id: W::Id) -> InputSets {
    let mut inputs = InputSets {
        default: SSSet::ZERO,
        side: SSSet::ZERO,
        each_link_fixed: true,
    };
    for IncomingLink {
        source,
        kind,
        weight,
    } in wiring.links_into(id)
    {
        let carried = sets[W::index(source)].unwrap().decay(weight);
        inputs.each_link_fixed &= carried.is_single();
        match kind {
            LinkKind::Default => inputs.default = inputs.default.combine(carried),
            LinkKind::Side => inputs.side = inputs.side.combine(carried),
        }
    }
    inputs
}

fn input_strengths(node: &Node) -> SSSet {
    let unpowered = InputStrengths::default();
    let accepted_inputs: Vec<AcceptedInput> = Input::all()
        .filter_map(|input| node.kind.accept(input))
        .collect();
    let mut reached = vec![node.state];
    let mut explored = 0;
    while let Some(&state) = reached.get(explored) {
        explored += 1;
        let applied = iproduct!(&accepted_inputs, Pending::ALL)
            .map(|(input, pending)| input.apply(state, pending));
        let ticked = node.can_tick().then(|| node.kind.tick(state, unpowered));
        for outcome in applied.chain(ticked) {
            if !reached.contains(&outcome.state) {
                reached.push(outcome.state);
            }
        }
    }
    reached
        .into_iter()
        .fold(SSSet::EMPTY, |set, state| set.with(state.power))
}

fn evaluate(node: &Node, inputs: &InputSets) -> SSSet {
    let mut reachable = SSSet::EMPTY;
    for inputs in inputs.each() {
        let updated = node.kind.update(node.state, inputs, Pending::None);
        reachable = reachable.union(strengths_while_inputs_hold(node.kind, updated, inputs));
        if node.pending_tick.is_some() {
            for state in [node.state, updated.state] {
                let ticked = node.kind.tick(state, inputs);
                reachable = reachable.union(strengths_while_inputs_hold(node.kind, ticked, inputs));
            }
        }
    }
    reachable
}

fn strengths_while_inputs_hold(
    kind: NodeKind,
    mut outcome: Outcome,
    inputs: InputStrengths,
) -> SSSet {
    let mut reached = SSSet::EMPTY.with(outcome.state.power);
    while outcome.schedule.is_some() {
        let ticked = kind.tick(outcome.state, inputs);
        if ticked.state == outcome.state {
            break;
        }
        reached = reached.with(ticked.state.power);
        outcome = ticked;
    }
    reached
}
