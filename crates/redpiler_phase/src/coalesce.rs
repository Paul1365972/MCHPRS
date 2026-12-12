use mchprs_blocks::signal_strength::SignalStrength;
use mchprs_redpiler::analysis::ss_sets::{ss_sets, SSSets};
use mchprs_redpiler::behavior::InputStrengths;
use mchprs_redpiler::circuit::{inputs_in, is_stale};
use mchprs_redpiler::graph::{Direction, Graph, NodeIdx, NodeKind, NodeState};
use mchprs_redpiler::passes::coalesce::duplicates::{merge, Signature};
use mchprs_redpiler::passes::Pass;
use mchprs_redstone::tick_queue::PendingTick;
use mchprs_simulation::ports::Role;
use rustc_hash::FxHashMap;
use std::cmp::Reverse;

#[derive(Debug)]
pub struct Coalesce;

impl Pass for Coalesce {
    fn name(&self) -> &'static str {
        "coalesce"
    }

    fn run(&self, graph: &mut Graph) {
        merge_all(graph, equivalence_classes(graph));
        let comparators = equivalent_comparators(graph);
        if !comparators.is_empty() {
            merge_all(graph, comparators);
            merge_all(graph, equivalence_classes(graph));
        }
    }
}

fn merge_all(graph: &mut Graph, classes: Vec<Vec<NodeIdx>>) {
    for members in classes {
        merge(graph, members[0], &members);
    }
}

fn equivalence_classes(graph: &Graph) -> Vec<Vec<NodeIdx>> {
    let mut class_of = vec![0; graph.node_bound()];
    let mut sizes = vec![0];
    let mut candidates = Vec::new();
    for node in graph.node_indices() {
        if graph[node].is_input() {
            class_of[node.index()] = sizes.len();
            sizes.push(1);
        } else {
            sizes[0] += 1;
            candidates.push(node);
        }
    }
    while !candidates.is_empty() {
        candidates.sort_unstable();
        candidates.dedup();
        let mut parts: FxHashMap<_, Vec<NodeIdx>> = FxHashMap::default();
        for node in candidates.drain(..) {
            let class = class_of[node.index()];
            sizes[class] -= 1;
            let pending_tick = graph[node].pending_tick.map(|queued| queued.tick);
            let signature = Signature::of(graph, node, &class_of);
            parts
                .entry((class, pending_tick, signature))
                .or_default()
                .push(node);
        }
        let mut largest_parts_first: Vec<_> = parts.into_iter().collect();
        largest_parts_first.sort_by_key(|(_, part)| Reverse(part.len()));
        for ((class, ..), part) in largest_parts_first {
            if sizes[class] == 0 {
                sizes[class] = part.len();
                continue;
            }
            for &node in &part {
                class_of[node.index()] = sizes.len();
                candidates.extend(graph.neighbors(node, Direction::Outgoing));
            }
            sizes.push(part.len());
        }
    }
    let mut classes = vec![Vec::new(); sizes.len()];
    for node in graph.node_indices() {
        classes[class_of[node.index()]].push(node);
    }
    classes.retain(|members| members.len() > 1);
    classes
}

#[derive(PartialEq, Eq, Hash)]
struct SingleSourceComparator {
    source: NodeIdx,
    outputs: [SignalStrength; 2],
    prioritized: bool,
    state: NodeState,
    pending_tick: Option<PendingTick>,
    port: Option<Role>,
    observed: bool,
}

fn equivalent_comparators(graph: &Graph) -> Vec<Vec<NodeIdx>> {
    let sets = ss_sets(graph);
    let mut classes: FxHashMap<SingleSourceComparator, Vec<NodeIdx>> = FxHashMap::default();
    for idx in graph.node_indices() {
        if let Some(comparator) = SingleSourceComparator::of(graph, &sets, idx) {
            classes.entry(comparator).or_default().push(idx);
        }
    }
    classes
        .into_values()
        .filter(|members| members.len() > 1)
        .collect()
}

impl SingleSourceComparator {
    fn of(graph: &Graph, sets: &SSSets, idx: NodeIdx) -> Option<Self> {
        let node = &graph[idx];
        let NodeKind::Comparator { prioritized, .. } = node.kind else {
            return None;
        };
        if node.is_input() || node.pending_tick.is_none() && is_stale(node, inputs_in(graph, idx)) {
            return None;
        }
        let links: Vec<_> = graph.edges(idx, Direction::Incoming).collect();
        let mut changing = links
            .iter()
            .filter(|edge| {
                !sets
                    .of(edge.source())
                    .decay(edge.weight().weight)
                    .is_single()
            })
            .map(|edge| edge.source());
        let source = changing.next()?;
        if changing.any(|other| other != source) {
            return None;
        }
        let outputs = sets.of(source).two_strengths()?.map(|strength| {
            let mut inputs = InputStrengths::default();
            for edge in &links {
                let power = match edge.source() == source {
                    true => strength,
                    false => graph[edge.source()].state.power,
                };
                inputs.raise(
                    edge.weight().kind,
                    power.saturating_sub(edge.weight().weight),
                );
            }
            node.kind.tick(node.state, inputs).state.power
        });
        Some(Self {
            source,
            outputs,
            prioritized,
            state: node.state,
            pending_tick: node.pending_tick.map(|queued| queued.tick),
            port: node.port,
            observed: node.observed,
        })
    }
}
