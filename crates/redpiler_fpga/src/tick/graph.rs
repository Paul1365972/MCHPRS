use crate::expr::{Encoding, Expr, Expressions};
use crate::layout::StateLayout;
use crate::lower::{CircuitSignal, FiringPort, Instance, NodeModule, Parameter};
use mchprs_redpiler::circuit::NodeId;
use mchprs_redpiler::graph::{LinkKind, SignalKind};
use mchprs_redstone::tick_queue::TickPriority;
use serde::Serialize;
use std::collections::HashMap;
use std::hash::Hash;

#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize)]
pub struct ModuleVariant {
    pub module: NodeModule,
    pub parameters: Vec<(Parameter, u32)>,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize)]
pub struct Shape {
    pub variant: usize,
    pub power: &'static str,
    pub exposed: Vec<(&'static str, usize)>,
    pub host: Vec<CircuitSignal>,
    pub firing: Vec<(FiringPort, TickPriority)>,
    pub inputs: Vec<(&'static str, Encoding)>,
}

impl Shape {
    pub fn outputs(&self) -> impl Iterator<Item = &str> {
        std::iter::once(self.power).chain(
            self.exposed
                .iter()
                .map(|&(name, _)| name)
                .filter(|&name| name != self.power),
        )
    }
}

#[derive(Debug, Serialize)]
pub struct Node {
    pub shape: usize,
    pub inputs: Vec<Expr>,
    pub offsets: Vec<usize>,
}

#[derive(Debug, Serialize)]
pub struct Graph {
    pub variants: Vec<ModuleVariant>,
    pub shapes: Vec<Shape>,
    pub nodes: Vec<Option<Node>>,
}

impl Graph {
    pub fn node_bits(&self) -> u32 {
        (usize::BITS - self.nodes.len().saturating_sub(1).leading_zeros()).max(1)
    }

    pub fn new(
        instances: &[Option<Instance>],
        layout: &StateLayout,
        expressions: &Expressions,
    ) -> Self {
        let mut variants = HashMap::new();
        let mut shapes = HashMap::new();
        let nodes = instances
            .iter()
            .enumerate()
            .map(|(index, instance)| {
                let instance = instance.as_ref()?;
                let id = NodeId::new(index);
                let variant = ModuleVariant {
                    module: instance.module,
                    parameters: instance.parameters.clone(),
                };
                let (ports, inputs) = instance
                    .inputs
                    .iter()
                    .map(|&(kind, signal)| {
                        let expr = match signal {
                            SignalKind::OnOff => expressions.on(id, kind),
                            SignalKind::Strength => expressions.strength(id, kind),
                        };
                        let (encoding, input) = expr.into_input();
                        let name = match (kind, signal) {
                            (LinkKind::Default, SignalKind::OnOff) => "default_on",
                            (LinkKind::Side, SignalKind::OnOff) => "side_on",
                            (LinkKind::Default, SignalKind::Strength) => "default_strength",
                            (LinkKind::Side, SignalKind::Strength) => "side_strength",
                        };
                        ((name, encoding), input)
                    })
                    .unzip();
                let (exposed, offsets) = instance
                    .all_registers()
                    .filter_map(|reg| Some(((reg.port(), reg.width()), layout.offset(id, reg)?)))
                    .unzip();
                let shape = Shape {
                    variant: intern(&mut variants, variant),
                    power: instance.power.port(),
                    inputs: ports,
                    exposed,
                    host: instance.circuit_signals.clone(),
                    firing: instance.firing_ports.clone(),
                };
                Some(Node {
                    shape: intern(&mut shapes, shape),
                    inputs,
                    offsets,
                })
            })
            .collect();
        Self {
            variants: in_index_order(variants),
            shapes: in_index_order(shapes),
            nodes,
        }
    }
}

fn intern<T: Eq + Hash>(table: &mut HashMap<T, usize>, key: T) -> usize {
    let next = table.len();
    *table.entry(key).or_insert(next)
}

fn in_index_order<T>(table: HashMap<T, usize>) -> Vec<T> {
    let mut entries: Vec<_> = table.into_iter().collect();
    entries.sort_unstable_by_key(|(_, index)| *index);
    entries.into_iter().map(|(key, _)| key).collect()
}
