use crate::expr::{Encoding, Expr, Expressions};
use crate::layout::StateLayout;
use crate::lower::{ControlSignal, Instance, NodeModule, Parameter, Strobe};
use indexmap::IndexSet;
use mchprs_redpiler::circuit::NodeId;
use mchprs_redpiler::graph::{LinkKind, SignalKind};
use mchprs_redstone::tick_queue::TickPriority;
use serde::Serialize;

#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize)]
pub struct ModuleVariant {
    pub module: NodeModule,
    pub parameters: Vec<(Parameter, u32)>,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize)]
pub struct Template {
    pub variant: usize,
    pub power: &'static str,
    pub exposed: Vec<(&'static str, usize)>,
    pub control_signals: Vec<ControlSignal>,
    pub strobes: Vec<(Strobe, TickPriority)>,
    pub inputs: Vec<(&'static str, Encoding)>,
}

impl Template {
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
    pub template: usize,
    pub inputs: Vec<Expr>,
    pub offsets: Vec<usize>,
}

#[derive(Debug, Serialize)]
pub struct Graph {
    pub variants: Vec<ModuleVariant>,
    pub templates: Vec<Template>,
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
        let mut variants = IndexSet::new();
        let mut templates = IndexSet::new();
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
                    .filter_map(|register| {
                        let offset = layout.offset(id, register)?;
                        Some(((register.port(), register.width()), offset))
                    })
                    .unzip();
                let template = Template {
                    variant: variants.insert_full(variant).0,
                    power: instance.power.port(),
                    inputs: ports,
                    exposed,
                    control_signals: instance.control_signals.clone(),
                    strobes: instance.strobes.clone(),
                };
                Some(Node {
                    template: templates.insert_full(template).0,
                    inputs,
                    offsets,
                })
            })
            .collect();
        Self {
            variants: variants.into_iter().collect(),
            templates: templates.into_iter().collect(),
            nodes,
        }
    }
}
