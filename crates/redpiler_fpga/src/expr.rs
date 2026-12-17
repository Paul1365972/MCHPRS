use crate::analysis::CircuitAnalysis;
use crate::lower::{Instance, Register};
use mchprs_blocks::signal_strength::SignalStrength;
use mchprs_redpiler::analysis::ss_sets::SSSet;
use mchprs_redpiler::circuit::{Circuit, Link, NodeId};
use mchprs_redpiler::graph::LinkKind;

#[derive(Debug, Clone, Copy)]
enum Output {
    Fixed(u8),
    OneBit { low: u8, high: u8 },
    Strength,
}

#[derive(Debug, serde::Serialize)]
pub enum Expr {
    Literal(u8),
    Power(NodeId),
    Nonzero(NodeId),
    AtLeast(NodeId, u8),
    Attenuated(NodeId, u8),
    Any(Vec<Expr>),
    Maximum(Vec<Expr>),
    Select {
        condition: Box<Expr>,
        high: u8,
        low: Box<Expr>,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize)]
pub enum Encoding {
    Fixed(u8),
    OneBit { high: u8, low: u8 },
    Signal,
}

impl Expr {
    pub fn into_input(self) -> (Encoding, Self) {
        match self {
            Self::Literal(value) => (Encoding::Fixed(value), self),
            Self::Select {
                high,
                condition,
                low,
            } if let Self::Literal(low) = *low => (Encoding::OneBit { high, low }, *condition),
            _ => (Encoding::Signal, self),
        }
    }

    pub fn render(&self, power: &impl Fn(NodeId) -> String) -> String {
        match self {
            Self::Literal(strength) => format!("4'd{strength}"),
            Self::Power(node) => power(*node),
            Self::Nonzero(node) => format!("|{}", power(*node)),
            Self::AtLeast(node, floor) => format!("({} >= 4'd{floor})", power(*node)),
            Self::Attenuated(node, weight) => {
                format!("pkg::attenuated({}, 4'd{weight})", power(*node))
            }
            Self::Any(terms) => any(terms, power),
            Self::Maximum(terms) => maximum(terms, power),
            Self::Select {
                condition,
                high,
                low,
            } => format!(
                "({} ? 4'd{high} : {})",
                condition.render(power),
                low.render(power)
            ),
        }
    }
}

pub struct Expressions<'a> {
    circuit: &'a Circuit,
    analysis: &'a CircuitAnalysis,
    instances: &'a [Option<Instance>],
}

impl<'a> Expressions<'a> {
    pub fn new(
        circuit: &'a Circuit,
        analysis: &'a CircuitAnalysis,
        instances: &'a [Option<Instance>],
    ) -> Expressions<'a> {
        Expressions {
            circuit,
            analysis,
            instances,
        }
    }

    pub fn on(&self, node: NodeId, kind: LinkKind) -> Expr {
        self.any_link_reaches(node, kind, 1)
    }

    pub fn strength(&self, node: NodeId, kind: LinkKind) -> Expr {
        let links: Vec<_> = self.links(node, kind).collect();
        let carried: Vec<SSSet> = links.iter().map(|link| self.carried_set(link)).collect();
        let combined = carried.iter().copied().fold(SSSet::ZERO, SSSet::combine);
        let strengths: Vec<SignalStrength> = combined.strengths().collect();
        let changing: Vec<SSSet> = carried.into_iter().filter(|set| !set.is_single()).collect();
        let levels: usize = changing.iter().map(|&set| nonzero_strengths(set)).sum();
        // Built from its thresholds, a maximum is smaller and faster than a tree of 4-bit maxima
        // while its terms have at most two nonzero strengths each on average (BatPU-1).
        if strengths.len() == 2 || changing.len() >= 2 && levels <= 2 * changing.len() {
            return self.highest_reached(node, kind, &strengths);
        }
        let mut fixed = 0;
        let mut signals = Vec::new();
        for link in links {
            match self.carried_term(link) {
                Expr::Literal(strength) => fixed = fixed.max(strength),
                signal => signals.push(signal),
            }
        }
        if fixed != 0 || signals.is_empty() {
            signals.push(Expr::Literal(fixed));
        }
        if signals.len() == 1 {
            signals.pop().unwrap()
        } else {
            Expr::Maximum(signals)
        }
    }

    fn highest_reached(&self, node: NodeId, kind: LinkKind, strengths: &[SignalStrength]) -> Expr {
        let (lowest, higher) = strengths
            .split_first()
            .expect("a node's input has a strength");
        let mut highest = Expr::Literal(lowest.get());
        for strength in higher {
            highest = match self.any_link_reaches(node, kind, strength.get()) {
                Expr::Literal(0) => highest,
                Expr::Literal(_) => Expr::Literal(strength.get()),
                condition => Expr::Select {
                    condition: Box::new(condition),
                    high: strength.get(),
                    low: Box::new(highest),
                },
            };
        }
        highest
    }

    fn links(&self, node: NodeId, kind: LinkKind) -> impl Iterator<Item = &'a Link> + use<'a> {
        let circuit = self.circuit;
        let links = circuit.inputs(node).iter();
        links.filter(move |link| link.kind == kind)
    }

    fn carried_set(&self, link: &Link) -> SSSet {
        self.analysis.strengths(link.source).decay(link.weight)
    }

    fn output(&self, node: NodeId) -> Output {
        let strengths = self.analysis.strengths(node);
        let power = self.instances[node.index()]
            .as_ref()
            .filter(|_| !strengths.is_single())
            .map(|instance| instance.power);
        match power {
            Some(Register::OneBitStrength { low, high }) => Output::OneBit {
                low: low.get(),
                high: high.get(),
            },
            Some(Register::Powered) => Output::OneBit { low: 0, high: 15 },
            Some(Register::Strength) => Output::Strength,
            _ => Output::Fixed(strengths.min()),
        }
    }

    fn any_link_reaches(&self, node: NodeId, kind: LinkKind, threshold: u8) -> Expr {
        let mut signals = Vec::new();
        for link in self.links(node, kind) {
            match self.link_reaches(link, threshold) {
                Expr::Literal(0) => {}
                Expr::Literal(_) => return Expr::Literal(1),
                signal => signals.push(signal),
            }
        }
        match signals.len() {
            0 => Expr::Literal(0),
            1 => signals.pop().unwrap(),
            _ => Expr::Any(signals),
        }
    }

    fn link_reaches(&self, link: &Link, threshold: u8) -> Expr {
        let floor = threshold + link.weight;
        let strengths = self.analysis.strengths(link.source);
        match self.output(link.source) {
            Output::Fixed(strength) => Expr::Literal((strength >= floor).into()),
            Output::OneBit { low, .. } if low >= floor => Expr::Literal(1),
            Output::OneBit { high, .. } if high < floor => Expr::Literal(0),
            Output::OneBit { .. } => Expr::Power(link.source),
            Output::Strength if strengths.min() >= floor => Expr::Literal(1),
            Output::Strength if strengths.max() < floor => Expr::Literal(0),
            Output::Strength if (1..floor).any(|weak| strengths.contains(weak)) => {
                Expr::AtLeast(link.source, floor)
            }
            Output::Strength => Expr::Nonzero(link.source),
        }
    }

    fn carried_term(&self, link: &Link) -> Expr {
        let carried = |strength: u8| strength.saturating_sub(link.weight);
        match self.output(link.source) {
            Output::Fixed(strength) => Expr::Literal(carried(strength)),
            _ if self.carried_set(link).max() == 0 => Expr::Literal(0),
            Output::OneBit { low, high } => {
                let (low, high) = (carried(low), carried(high));
                Expr::Select {
                    condition: Box::new(Expr::Power(link.source)),
                    high,
                    low: Box::new(Expr::Literal(low)),
                }
            }
            Output::Strength if link.weight == 0 => Expr::Power(link.source),
            Output::Strength => Expr::Attenuated(link.source, link.weight),
        }
    }
}

fn nonzero_strengths(set: SSSet) -> usize {
    set.strengths()
        .filter(|strength| !strength.is_zero())
        .count()
}

fn any(terms: &[Expr], power: &impl Fn(NodeId) -> String) -> String {
    if terms.len() <= 8 {
        return terms
            .iter()
            .map(|term| term.render(power))
            .collect::<Vec<_>>()
            .join(" || ");
    }
    let (left, right) = terms.split_at(terms.len() / 2);
    format!(
        "({}) ||\n            ({})",
        any(left, power),
        any(right, power)
    )
}

fn maximum(terms: &[Expr], power: &impl Fn(NodeId) -> String) -> String {
    if let [term] = terms {
        return term.render(power);
    }
    let (left, right) = terms.split_at(terms.len() / 2);
    let space = if terms.len() > 8 {
        "\n            "
    } else {
        " "
    };
    format!(
        "pkg::maximum({},{space}{})",
        maximum(left, power),
        maximum(right, power)
    )
}
