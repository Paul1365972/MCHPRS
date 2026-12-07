use crate::analysis::{CircuitAnalysis, Firing};
use crate::expr::Expressions;
use crate::layout::{ReadbackScope, StateLayout};
use crate::lower::lower;
use crate::protocol::{self, Contents};
use crate::tick::Graph;
use mchprs_redpiler::circuit::Circuit;
use mchprs_simulation::backend::CompileError;

#[derive(Debug)]
pub struct Design {
    pub graph: Graph,
    pub layout: StateLayout,
}

impl Design {
    pub fn new(circuit: &Circuit, scope: ReadbackScope) -> Result<Design, CompileError> {
        let analysis = CircuitAnalysis::of(circuit);
        let instances = lower(circuit, &analysis)?;
        let layout = StateLayout::new(circuit, &instances, scope);
        let expressions = Expressions::new(circuit, &analysis, &instances);
        let graph = Graph::new(&instances, &layout, &expressions);
        Ok(Design { graph, layout })
    }

    pub fn package(&self, build_id: u32) -> String {
        let state_bits = self.layout.bits(Contents::All);
        let shown_words = self.layout.words(Contents::Shown);
        let state_words = self.layout.words(Contents::All);
        let node_bits = self.graph.node_bits();
        format!(
            "package circuit_pkg;\n    \
             localparam int NODE_BITS = {node_bits};\n    \
             localparam int STATE_BITS = {state_bits};\n    \
             localparam int SHOWN_WORDS = {shown_words};\n    \
             localparam int STATE_WORDS = {state_words};\n{}{}    \
             localparam logic [31:0] BUILD_ID = 32'h{build_id:08x};\nendpackage\n",
            protocol::package_definitions(),
            Firing::package_definitions()
        )
    }
}
