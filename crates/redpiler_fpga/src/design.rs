use crate::analysis::CircuitAnalysis;
use crate::expr::Expressions;
use crate::layout::{ReadbackScope, StateLayout};
use crate::lower::lower;
use crate::protocol::Contents;
use crate::tick::Graph;
use anyhow::Context;
use mchprs_redpiler::circuit::Circuit;
use mchprs_simulation::backend::CompileError;
use sha2::{Digest, Sha256};

// Bump when builds made before a change must not be used with it.
const BUILD_REVISION: u32 = 1;

#[derive(Debug)]
pub struct Design {
    pub graph: Graph,
    pub layout: StateLayout,
    pub build_id: u32,
    pub package: String,
}

impl Design {
    pub fn new(circuit: &Circuit, scope: ReadbackScope) -> Result<Design, CompileError> {
        let analysis = CircuitAnalysis::of(circuit);
        let instances = lower(circuit, &analysis)?;
        let layout = StateLayout::new(circuit, &instances, scope);
        let expressions = Expressions::new(circuit, &analysis, &instances);
        let graph = Graph::new(&instances, &layout, &expressions);

        let node_bits = graph.node_bits();
        let state_bits = layout.bits(Contents::All);
        let shown_words = layout.words(Contents::Shown);
        let state_words = layout.words(Contents::All);
        let mut hash = Sha256::new();
        bincode::serialize_into(
            &mut hash,
            &(BUILD_REVISION, &graph, state_bits, shown_words),
        )
        .context("could not hash the design")?;
        let build_id = u32::from_le_bytes(hash.finalize()[..4].try_into().unwrap());
        let package = format!(
            "package circuit_pkg;\n    \
             localparam int NODE_BITS = {node_bits};\n    \
             localparam int STATE_BITS = {state_bits};\n    \
             localparam int SHOWN_WORDS = {shown_words};\n    \
             localparam int STATE_WORDS = {state_words};\n    \
             localparam logic [31:0] BUILD_ID = 32'h{build_id:08x};\nendpackage\n"
        );
        Ok(Design {
            graph,
            layout,
            build_id,
            package,
        })
    }
}
