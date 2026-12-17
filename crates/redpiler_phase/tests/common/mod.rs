use mchprs_redpiler::extract::ExtractOptions;
use mchprs_redpiler::graph::{Graph, NodeIdx};
use mchprs_ril::Module;

pub fn graph(ril: &str) -> Graph {
    let module = Module::parse(ril).expect("the circuit parses");
    let mut graph = module.circuits()[0].graph();
    ExtractOptions::default().observe(&mut graph);
    graph
}

pub fn node_named(graph: &Graph, name: &str) -> NodeIdx {
    let mut nodes = graph.node_indices();
    nodes
        .find(|&node| graph[node].names == [name])
        .expect("the circuit names the node")
}
