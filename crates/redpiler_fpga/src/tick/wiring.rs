use super::gates::Interface;
use super::graph::Graph;
use super::netlist::range;
use super::template::Input;
use crate::lower::ControlSignal;
use std::io::{self, Write};

pub fn emit(out: &mut impl Write, graph: &Graph, interfaces: &[Interface]) -> io::Result<()> {
    writeln!(
        out,
        "module tick (
    input logic clock, run, shown_read, taken_valid,
    input logic [circuit_pkg::NODE_BITS-1:0] taken_node,
    input pkg::input_t taken_input,
    output logic [circuit_pkg::STATE_BITS-1:0] state
);"
    )?;
    let node_bits = graph.node_bits();
    let nodes = || {
        graph
            .nodes
            .iter()
            .enumerate()
            .filter_map(|(id, node)| Some((id, node.as_ref()?)))
    };
    for (id, node) in nodes() {
        for (name, width) in &interfaces[node.template].ports {
            writeln!(out, "    wire {}n{id}_{name};", range(*width))?;
        }
    }
    let mut state_connected = false;
    for (id, node) in nodes() {
        let interface = &interfaces[node.template];
        let template = &graph.templates[node.template];
        let mut pins = Vec::new();
        for (name, input) in &interface.inputs {
            let value = match input {
                Input::Clock | Input::Run => name.clone(),
                Input::Control(ControlSignal::Selected) => {
                    format!("taken_valid && taken_node == {node_bits}'d{id}")
                }
                Input::Control(signal) => signal.to_string(),
                Input::Link { index, phase } => node.inputs[*index].render(&|source| {
                    let source = source.index();
                    let template = graph.nodes[source]
                        .as_ref()
                        .expect("nonconstant power source")
                        .template;
                    let power = if *phase == 0 {
                        graph.templates[template].power.to_owned()
                    } else {
                        format!("power{phase}")
                    };
                    interfaces[template].outputs[&power].signal(source)
                }),
            };
            pins.push(format!(".{name}({value})"));
        }
        for (name, _) in &interface.ports {
            pins.push(format!(".{name}(n{id}_{name})"));
        }
        for (&(name, width), offset) in template.exposed.iter().zip(&node.offsets) {
            let value = interface.outputs[name].signal(id);
            writeln!(out, "    assign state[{offset} +: {width}] = {value};")?;
            state_connected = true;
        }
        let mut line = format!("    template{} node_{id} (", node.template);
        for (index, pin) in pins.iter().enumerate() {
            if index != 0 {
                line.push(',');
                if line.len() + 1 + pin.len() > 120 {
                    writeln!(out, "{line}")?;
                    line.clear();
                    line.push_str("        ");
                } else {
                    line.push(' ');
                }
            }
            line.push_str(pin);
        }
        writeln!(out, "{line});")?;
    }
    if !state_connected {
        writeln!(out, "    assign state = '0;")?;
    }
    writeln!(out, "endmodule")
}
