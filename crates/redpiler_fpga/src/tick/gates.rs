use super::graph::Template;
use super::netlist::{range, Bit, Cell, Module};
use super::template::{Input, PHASES};
use anyhow::{bail, ensure, Context};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt::Write;

pub enum Output {
    Literal(String),
    Port(String),
}

impl Output {
    pub fn signal(&self, node: usize) -> String {
        match self {
            Self::Literal(value) => value.clone(),
            Self::Port(name) => format!("n{node}_{name}"),
        }
    }
}

pub struct Interface {
    pub inputs: Vec<(String, Input)>,
    pub ports: Vec<(String, usize)>,
    pub outputs: BTreeMap<String, Output>,
}

pub fn emit(
    id: usize,
    template: &Template,
    inputs: Vec<(String, Input)>,
    module: &Module,
) -> anyhow::Result<(String, Interface)> {
    let bad = if module.ports.contains_key("bad") {
        let [bit] = module.bits("bad")? else {
            bail!("port bad must have exactly one bit");
        };
        (*bit != Bit::Constant('0')).then_some(*bit)
    } else {
        None
    };
    let connected = module.cells.values().flat_map(|cell| &cell.connections);
    let mut used: HashSet<Bit> = connected.flat_map(|(_, bits)| bits).copied().collect();
    used.extend(bad);
    let mut ports = Vec::new();
    let mut outputs = BTreeMap::new();
    let mut canonical = HashMap::new();
    let names = template
        .outputs()
        .map(str::to_owned)
        .chain((1..PHASES).map(|phase| format!("power{phase}")));
    for name in names {
        let bits = module.bits(&name)?;
        used.extend(bits);
        let digits: Option<String> = bits
            .iter()
            .rev()
            .map(|bit| match bit {
                Bit::Constant(digit) => Some(*digit),
                Bit::Wire(_) => None,
            })
            .collect();
        let output = match digits {
            Some(digits) => Output::Literal(format!("{}'b{digits}", bits.len())),
            None => Output::Port(
                canonical
                    .entry(bits)
                    .or_insert_with(|| {
                        ports.push((name.clone(), bits.len()));
                        name.clone()
                    })
                    .clone(),
            ),
        };
        outputs.insert(name, output);
    }
    let mut external = HashMap::new();
    let mut declarations = Vec::new();
    let mut used_inputs = Vec::new();
    for (name, input) in inputs {
        let bits = module.bits(&name)?;
        if !(bits.iter().any(|bit| used.contains(bit))
            || matches!(input, Input::Clock) && bad.is_some())
        {
            continue;
        }
        declarations.push(format!("input {}{name}", range(bits.len())));
        for (index, &bit) in bits.iter().enumerate() {
            external.insert(
                bit,
                if bits.len() == 1 {
                    name.clone()
                } else {
                    format!("{name}[{index}]")
                },
            );
        }
        used_inputs.push((name, input));
    }
    declarations.extend(
        ports
            .iter()
            .map(|(name, width)| format!("output {}{name}", range(*width))),
    );
    let signal = |bit: Bit| match bit {
        Bit::Constant(digit) => format!("1'b{digit}"),
        Bit::Wire(id) => external
            .get(&bit)
            .cloned()
            .unwrap_or_else(|| format!("s{id}")),
    };
    let initial = module.initial()?;
    let mut wires = String::new();
    let mut body = String::new();
    let cells = module.cells.values();
    for cell in cells.filter(|cell| cell.kind != "$scopeinfo") {
        emit_cell(cell, &signal, &initial, &mut wires, &mut body)?;
    }
    for (name, _) in &ports {
        let bits = &module.ports[name].bits;
        let value = match bits[..] {
            [bit] => signal(bit),
            _ => format!(
                "{{{}}}",
                bits.iter()
                    .rev()
                    .map(|&bit| signal(bit))
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        };
        writeln!(body, "assign {name} = {value};")?;
    }
    if let Some(bad) = bad {
        writeln!(
            body,
            "`ifndef SYNTHESIS\nalways_ff @(posedge clock) assert (!{});\n`endif",
            signal(bad)
        )?;
    }
    let rtl = format!(
        "module template{id}({});\n{wires}{body}endmodule\n",
        declarations.join(", ")
    );
    Ok((
        rtl,
        Interface {
            inputs: used_inputs,
            ports,
            outputs,
        },
    ))
}

fn emit_cell(
    cell: &Cell,
    signal: &impl Fn(Bit) -> String,
    initial: &HashMap<Bit, char>,
    wires: &mut String,
    body: &mut String,
) -> anyhow::Result<()> {
    let bit = |pin: &str| -> anyhow::Result<Bit> {
        let bits = cell
            .connections
            .get(pin)
            .with_context(|| format!("{} missing pin {pin}", cell.kind))?;
        ensure!(bits.len() == 1, "{} has nonscalar pin {pin}", cell.kind);
        Ok(bits[0])
    };
    let read = |pin| bit(pin).map(signal);
    let kind = cell.kind.as_str();
    let expr = match kind {
        "$_AND_" => format!("{} & {}", read("A")?, read("B")?),
        "$_OR_" => format!("{} | {}", read("A")?, read("B")?),
        "$_XOR_" => format!("{} ^ {}", read("A")?, read("B")?),
        "$_NOT_" => format!("~{}", read("A")?),
        "$_MUX_" => format!("{} ? {} : {}", read("S")?, read("B")?, read("A")?),
        "$_DFF_P_" | "$_DFFE_PP_" | "$_DFFE_PN_" => {
            let q = bit("Q")?;
            let digit = initial
                .get(&q)
                .with_context(|| format!("stored bit {q:?} has no initial value"))?;
            let q = signal(q);
            writeln!(wires, "logic {q} = 1'b{digit};")?;
            let enable = match kind {
                "$_DFFE_PP_" => format!("if ({}) ", read("E")?),
                "$_DFFE_PN_" => format!("if (!{}) ", read("E")?),
                _ => String::new(),
            };
            writeln!(
                body,
                "always_ff @(posedge {}) {enable}{q} <= {};",
                read("C")?,
                read("D")?
            )?;
            return Ok(());
        }
        _ => bail!("unsupported mapped cell {kind}"),
    };
    let y = read("Y")?;
    writeln!(wires, "wire {y};")?;
    writeln!(body, "assign {y} = {expr};")?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lower::ControlSignal;
    use serde_json::json;

    #[test]
    fn assertion_keeps_its_clock_and_direct_input_after_all_gates_fold() {
        let signal = ControlSignal::Selected;
        let template = Template {
            variant: 0,
            power: "powered",
            control_signals: vec![signal],
            exposed: vec![],
            strobes: vec![],
            inputs: vec![],
        };
        let constant = json!({"bits":["0"]});
        let module = serde_json::from_value(json!({
            "ports": {
                "clock": {"bits":[2]},
                "run": {"bits":[3]},
                "selected": {"bits":[4]},
                "bad": {"bits":[4]},
                "powered": constant, "power1": constant, "power2": constant, "power3": constant
            },
            "cells": {}, "netnames": {}
        }))
        .unwrap();
        let inputs = vec![
            ("clock".into(), Input::Clock),
            ("run".into(), Input::Run),
            ("selected".into(), Input::Control(signal)),
        ];
        let (rtl, interface) = emit(0, &template, inputs, &module).unwrap();
        assert_eq!(
            interface
                .inputs
                .iter()
                .map(|(name, _)| name.as_str())
                .collect::<Vec<_>>(),
            ["clock", "selected"]
        );
        assert!(rtl.contains("always_ff @(posedge clock) assert (!selected);"));
    }
}
