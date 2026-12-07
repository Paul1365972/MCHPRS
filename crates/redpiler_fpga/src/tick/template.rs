use super::graph::Shape;
use super::netlist::{range, Direction, Module};
use crate::expr::Encoding;
use anyhow::{ensure, Context};
use mchprs_redstone::tick_queue::TickPriority;
use std::fmt::Write;

pub const PHASES: usize = TickPriority::ALL.len();

#[derive(Debug, Clone)]
pub enum Input {
    Clock,
    Run,
    Host(crate::lower::CircuitSignal),
    Link { index: usize, phase: usize },
}

pub struct Template {
    pub rtl: String,
    pub inputs: Vec<(String, Input)>,
}

struct Register<'a> {
    name: &'a str,
    initial: String,
    local: bool,
}

impl Template {
    pub fn build(id: usize, shape: &Shape, transition: &Module) -> anyhow::Result<Self> {
        let registers = registers(transition)?;
        let mut ports = Vec::new();
        let mut inputs = Vec::new();
        let mut input = |name: String, width, source| {
            ports.push(format!("input {}{name}", range(width)));
            inputs.push((name, source));
        };
        input("clock".into(), 1, Input::Clock);
        input("run".into(), 1, Input::Run);
        for &signal in &shape.host {
            let name = signal.to_string();
            let width = transition.bits(&name, Direction::Input)?.len();
            input(name, width, Input::Host(signal));
        }
        for (index, &(port, encoding)) in shape.inputs.iter().enumerate() {
            let width = match encoding {
                Encoding::Fixed(_) => continue,
                Encoding::OneBit { .. } => 1,
                Encoding::Signal => transition.bits(port, Direction::Input)?.len(),
            };
            for phase in 0..PHASES {
                input(
                    format!("{port}{phase}"),
                    width,
                    Input::Link { index, phase },
                );
            }
        }
        for name in shape.outputs() {
            let width = transition.bits(name, Direction::Output)?.len();
            ports.push(format!("output {}{name}", range(width)));
        }
        for &(name, width) in &shape.exposed {
            ensure!(
                transition.bits(name, Direction::Output)?.len() == width,
                "{name} disagrees with readback width {width}"
            );
        }
        for phase in 1..PHASES {
            ports.push(format!(
                "output {}p{phase}",
                range(transition.bits(shape.power, Direction::Output)?.len())
            ));
        }
        let mut body = String::new();
        let mut checks = Vec::new();
        for reg in &registers {
            let Register {
                name,
                initial,
                local,
            } = reg;
            let width = initial.len();
            let range = range(width);
            let initial = format!("{width}'b{initial}");
            for stage in 0..=PHASES {
                writeln!(body, "wire {range}{name}_{stage};")?;
            }
            let next = format!("run ? {name}_{PHASES} : {name}_0");
            if *local {
                writeln!(body, "wire {range}{name} = {initial};")?;
                checks.push(format!("(({next}) != {initial})"));
            } else {
                writeln!(body, "reg {range}{name} = {initial};")?;
                writeln!(body, "always @(posedge clock) {name} <= {next};")?;
            }
        }
        if !checks.is_empty() {
            ports.push("output bad".into());
            writeln!(body, "assign bad = {};", checks.join(" || "))?;
        }
        for stage in 0..=PHASES {
            let phase = stage.saturating_sub(1);
            let mut pins = vec![".clock(1'b0)".to_owned()];
            for reg in &registers {
                let name = reg.name;
                let before = if stage <= 1 {
                    name.to_owned()
                } else {
                    format!("{name}_{phase}")
                };
                pins.push(format!(".{name}_Q({before}), .{name}_D({name}_{stage})"));
            }
            for signal in &shape.host {
                let value = if stage == 0 {
                    signal.to_string()
                } else {
                    "'0".to_owned()
                };
                pins.push(format!(".{signal}({value})"));
            }
            for (name, priority) in &shape.firing {
                let fires = stage != 0 && *priority == TickPriority::ALL[phase];
                pins.push(format!(".{name}(1'b{})", u8::from(fires)));
            }
            for &(name, encoding) in &shape.inputs {
                let port = format!("{name}{phase}");
                let value = match encoding {
                    Encoding::Fixed(value) => {
                        format!(
                            "{}'d{value}",
                            transition.bits(name, Direction::Input)?.len()
                        )
                    }
                    Encoding::OneBit { high, low } => format!("{port} ? 4'd{high} : 4'd{low}"),
                    Encoding::Signal => port,
                };
                pins.push(format!(".{name}({value})"));
            }
            if stage == 0 {
                pins.extend(shape.outputs().map(|name| format!(".{name}({name})")));
            } else if phase > 0 {
                pins.push(format!(".{}(p{phase})", shape.power));
            }
            writeln!(
                body,
                "transition{} stage_{stage} ({});",
                shape.variant,
                pins.join(", ")
            )?;
        }
        let rtl = format!("module cell{id}({});\n{body}endmodule\n", ports.join(", "));
        Ok(Self { rtl, inputs })
    }
}

fn registers(transition: &Module) -> anyhow::Result<Vec<Register<'_>>> {
    let initial = transition.initial()?;
    let local = transition.within_tick();
    let mut registers = Vec::new();
    for port in transition.ports.keys() {
        let Some(name) = port.strip_suffix("_Q") else {
            continue;
        };
        let q = transition.bits(port, Direction::Input)?;
        let d = transition.bits(&format!("{name}_D"), Direction::Output)?;
        ensure!(
            q.len() == d.len(),
            "{port} and {name}_D have different widths"
        );
        let digits = q
            .iter()
            .rev()
            .map(|b| initial.get(b).copied())
            .collect::<Option<String>>()
            .with_context(|| format!("register {name} has no initial value"))?;
        let within = q.iter().all(|bit| local.contains(bit));
        ensure!(
            within || q.iter().all(|bit| !local.contains(bit)),
            "register {name} is partly within_tick"
        );
        registers.push(Register {
            name,
            initial: digits,
            local: within,
        });
    }
    Ok(registers)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn exposed_register_requires_an_output_d_port() {
        let module = serde_json::from_value(json!({
            "ports": {
                "q0_Q": {"direction": "input", "bits": [2]},
                "q0_D": {"direction": "input", "bits": [3]}
            },
            "cells": {}, "netnames": {}
        }))
        .unwrap();
        let error = registers(&module).err().unwrap();
        assert!(error.to_string().contains("q0_D"), "{error}");
    }
}
