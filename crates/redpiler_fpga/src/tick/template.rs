use super::graph::Template;
use super::netlist::{range, Module};
use crate::expr::Encoding;
use crate::lower::ControlSignal;
use anyhow::{ensure, Context};
use mchprs_redstone::tick_queue::TickPriority;
use std::fmt::Write;

pub const PHASES: usize = TickPriority::ALL.len();

#[derive(Debug, Clone)]
pub enum Input {
    Clock,
    Run,
    Control(ControlSignal),
    Link { index: usize, phase: usize },
}

struct Register<'a> {
    name: &'a str,
    initial: String,
    local: bool,
}

pub fn build(
    id: usize,
    template: &Template,
    transition: &Module,
) -> anyhow::Result<(String, Vec<(String, Input)>)> {
    let registers = registers(transition)?;
    let mut ports = Vec::new();
    let mut inputs = Vec::new();
    let mut input = |name: String, width, source| {
        ports.push(format!("input {}{name}", range(width)));
        inputs.push((name, source));
    };
    input("clock".into(), 1, Input::Clock);
    input("run".into(), 1, Input::Run);
    for &signal in &template.control_signals {
        let name = signal.to_string();
        let width = transition.bits(&name)?.len();
        input(name, width, Input::Control(signal));
    }
    for (index, &(port, encoding)) in template.inputs.iter().enumerate() {
        let width = match encoding {
            Encoding::Fixed(_) => continue,
            Encoding::OneBit { .. } => 1,
            Encoding::Signal => transition.bits(port)?.len(),
        };
        for phase in 0..PHASES {
            input(
                format!("{port}{phase}"),
                width,
                Input::Link { index, phase },
            );
        }
    }
    for name in template.outputs() {
        let width = transition.bits(name)?.len();
        ports.push(format!("output {}{name}", range(width)));
    }
    for &(name, width) in &template.exposed {
        ensure!(
            transition.bits(name)?.len() == width,
            "{name} disagrees with readback width {width}"
        );
    }
    let power_range = range(transition.bits(template.power)?.len());
    for phase in 1..PHASES {
        ports.push(format!("output {power_range}power{phase}"));
    }
    let mut body = String::new();
    let mut checks = Vec::new();
    for register in &registers {
        let Register {
            name,
            initial,
            local,
        } = register;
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
        for register in &registers {
            let name = register.name;
            let before = if stage <= 1 {
                name.to_owned()
            } else {
                format!("{name}_{phase}")
            };
            pins.push(format!(".{name}_Q({before}), .{name}_D({name}_{stage})"));
        }
        for signal in &template.control_signals {
            let value = if stage == 0 {
                signal.to_string()
            } else {
                "'0".to_owned()
            };
            pins.push(format!(".{signal}({value})"));
        }
        for (name, priority) in &template.strobes {
            let fires = stage != 0 && *priority == TickPriority::ALL[phase];
            pins.push(format!(".{name}(1'b{})", u8::from(fires)));
        }
        for &(name, encoding) in &template.inputs {
            let port = format!("{name}{phase}");
            let value = match encoding {
                Encoding::Fixed(value) => {
                    format!("{}'d{value}", transition.bits(name)?.len())
                }
                Encoding::OneBit { high, low } => format!("{port} ? 4'd{high} : 4'd{low}"),
                Encoding::Signal => port,
            };
            pins.push(format!(".{name}({value})"));
        }
        if stage == 0 {
            pins.extend(template.outputs().map(|name| format!(".{name}({name})")));
        } else if phase > 0 {
            pins.push(format!(".{}(power{phase})", template.power));
        }
        writeln!(
            body,
            "transition{} stage_{stage} ({});",
            template.variant,
            pins.join(", ")
        )?;
    }
    let rtl = format!(
        "module template{id}({});\n{body}endmodule\n",
        ports.join(", ")
    );
    Ok((rtl, inputs))
}

fn registers(transition: &Module) -> anyhow::Result<Vec<Register<'_>>> {
    let initial = transition.initial()?;
    let local = transition.within_tick();
    let mut registers = Vec::new();
    for port in transition.ports.keys() {
        let Some(name) = port.strip_suffix("_Q") else {
            continue;
        };
        let q = transition.bits(port)?;
        let d = transition.bits(&format!("{name}_D"))?;
        ensure!(
            q.len() == d.len(),
            "{port} and {name}_D have different widths"
        );
        let digits = q
            .iter()
            .rev()
            .map(|bit| initial.get(bit).copied())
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
