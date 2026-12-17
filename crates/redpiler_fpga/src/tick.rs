mod gates;
mod graph;
mod netlist;
mod template;
mod wiring;

use crate::process;
use crate::progress::Progress;
use anyhow::Context;
pub use graph::Graph;
use mchprs_simulation::backend::CompileError;
use netlist::Module;
use std::fmt::Write as _;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::num::NonZero;
use std::path::Path;
use std::process::Command;
use std::thread;
use template::Template;

pub const FILE: &str = "tick.sv";
// Starting Yosys takes as long as two tick templates.
const PROCESS_SCRIPTS_MIN: usize = 8;
pub const COMPOSER: [&str; 7] = [
    include_str!("expr.rs"),
    include_str!("tick.rs"),
    include_str!("tick/gates.rs"),
    include_str!("tick/graph.rs"),
    include_str!("tick/netlist.rs"),
    include_str!("tick/template.rs"),
    include_str!("tick/wiring.rs"),
];

pub fn compose(
    directory: &Path,
    read: &str,
    graph: &Graph,
    progress: &Progress,
) -> Result<(), CompileError> {
    let artifacts = directory.join("templates");
    fs::create_dir(&artifacts)
        .context("creating template directory")
        .map_err(CompileError::Failed)?;
    let mut variants = Vec::new();
    for (id, variant) in graph.variants.iter().enumerate() {
        let module = variant.module;
        let mut parameters = String::new();
        for (name, value) in &variant.parameters {
            write!(parameters, " -chparam {name} {value}").unwrap();
        }
        // Restoring deferred Verilog modules in Yosys can lose their within_tick attributes.
        variants.push(format!(
            "design -reset
read_verilog -sv {read}
hierarchy -top {module}{parameters}
proc
flatten
opt_clean
rename -enumerate -pattern q% t:$dff
expose -evert -sep _ t:$dff
select -assert-none t:$*ff* t:$*latch* t:$mem*
rename {module} transition{id}
write_json templates/transition{id}.json
setattr -unset init w:*
write_rtlil templates/transition{id}.il
"
        ));
    }
    yosys(directory, "variants", &variants, progress)?;
    let transitions = (0..graph.variants.len())
        .map(|id| Module::read(&artifacts, &format!("transition{id}")))
        .collect::<anyhow::Result<Vec<_>>>()
        .map_err(CompileError::Failed)?;
    let mut ports = Vec::new();
    let mut ticks = Vec::new();
    for (id, shape) in graph.shapes.iter().enumerate() {
        let variant = shape.variant;
        let template = Template::build(id, shape, &transitions[variant])
            .with_context(|| format!("building tick template {id}"))
            .map_err(CompileError::Failed)?;
        fs::write(artifacts.join(format!("cell{id}.sv")), template.rtl)
            .context("writing tick template")
            .map_err(CompileError::Failed)?;
        ports.push(template.inputs);
        ticks.push(format!(
            "design -reset
read_rtlil templates/transition{variant}.il
read_verilog -sv templates/cell{id}.sv
hierarchy -top cell{id}
proc
flatten
opt -full
techmap
opt -full
abc -g simple
opt -full
dffunmap -srst-only
opt_clean -purge
write_json templates/cell{id}.json
"
        ));
    }
    yosys(directory, "ticks", &ticks, progress)?;
    let emit = || -> anyhow::Result<()> {
        let mut out = BufWriter::new(File::create(directory.join(FILE))?);
        let mut interfaces = Vec::new();
        for (id, (shape, inputs)) in graph.shapes.iter().zip(ports).enumerate() {
            let module = Module::read(&artifacts, &format!("cell{id}"))?;
            let (rtl, interface) = gates::emit(id, shape, inputs, &module)
                .with_context(|| format!("emitting tick template {id}"))?;
            out.write_all(rtl.as_bytes())?;
            interfaces.push(interface);
        }
        wiring::emit(&mut out, graph, &interfaces)?;
        Ok(out.flush()?)
    };
    emit()
        .context("writing composed tick")
        .map_err(CompileError::Failed)
}

fn yosys(
    directory: &Path,
    stage: &str,
    scripts: &[String],
    progress: &Progress,
) -> Result<(), CompileError> {
    let processes = thread::available_parallelism()
        .map_or(1, NonZero::get)
        .min(scripts.len().div_ceil(PROCESS_SCRIPTS_MIN));
    let mut tools = Vec::new();
    for process in 0..processes {
        let name = format!("templates/{stage}{process}");
        let script: String = scripts[process..]
            .iter()
            .step_by(processes)
            .cloned()
            .collect();
        fs::write(directory.join(format!("{name}.ys")), script)
            .context("writing Yosys script")
            .map_err(CompileError::Failed)?;
        let mut tool = Command::new("yosys");
        tool.current_dir(directory)
            .args(["-q", "-s", &format!("{name}.ys")]);
        tools.push((tool, directory.join(format!("{name}.log"))));
    }
    let tools = tools.iter_mut().map(|(tool, log)| (tool, log.as_path()));
    Ok(process::run_all(tools, None, progress)?)
}
