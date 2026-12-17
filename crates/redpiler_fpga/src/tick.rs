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

pub const FILE: &str = "tick.sv";
// Starting Yosys takes as long as two tick templates.
const PROCESS_SCRIPTS_MIN: usize = 8;

pub fn compose(
    directory: &Path,
    read: &str,
    graph: &Graph,
    progress: &Progress,
) -> Result<(), CompileError> {
    let artifacts = directory.join("templates");
    fs::create_dir(&artifacts).context("creating template directory")?;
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
        .collect::<anyhow::Result<Vec<_>>>()?;
    let mut ports = Vec::new();
    let mut ticks = Vec::new();
    for (id, template) in graph.templates.iter().enumerate() {
        let variant = template.variant;
        let (rtl, inputs) = template::build(id, template, &transitions[variant])
            .with_context(|| format!("building tick template {id}"))?;
        fs::write(artifacts.join(format!("template{id}.sv")), rtl)
            .context("writing tick template")?;
        ports.push(inputs);
        ticks.push(format!(
            "design -reset
read_rtlil templates/transition{variant}.il
read_verilog -sv templates/template{id}.sv
hierarchy -top template{id}
proc
flatten
opt -full
techmap
opt -full
abc -g simple
opt -full
dffunmap -srst-only
opt_clean -purge
write_json templates/template{id}.json
"
        ));
    }
    yosys(directory, "ticks", &ticks, progress)?;
    let emit = || -> anyhow::Result<()> {
        let mut out = BufWriter::new(File::create(directory.join(FILE))?);
        let mut interfaces = Vec::new();
        for (id, (template, inputs)) in graph.templates.iter().zip(ports).enumerate() {
            let module = Module::read(&artifacts, &format!("template{id}"))?;
            let (rtl, interface) = gates::emit(id, template, inputs, &module)
                .with_context(|| format!("emitting tick template {id}"))?;
            out.write_all(rtl.as_bytes())?;
            interfaces.push(interface);
        }
        wiring::emit(&mut out, graph, &interfaces)?;
        Ok(out.flush()?)
    };
    Ok(emit().context("writing composed tick")?)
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
        fs::write(directory.join(format!("{name}.ys")), script).context("writing Yosys script")?;
        let mut tool = Command::new("yosys");
        tool.current_dir(directory)
            .args(["-q", "-s", &format!("{name}.ys")]);
        tools.push((tool, directory.join(format!("{name}.log"))));
    }
    let tools = tools.iter_mut().map(|(tool, log)| (tool, log.as_path()));
    process::run_all(tools, None, progress)
}
