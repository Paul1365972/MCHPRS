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
use std::path::Path;
use std::process::Command;
use template::Template;

pub const FILE: &str = "tick.sv";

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
    let mut script = String::new();
    for (id, variant) in graph.variants.iter().enumerate() {
        let module = variant.module;
        let mut parameters = String::new();
        for (name, value) in &variant.parameters {
            write!(parameters, " -chparam {name} {value}").unwrap();
        }
        // Restoring deferred Verilog modules in Yosys can lose their within_tick attributes.
        writeln!(
            script,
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
write_rtlil templates/transition{id}.il"
        )
        .unwrap();
    }
    yosys(directory, "variants", &script, progress)?;
    let transitions = (0..graph.variants.len())
        .map(|id| Module::read(&artifacts, &format!("transition{id}")))
        .collect::<anyhow::Result<Vec<_>>>()
        .map_err(CompileError::Failed)?;
    let mut ports = Vec::new();
    script.clear();
    for (id, shape) in graph.shapes.iter().enumerate() {
        let variant = shape.variant;
        let template = Template::build(id, shape, &transitions[variant])
            .with_context(|| format!("building tick template {id}"))
            .map_err(CompileError::Failed)?;
        fs::write(artifacts.join(format!("cell{id}.sv")), template.rtl)
            .context("writing tick template")
            .map_err(CompileError::Failed)?;
        ports.push(template.inputs);
        writeln!(
            script,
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
write_json templates/cell{id}.json"
        )
        .unwrap();
    }
    yosys(directory, "ticks", &script, progress)?;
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
    script: &str,
    progress: &Progress,
) -> Result<(), CompileError> {
    let name = format!("templates/{stage}.ys");
    fs::write(directory.join(&name), script)
        .context("writing Yosys script")
        .map_err(CompileError::Failed)?;
    let mut cmd = Command::new("yosys");
    cmd.current_dir(directory).args(["-q", "-s", &name]);
    process::run(
        &mut cmd,
        &directory.join(format!("templates/{stage}.log")),
        None,
        progress,
    )?;
    Ok(())
}
