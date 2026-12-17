use crate::design::Design;
use crate::progress::Progress;
use crate::tick;
use anyhow::Context;
use mchprs_simulation::backend::CompileError;
use std::path::Path;
use std::{fs, iter};
use tempfile::TempDir;

#[derive(Debug, Clone, Copy)]
pub struct SourceFile {
    pub name: &'static str,
    pub text: &'static str,
}

impl SourceFile {
    pub fn write(&self, directory: &Path) -> anyhow::Result<()> {
        let path = directory.join(self.name);
        fs::write(&path, self.text).with_context(|| format!("could not write {}", path.display()))
    }
}

macro_rules! source {
    ($name:literal) => {
        $crate::build_files::source!(".", $name)
    };
    ($directory:literal, $name:literal) => {
        $crate::build_files::SourceFile {
            name: $name,
            text: include_str!(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/rtl/",
                $directory,
                "/",
                $name
            )),
        }
    };
}
pub(crate) use source;

const PACKAGE: SourceFile = source!("pkg.sv");
const CIRCUIT_PACKAGE: &str = "circuit_pkg.sv";
const NODES: [SourceFile; 15] = [
    source!("nodes", "timer.sv"),
    source!("nodes", "binary_input.sv"),
    source!("nodes", "strength_input.sv"),
    source!("nodes", "button.sv"),
    source!("nodes", "plate.sv"),
    source!("nodes", "torch.sv"),
    source!("nodes", "repeater.sv"),
    source!("nodes", "repeater_prioritized.sv"),
    source!("nodes", "repeater_prioritized_pulse_free.sv"),
    source!("nodes", "comparator_one_bit.sv"),
    source!("nodes", "comparator.sv"),
    source!("nodes", "lamp.sv"),
    source!("nodes", "trapdoor.sv"),
    source!("nodes", "redstone_wire.sv"),
    source!("nodes", "note_block.sv"),
];
const CORE: [SourceFile; 4] = [
    source!("readback.sv"),
    source!("control.sv"),
    source!("sequencer.sv"),
    source!("circuit.sv"),
];

#[derive(Debug)]
pub struct Build<'a> {
    design: &'a Design,
    directory: TempDir,
    target_sources: &'static [SourceFile],
}

impl<'a> Build<'a> {
    pub fn new(
        design: &'a Design,
        target_sources: &'static [SourceFile],
    ) -> Result<Self, CompileError> {
        let directory = tempfile::Builder::new()
            .prefix("mchprs-fpga-")
            .tempdir()
            .context("could not create the build directory")?;
        let sources = iter::once(&PACKAGE).chain(&NODES).chain(&CORE);
        for source in sources.chain(target_sources) {
            source.write(directory.path())?;
        }
        fs::write(directory.path().join(CIRCUIT_PACKAGE), &design.package)
            .context("could not write the circuit package")?;
        Ok(Build {
            design,
            directory,
            target_sources,
        })
    }

    pub fn directory(&self) -> &Path {
        self.directory.path()
    }

    pub fn into_directory(self) -> TempDir {
        self.directory
    }

    pub fn id(&self) -> u32 {
        self.design.build_id
    }

    pub fn compose_tick(&self, progress: &Progress) -> Result<(), CompileError> {
        let read: Vec<&str> = iter::once(&PACKAGE)
            .chain(&NODES)
            .map(|source| source.name)
            .collect();
        let graph = &self.design.graph;
        tick::compose(self.directory(), &read.join(" "), graph, progress)
    }

    pub fn sources(&self) -> Vec<&'static str> {
        let rest = CORE.iter().chain(self.target_sources);
        [PACKAGE.name, CIRCUIT_PACKAGE, tick::FILE]
            .into_iter()
            .chain(rest.map(|source| source.name))
            .collect()
    }

    pub fn keep_on_failure(&mut self, error: CompileError) -> CompileError {
        let CompileError::Failed(error) = error else {
            return error;
        };
        self.directory.disable_cleanup(true);
        let kept = format!("build files kept in {}", self.directory.path().display());
        CompileError::Failed(error.context(kept))
    }
}
