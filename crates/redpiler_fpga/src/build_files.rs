use crate::lower::NodeModule;
use crate::process::ToolError;
use crate::progress::Progress;
use crate::tick;
use crate::verilog::Design;
use anyhow::Context;
use mchprs_simulation::backend::CompileError;
use sha2::{Digest, Sha256};
use std::io::{self, BufWriter};
use std::path::Path;
use std::{fs, iter};
use strum::VariantArray;
use tempfile::TempDir;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SourceFile<'a> {
    pub path: &'static str,
    pub text: &'a str,
}

macro_rules! source {
    ($path:literal) => {
        $crate::build_files::SourceFile {
            path: $path,
            text: include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/rtl/", $path)),
        }
    };
}
pub(crate) use source;

const PACKAGE: SourceFile = source!("pkg.sv");
const TIMER: SourceFile = source!("nodes/timer.sv");
const CORE: &[SourceFile] = &[
    source!("readback.sv"),
    source!("control.sv"),
    source!("sequencer.sv"),
    source!("circuit.sv"),
];
const CIRCUIT_PACKAGE: &str = "circuit_pkg.sv";
const PACKAGES: &[&str] = &[PACKAGE.path, CIRCUIT_PACKAGE];

fn node_rtl<'a>() -> impl Iterator<Item = SourceFile<'a>> {
    iter::once(TIMER).chain(NodeModule::VARIANTS.iter().map(|module| module.source()))
}

fn core_rtl<'a>() -> impl Iterator<Item = SourceFile<'a>> {
    iter::once(PACKAGE)
        .chain(node_rtl())
        .chain(CORE.iter().copied())
}

#[derive(Debug)]
pub struct Build<'a> {
    design: &'a Design,
    directory: TempDir,
    target: Vec<&'static str>,
    hash: Sha256,
}

impl<'design> Build<'design> {
    pub fn create(design: &'design Design) -> Result<Self, CompileError> {
        let directory = tempfile::Builder::new()
            .prefix("mchprs-fpga-")
            .tempdir()
            .context("could not create the build directory")
            .map_err(CompileError::Failed)?;
        let mut build = Build {
            directory,
            design,
            target: Vec::new(),
            hash: Sha256::new(),
        };
        build
            .add_circuit()
            .context("could not write circuit sources")
            .map_err(CompileError::Failed)?;
        Ok(build)
    }

    fn add_circuit(&mut self) -> io::Result<()> {
        let design = (&self.design.graph, &self.design.layout);
        serde_json::to_writer(BufWriter::new(&mut self.hash), &design)?;
        for source in tick::COMPOSER {
            self.hash.update(source);
        }
        self.hash.update(self.design.package(0));
        self.add_files(core_rtl())
    }

    pub fn directory(&self) -> &Path {
        self.directory.path()
    }

    pub fn into_directory(self) -> TempDir {
        self.directory
    }

    pub fn add_files<'a>(
        &mut self,
        files: impl IntoIterator<Item = SourceFile<'a>>,
    ) -> io::Result<()> {
        for file in files {
            self.hash.update(file.path);
            self.hash.update([0]);
            self.hash.update(file.text.len().to_le_bytes());
            self.hash.update(file.text);
            let path = self.directory.path().join(file.path);
            fs::create_dir_all(path.parent().unwrap_or(&path))?;
            fs::write(path, file.text)?;
        }
        Ok(())
    }

    pub fn add_sources<'a>(
        &mut self,
        sources: impl IntoIterator<Item = SourceFile<'a>>,
    ) -> io::Result<()> {
        for source in sources {
            self.add_files([source])?;
            self.target.push(source.path);
        }
        Ok(())
    }

    pub fn id(&self) -> u32 {
        let hash = self.hash.clone().finalize();
        u32::from_le_bytes(hash[..4].try_into().unwrap())
    }

    pub fn compose_tick(&self, progress: &Progress) -> Result<(), CompileError> {
        let package = self.design.package(self.id());
        fs::write(self.directory().join(CIRCUIT_PACKAGE), package)
            .context("could not write the circuit package")
            .map_err(CompileError::Failed)?;
        let read = PACKAGES
            .iter()
            .copied()
            .chain(node_rtl().map(|source| source.path))
            .collect::<Vec<_>>()
            .join(" ");
        tick::compose(self.directory(), &read, &self.design.graph, progress)
    }

    pub fn files(&self) -> Vec<&'static str> {
        PACKAGES
            .iter()
            .copied()
            .chain([tick::FILE])
            .chain(CORE.iter().map(|source| source.path))
            .chain(self.target.iter().copied())
            .collect()
    }

    pub fn keep_if_a_tool_failed(&mut self, error: CompileError) -> CompileError {
        let CompileError::Failed(error) = error else {
            return error;
        };
        let a_tool_failed = error.chain().any(|cause| {
            matches!(
                cause.downcast_ref::<ToolError>(),
                Some(ToolError::Failed { .. } | ToolError::TimedOut { .. } | ToolError::Io { .. })
            )
        });
        if !a_tool_failed {
            return CompileError::Failed(error);
        }
        self.directory.disable_cleanup(true);
        let kept = format!("build files kept in {}", self.directory.path().display());
        CompileError::Failed(error.context(kept))
    }
}
