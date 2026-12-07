use crate::lower::NodeModule;
use crate::process::ToolError;
use crate::progress::Progress;
use crate::tick;
use anyhow::Context;
use mchprs_simulation::backend::CompileError;
use std::path::Path;
use std::{fs, io, iter};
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
const NODES: &str = "nodes.sv";

fn node_rtl<'a>() -> impl Iterator<Item = SourceFile<'a>> {
    iter::once(TIMER).chain(NodeModule::VARIANTS.iter().map(|module| module.source()))
}

pub fn core_rtl() -> impl Iterator<Item = SourceFile<'static>> {
    iter::once(PACKAGE)
        .chain(node_rtl())
        .chain(CORE.iter().copied())
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CircuitSource {
    pub package: String,
    pub nodes: String,
}

#[derive(Debug)]
pub struct Build {
    directory: TempDir,
    build_id: u32,
    packages: Vec<&'static str>,
    nodes: Vec<&'static str>,
    core: Vec<&'static str>,
    target: Vec<&'static str>,
}

impl Build {
    pub fn create(circuit: &CircuitSource, build_id: u32) -> Result<Build, CompileError> {
        let directory = tempfile::Builder::new()
            .prefix("mchprs-fpga-")
            .tempdir()
            .context("could not create the build directory")
            .map_err(CompileError::Failed)?;
        let circuit_package = SourceFile {
            path: CIRCUIT_PACKAGE,
            text: &circuit.package,
        };
        let nodes_module = SourceFile {
            path: NODES,
            text: &circuit.nodes,
        };
        let packages = [PACKAGE, circuit_package];
        let mut node_sources = vec![nodes_module];
        node_sources.extend(node_rtl());

        let all = packages.iter().chain(&node_sources).chain(CORE).copied();
        write_files(directory.path(), all)
            .context("could not write circuit sources")
            .map_err(CompileError::Failed)?;

        Ok(Build {
            directory,
            build_id,
            packages: packages.iter().map(|source| source.path).collect(),
            nodes: node_sources.iter().map(|source| source.path).collect(),
            core: CORE.iter().map(|source| source.path).collect(),
            target: Vec::new(),
        })
    }

    pub fn directory(&self) -> &Path {
        self.directory.path()
    }

    pub fn build_id(&self) -> u32 {
        self.build_id
    }

    pub fn into_directory(self) -> TempDir {
        self.directory
    }

    pub fn add_sources<'a>(
        &mut self,
        sources: impl IntoIterator<Item = SourceFile<'a>>,
    ) -> io::Result<()> {
        for source in sources {
            write_file(self.directory.path(), source)?;
            self.target.push(source.path);
        }
        Ok(())
    }

    pub fn write<'a>(&self, sources: impl IntoIterator<Item = SourceFile<'a>>) -> io::Result<()> {
        write_files(self.directory.path(), sources)
    }

    pub fn compose_tick(&mut self, progress: &Progress) -> Result<(), CompileError> {
        let read: Vec<_> = self.packages.iter().chain(&self.nodes).copied().collect();
        self.nodes = tick::compose(self.directory.path(), &read, progress)?;
        Ok(())
    }

    pub fn files(&self) -> Vec<&'static str> {
        self.packages
            .iter()
            .chain(&self.nodes)
            .chain(&self.core)
            .chain(&self.target)
            .copied()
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

fn write_files<'a>(
    directory: &Path,
    sources: impl IntoIterator<Item = SourceFile<'a>>,
) -> io::Result<()> {
    for source in sources {
        write_file(directory, source)?;
    }
    Ok(())
}

fn write_file(directory: &Path, source: SourceFile<'_>) -> io::Result<()> {
    let path = directory.join(source.path);
    fs::create_dir_all(path.parent().unwrap_or(directory))?;
    fs::write(path, source.text)
}
