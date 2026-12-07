use crate::lower::NodeModule;
use crate::process::ToolError;
use crate::progress::Progress;
use crate::tick;
use crate::verilog::Design;
use anyhow::Context;
use mchprs_simulation::backend::CompileError;
use sha2::{Digest, Sha256};
use std::io::{BufWriter, Write};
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
}

impl<'design> Build<'design> {
    pub fn create(design: &'design Design) -> Result<Self, CompileError> {
        let directory = tempfile::Builder::new()
            .prefix("mchprs-fpga-")
            .tempdir()
            .context("could not create the build directory")
            .map_err(CompileError::Failed)?;
        let circuit_package = SourceFile {
            path: CIRCUIT_PACKAGE,
            text: &design.package(0),
        };
        write_files(directory.path(), core_rtl().chain([circuit_package]))
            .context("could not write circuit sources")
            .map_err(CompileError::Failed)?;

        Ok(Build {
            directory,
            design,
            target: Vec::new(),
        })
    }

    pub fn directory(&self) -> &Path {
        self.directory.path()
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

    pub fn compose_tick(&self, progress: &Progress) -> Result<u32, CompileError> {
        let read = PACKAGES
            .iter()
            .copied()
            .chain(node_rtl().map(|source| source.path))
            .collect::<Vec<_>>()
            .join(" ");
        tick::compose(self.directory(), &read, &self.design.graph, progress)?;
        self.write_build_id()
            .context("writing the circuit build ID")
            .map_err(CompileError::Failed)
    }

    fn write_build_id(&self) -> anyhow::Result<u32> {
        let mut hash = Sha256::new();
        hash.update(b"MCHPRS FPGA tick templates v2\0");
        {
            let mut writer = BufWriter::new(&mut hash);
            serde_json::to_writer(&mut writer, &(&self.design.graph, &self.design.layout))?;
            writer.flush()?;
        }
        for path in node_rtl().map(|source| source.path).chain(self.files()) {
            let mut file = fs::File::open(self.directory().join(path))
                .with_context(|| format!("reading {path} for the build ID"))?;
            hash.update(path.as_bytes());
            hash.update([0]);
            hash.update(file.metadata()?.len().to_le_bytes());
            io::copy(&mut file, &mut hash)?;
        }
        let build_id = u32::from_le_bytes(hash.finalize()[..4].try_into().unwrap());
        fs::write(
            self.directory().join(CIRCUIT_PACKAGE),
            self.design.package(build_id),
        )?;
        Ok(build_id)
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
