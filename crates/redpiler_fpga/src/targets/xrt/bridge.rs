use super::Site;
use crate::build_files::SourceFile;
use crate::link::ProcessLink;
use crate::process;
use crate::progress::Progress;
use anyhow::Context;
use mchprs_simulation::backend::CompileError;
use sha2::{Digest, Sha256};
use std::path::Path;
use std::{fs, io};

const SOURCE: SourceFile = SourceFile {
    path: "bridge.cpp",
    text: include_str!("bridge.cpp"),
};
// XRT keeps a loaded xclbin unless told otherwise, and with it the state of the circuit.
const RUNTIME_CONFIGURATION: SourceFile = SourceFile {
    path: "xrt.ini",
    text: "[Runtime]\nforce_program_xclbin = true\n",
};
const IS_BUILT: &str = "the bridge is built";

fn executable() -> String {
    let hash = Sha256::digest([SOURCE.text, RUNTIME_CONFIGURATION.text].concat());
    let hash = u32::from_be_bytes(hash[..4].try_into().unwrap());
    format!("bridge-{hash:08x}")
}

pub fn probe() -> String {
    format!("test -x {} && echo '{IS_BUILT}'", executable())
}

pub fn is_built(probed: &str) -> bool {
    probed.contains(IS_BUILT)
}

pub fn build(site: &Site, directory: &Path, progress: &Progress) -> Result<(), CompileError> {
    let files = [SOURCE, RUNTIME_CONFIGURATION];
    for file in files {
        fs::write(directory.join(file.path), file.text)
            .context("could not write the bridge source")
            .map_err(CompileError::Failed)?;
    }
    let host = &site.board_host;
    let log = |name: &str| directory.join(format!("{name}.log"));

    let mut upload = host.copy(directory, &files.map(|file| file.path), &site.directory);
    process::run(&mut upload, &log("bridge-upload"), None, progress)?;
    let executable = executable();
    let compile = format!(
        "g++ -O2 -std=c++17 {} -I\"$XILINX_XRT/include\" -L\"$XILINX_XRT/lib\" \
         -Wl,-rpath,\"$XILINX_XRT/lib\" -lxrt_coreutil -pthread -o {executable}.new",
        SOURCE.path
    );
    let install = format!("mv {executable}.new {executable}");
    site.run(host, &[compile, install], &log("bridge"), progress)?;
    Ok(())
}

pub fn start(site: &Site, xclbin: &str) -> io::Result<ProcessLink> {
    let start = site.script(&[format!("exec ./{} {xclbin}", executable())]);
    ProcessLink::spawn(&mut site.board_host.stream(&start))
}
