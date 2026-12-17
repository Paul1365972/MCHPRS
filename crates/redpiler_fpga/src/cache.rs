use anyhow::Context;
use std::path::{Path, PathBuf};
use std::{env, fs, io};

const ROOT_VARIABLE: &str = "MCHPRS_FPGA_CACHE";
const DIRECTORY: &str = "mchprs-fpga";

pub fn root() -> anyhow::Result<PathBuf> {
    let set = |variable| {
        let value = env::var_os(variable).filter(|value| !value.is_empty());
        value.map(PathBuf::from)
    };
    set(ROOT_VARIABLE)
        .or_else(|| Some(set("XDG_CACHE_HOME")?.join(DIRECTORY)))
        .or_else(|| Some(set("LOCALAPPDATA")?.join(DIRECTORY)))
        .or_else(|| Some(set("HOME")?.join(".cache").join(DIRECTORY)))
        .with_context(|| format!("{ROOT_VARIABLE} is not set to a directory for finished builds"))
}

pub fn store(finished_build: &Path, build: &Path, files: &[&str]) -> io::Result<()> {
    let directory = finished_build.parent().unwrap_or(finished_build);
    fs::create_dir_all(directory)?;
    let staging = tempfile::tempdir_in(directory)?;
    for file in files {
        fs::copy(build.join(file), staging.path().join(file))?;
    }
    match fs::rename(staging.path(), finished_build) {
        Err(error) if !finished_build.is_dir() => Err(error),
        _ => Ok(()),
    }
}
