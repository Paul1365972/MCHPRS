use super::host::quoted;
use super::{Platform, Site};
use crate::build_files::{source, Build, SourceFile};
use crate::process;
use crate::progress::Progress;
use anyhow::anyhow;
use mchprs_simulation::backend::CompileError;
use std::num::NonZeroU32;

pub const XCLBIN: &str = "design.xclbin";
const INFO: &str = "design.info";
// v++ maps kernel clock 0, which is ap_clk, to this name.
const KERNEL_CLOCK: &str = "DATA_CLK";

const PACKAGE_SCRIPT: SourceFile = source!("targets/xrt/package.tcl");
const KERNEL_DESCRIPTION: SourceFile = source!("targets/xrt/kernel.xml");
const LINK_CONFIGURATION: SourceFile = source!("targets/xrt/link.cfg");

pub const SCRIPTS: [SourceFile; 3] = [PACKAGE_SCRIPT, KERNEL_DESCRIPTION, LINK_CONFIGURATION];

pub fn probe(finished_build: &str) -> String {
    format!("cat {finished_build}/{INFO}")
}

pub fn clock_hertz(info: &str) -> Option<f64> {
    let mut lines = info.lines().map(str::trim);
    lines.find(|line| {
        let name = line.strip_prefix("Name:");
        name.is_some_and(|name| name.trim() == KERNEL_CLOCK)
    })?;
    let frequency = lines.find_map(|line| line.strip_prefix("Frequency:"))?;
    let megahertz: f64 = frequency.trim().strip_suffix("MHz")?.trim().parse().ok()?;
    Some(megahertz * 1e6)
}

pub fn build(
    site: &Site,
    platform: &Platform,
    clock_megahertz: Option<NonZeroU32>,
    build: &Build,
    finished_build: &str,
    progress: &mut Progress,
) -> Result<f64, CompileError> {
    let host = &site.build_host;
    let log = |name: &str| build.directory().join(format!("{name}.log"));
    let enter = format!("cd {finished_build}");
    let sources = build.files();

    progress.start("Packaging kernel")?;
    let make_directory = format!("mkdir -p {finished_build}");
    site.run(host, &[make_directory], &log("directory"), progress)?;
    let files: Vec<&str> = sources
        .iter()
        .copied()
        .chain(SCRIPTS.map(|script| script.path))
        .collect();
    let mut upload = host.copy(build.directory(), &files, &site.path(finished_build));
    process::run(&mut upload, &log("upload"), None, progress)?;
    let source_names: Vec<&str> = sources.iter().copied().map(file_name).collect();
    let package = format!(
        "vivado -mode batch -nojournal -nolog -source {} -tclargs {} {}",
        file_name(PACKAGE_SCRIPT.path),
        platform.part,
        source_names.join(" ")
    );
    site.run(host, &[enter.clone(), package], &log("package"), progress)?;

    progress.start("Linking")?;
    let kernel_frequency = clock_megahertz
        .map(|megahertz| format!(" --kernel_frequency {megahertz}"))
        .unwrap_or_default();
    let link = format!(
        "v++ --link --target hw --platform {}{kernel_frequency} --config {} --remote_ip_cache {} \
         --temp_dir _x --report_dir reports --log_dir logs --output {XCLBIN} kernel.xo",
        platform.name,
        file_name(LINK_CONFIGURATION.path),
        quoted(&site.path("ip_cache")),
    );
    let describe = format!(
        "xclbinutil --info --input {XCLBIN} > {INFO}.new && mv {INFO}.new {INFO} && cat {INFO}"
    );
    let link_log = log("link");
    let info = site.run(host, &[enter, link, describe], &link_log, progress)?;
    clock_hertz(&info).ok_or_else(|| {
        let log = link_log.display();
        CompileError::Failed(anyhow!("{log} does not name the clock {KERNEL_CLOCK}"))
    })
}

// A copy puts every file directly into the directory of the build.
fn file_name(path: &str) -> &str {
    path.rsplit_once('/').map_or(path, |(_, name)| name)
}
