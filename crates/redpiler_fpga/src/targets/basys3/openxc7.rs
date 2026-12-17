use super::pll::OSCILLATOR_HERTZ;
use super::serial::BoardPort;
use crate::build_files::{source, Build, SourceFile};
use crate::process;
use crate::progress::Progress;
use anyhow::{ensure, Context};
use mchprs_simulation::backend::CompileError;
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;
use std::process::Command;
use std::time::Duration;
use std::{env, fs};

pub const PART: &str = "xc7a35tcpg236-1";
// DS180.
pub const SLICES: u32 = 5_200;
// The XC7A35T uses the XC7A50T die.
const CHIP_DATABASE_DEVICE: &str = "xc7a50t";
const PRJXRAY_FAMILY: &str = "artix7";
const OPENFPGALOADER_BOARD: &str = "basys3";
const TOP_MODULE: &str = "basys3";
const CONSTRAINTS: SourceFile = source!("targets/basys3", "basys3.xdc");

const SCRIPT: &str = "synthesis.ys";
const NETLIST: &str = "design.json";
const ASSEMBLY: &str = "design.fasm";
const REPORT: &str = "report.json";
const FRAMES: &str = "design.frames";
pub const BITSTREAM: &str = "design.bit";
const SUMMARY: &str = "summary.json";
pub const FINISHED_BUILD: [&str; 2] = [BITSTREAM, SUMMARY];
const CIRCUIT_CLOCK: &str = "circuit_clock";
const CHIP_DATABASE_DIRECTORY: &str = "NEXTPNR_XILINX_CHIPDB_DIR";
const PRJXRAY_DATABASE_DIRECTORY: &str = "PRJXRAY_DB_DIR";
const LUTS: &str = "SLICE_LUTX";
const FLIP_FLOPS: &str = "SLICE_FFX";
// Measured on BatPU-1: 4, 8 and 16 give nearly the same LUT count.
const CONTROL_SET_FLIP_FLOPS: u32 = 4;
// Guards against USB/IP hangs during JTAG programming.
const PROGRAMMER_TIMEOUT: Duration = Duration::from_secs(60);

#[derive(Debug, Serialize, Deserialize)]
pub struct Summary {
    pub fmax_hertz: f64,
    pub luts: u32,
    pub flip_flops: u32,
    pub slices: usize,
}

impl Summary {
    pub fn read(finished_build: &Path) -> anyhow::Result<Summary> {
        read_report(&finished_build.join(SUMMARY))
    }
}

pub fn detect(port: &BoardPort, directory: &Path, progress: &Progress) -> Result<(), CompileError> {
    let mut detect = programmer(port, directory);
    detect.arg("--detect");
    let log = directory.join("detect.log");
    process::run(&mut detect, &log, Some(PROGRAMMER_TIMEOUT), progress)
}

pub fn build(build: &Build, progress: &mut Progress) -> Result<(), CompileError> {
    let directory = build.directory();
    let tool = |program: &str| {
        let mut tool = Command::new(program);
        tool.current_dir(directory);
        tool
    };
    let log = |name: &str| directory.join(format!("{name}.log"));
    let chip_database = env::var_os(CHIP_DATABASE_DIRECTORY).map(|directory| {
        let chip_database = format!("chipdb-{CHIP_DATABASE_DEVICE}.bin");
        Path::new(&directory).join(chip_database)
    });
    let database = env::var_os(PRJXRAY_DATABASE_DIRECTORY).with_context(|| {
        format!("{PRJXRAY_DATABASE_DIRECTORY} is not set to the directory of the prjxray database")
    })?;
    let database = Path::new(&database).join(PRJXRAY_FAMILY);
    CONSTRAINTS.write(directory)?;
    fs::write(directory.join(SCRIPT), synthesis_script(&build.sources()))
        .context("could not write the synthesis script")?;

    progress.start("Synthesizing")?;
    let mut yosys = tool("yosys");
    yosys.args(["-s", SCRIPT]);
    process::run(&mut yosys, &log("synthesis"), None, progress)?;

    progress.start("Placing and routing")?;
    let megahertz = f64::from(OSCILLATOR_HERTZ) / 1e6;
    let mut nextpnr = tool("nextpnr-himbaechel");
    if let Some(chip_database) = chip_database {
        nextpnr.arg("--chipdb").arg(chip_database);
    }
    nextpnr
        .args(["--device", PART, "--json", NETLIST])
        .args(["-o", &format!("xdc={}", CONSTRAINTS.name)])
        .args(["-o", &format!("fasm={ASSEMBLY}"), "--report", REPORT])
        .args(["--freq", &megahertz.to_string(), "--timing-allow-fail"]);
    process::run(&mut nextpnr, &log("place-and-route"), None, progress)?;
    let report: Report = read_report(&directory.join(REPORT))?;
    let fmax_hertz = report.circuit_fmax_hertz()?;
    let slices = used_slices(&read(&directory.join(ASSEMBLY))?);

    progress.start("Writing bitstream")?;
    let mut frames = tool("fasm2frames");
    frames.arg("--db-root").arg(&database);
    frames.args(["--part", PART, ASSEMBLY, FRAMES]);
    process::run(&mut frames, &log("frames"), None, progress)?;
    let mut bitstream = tool("xc7frames2bit");
    bitstream
        .arg("--part_file")
        .arg(database.join(PART).join("part.yaml"))
        .args(["--part_name", PART, "--frm_file", FRAMES])
        .args(["--output_file", BITSTREAM]);
    process::run(&mut bitstream, &log("bitstream"), None, progress)?;
    let summary = Summary {
        fmax_hertz,
        luts: report.used(LUTS),
        flip_flops: report.used(FLIP_FLOPS),
        slices,
    };
    let summary = serde_json::to_string(&summary).expect("a summary is plain numbers");
    Ok(fs::write(directory.join(SUMMARY), summary).context("could not write the summary")?)
}

pub fn program(
    bitstream: &Path,
    port: &BoardPort,
    directory: &Path,
    progress: &Progress,
) -> Result<(), CompileError> {
    let mut program = programmer(port, directory);
    program.arg(bitstream);
    let log = directory.join("program.log");
    process::run(&mut program, &log, Some(PROGRAMMER_TIMEOUT), progress)
}

fn synthesis_script(sources: &[&str]) -> String {
    let synthesize = format!("synth_xilinx -flatten -abc9 -dff -nosrl -nodsp -top {TOP_MODULE}");
    format!(
        "read_verilog -sv {}\n\
         # openXC7: nextpnr does not time DSPs (-nodsp), SRL cells read back as zeros (-nosrl),\n\
         # and abc9.verify takes minutes on tiny circuits.\n\
         scratchpad -set abc9.verify false\n\
         {synthesize} -run :map_ffs\n\
         dfflegalize -cell $_DFFE_?P?P_ 01 -cell $_SDFFE_?P?P_ 01 -cell $_DLATCH_?P?_ 01 \
         -mince {flip_flops} -minsrst {flip_flops}\n\
         {synthesize} -run map_ffs:\n\
         write_json {NETLIST}\n",
        sources.join(" "),
        flip_flops = CONTROL_SET_FLIP_FLOPS,
    )
}

fn programmer(port: &BoardPort, directory: &Path) -> Command {
    let mut programmer = Command::new("openFPGALoader");
    programmer.current_dir(directory);
    programmer.args(["-b", OPENFPGALOADER_BOARD]);
    programmer.args(["--ftdi-serial", &port.usb_serial_number]);
    programmer
}

fn read(path: &Path) -> anyhow::Result<String> {
    fs::read_to_string(path).with_context(|| format!("could not read {}", path.display()))
}

fn read_report<T: DeserializeOwned>(path: &Path) -> anyhow::Result<T> {
    serde_json::from_str(&read(path)?).with_context(|| {
        let path = path.display();
        format!("the report {path} is not what the tool is known to write")
    })
}

#[derive(Debug, Deserialize)]
struct Report {
    fmax: BTreeMap<String, ClockMegahertz>,
    utilization: BTreeMap<String, Utilization>,
}

#[derive(Debug, Deserialize)]
struct ClockMegahertz {
    achieved: f64,
    constraint: f64,
}

#[derive(Debug, Deserialize)]
struct Utilization {
    used: u32,
}

impl Report {
    fn circuit_fmax_hertz(&self) -> anyhow::Result<f64> {
        for (net, clock) in self.fmax.iter().filter(|(net, _)| *net != CIRCUIT_CLOCK) {
            ensure!(
                clock.achieved >= clock.constraint,
                "the clock {net} of the board reaches {:.1} of its {:.1} MHz",
                clock.achieved,
                clock.constraint
            );
        }
        let circuit = self.fmax.get(CIRCUIT_CLOCK);
        let circuit =
            circuit.with_context(|| format!("the report names no clock {CIRCUIT_CLOCK}"))?;
        Ok(circuit.achieved * 1e6)
    }

    fn used(&self, cells: &str) -> u32 {
        self.utilization.get(cells).map_or(0, |cells| cells.used)
    }
}

fn used_slices(assembly: &str) -> usize {
    let slices: BTreeSet<&str> = assembly
        .lines()
        .filter_map(|line| {
            let (tile, features) = line.split_once('.')?;
            let (site, feature) = features.split_once('.')?;
            let element = feature.get(1..)?;
            let is_logic = feature.starts_with("CARRY4")
                || ["LUT", "FF", "5FF"]
                    .iter()
                    .any(|kind| element.starts_with(kind));
            let is_used = site.starts_with("SLICE") && is_logic;
            is_used.then(|| &line[..tile.len() + 1 + site.len()])
        })
        .collect();
    slices.len()
}
