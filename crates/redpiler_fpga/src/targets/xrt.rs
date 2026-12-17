mod bridge;
mod host;
mod vitis;

use crate::build_files::{source, Build, SourceFile};
use crate::process;
use crate::progress::Progress;
use crate::targets::{ClockPace, Session, Target, TARGET_GROUP};
use anyhow::Context;
use host::{quoted, Host};
use mchprs_simulation::backend::CompileError;
use mchprs_syntax::flag::{Flag, FlagValues};
use std::num::NonZeroU32;
use std::path::Path;
use std::{env, fs};
use tracing::info;

const PLATFORM: Flag = Flag::valued(
    "platform",
    "name",
    "The Vitis platform of the card, which --xrt needs",
);
const CLOCK_MHZ: Flag = Flag::valued(
    "clock-mhz",
    "MHz",
    "Build for this kernel clock frequency instead of that of the platform",
);
const BUILD_HOST: Flag = Flag::valued(
    "build-host",
    "host",
    "Run Vivado and v++ on this ssh destination instead of this machine",
);
const BOARD_HOST: Flag = Flag::valued(
    "board-host",
    "host",
    "Use the card of this ssh destination instead of one in this machine",
);

const DIRECTORY_VARIABLE: &str = "MCHPRS_XRT_DIRECTORY";
const SETUP_VARIABLE: &str = "MCHPRS_XRT_SETUP";

const KERNEL: SourceFile = source!("targets/xrt/kernel.sv");

const CARD_PARTS: [(&str, &str); 3] = [
    ("u55c", "xcu55c-fsvh2892-2L-e"),
    ("u280", "xcu280-fsvh2892-2L-e"),
    ("u250", "xcu250-figd2104-2L-e"),
];

struct Platform<'a> {
    name: &'a str,
    part: &'static str,
}

impl Platform<'_> {
    // A platform is named xilinx_<card>_<shell>, and a directory of that name keeps its builds.
    fn named(name: &str) -> Result<Platform<'_>, CompileError> {
        let is_plain = name
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_');
        let card = name.split('_').nth(1).filter(|_| is_plain);
        match CARD_PARTS.iter().find(|(known, _)| Some(*known) == card) {
            Some(&(_, part)) => Ok(Platform { name, part }),
            None => Err(CompileError::Unsupported(format!(
                "{name} is not a platform of a supported Alveo card ({})",
                CARD_PARTS.map(|(card, _)| card.to_uppercase()).join(", ")
            ))),
        }
    }
}

struct Site {
    build_host: Host,
    board_host: Host,
    directory: String,
    setup: Option<String>,
}

impl Site {
    fn new(flags: &FlagValues) -> Result<Site, CompileError> {
        let directory = env::var(DIRECTORY_VARIABLE).map_err(|_| {
            CompileError::Unsupported(format!(
                "{DIRECTORY_VARIABLE} has to name the directory of the builds"
            ))
        })?;
        Ok(Site {
            build_host: Host::new(flags.text(&BUILD_HOST)),
            board_host: Host::new(flags.text(&BOARD_HOST)),
            directory,
            setup: env::var(SETUP_VARIABLE).ok(),
        })
    }

    fn path(&self, relative: &str) -> String {
        format!("{}/{relative}", self.directory)
    }

    // What the setup prints must stay out of the answers of the bridge.
    fn script(&self, commands: &[String]) -> String {
        let directory = quoted(&self.directory);
        let setup = self.setup.iter();
        setup
            .map(|setup| format!("eval {} >&2", quoted(setup)))
            .chain([format!("mkdir -p {directory}"), format!("cd {directory}")])
            .chain(commands.iter().cloned())
            .collect::<Vec<_>>()
            .join(" && ")
    }

    fn run(
        &self,
        host: &Host,
        commands: &[String],
        log: &Path,
        progress: &Progress,
    ) -> Result<String, CompileError> {
        process::run(&mut host.tool(&self.script(commands)), log, None, progress)?;
        let output = fs::read(log)
            .with_context(|| format!("could not read {}", log.display()))
            .map_err(CompileError::Failed)?;
        Ok(String::from_utf8_lossy(&output).into_owned())
    }
}

pub struct Xrt;

impl Target for Xrt {
    fn switch(&self) -> Flag {
        Flag::switch(
            "xrt",
            None,
            "Run the circuit on an Alveo card with an XRT shell",
        )
        .excluding_others_of(TARGET_GROUP)
    }

    fn flags(&self) -> &'static [Flag] {
        &[PLATFORM, CLOCK_MHZ, BUILD_HOST, BOARD_HOST]
    }

    fn stages(&self) -> &'static [&'static str] {
        &[
            "Finding build",
            "Building bridge",
            "Composing tick",
            "Packaging kernel",
            "Linking",
            "Starting bridge",
        ]
    }

    fn bring_up(
        &self,
        build: &mut Build,
        flags: &FlagValues,
        progress: &mut Progress,
    ) -> Result<Session, CompileError> {
        let unsupported = |reason: &str| CompileError::Unsupported(reason.to_owned());
        let platform = flags
            .text(&PLATFORM)
            .ok_or_else(|| unsupported("--xrt needs the --platform of the card"))?;
        let platform = Platform::named(platform)?;
        let clock_megahertz: Option<NonZeroU32> = flags
            .text(&CLOCK_MHZ)
            .map(str::parse)
            .transpose()
            .map_err(|_| unsupported("--clock-mhz needs a positive whole number of MHz"))?;
        let site = Site::new(flags)?;
        build
            .add_sources([KERNEL])
            .and_then(|()| build.add_files(vitis::SCRIPTS))
            .context("could not write the kernel sources")
            .map_err(CompileError::Failed)?;
        let build_id = build.id();
        let finished_build = match clock_megahertz {
            Some(megahertz) => format!("{}/{build_id:08x}-{megahertz}mhz", platform.name),
            None => format!("{}/{build_id:08x}", platform.name),
        };

        progress.start("Finding build")?;
        let probes = format!(
            "{{ {}; {}; true; }}",
            bridge::probe(),
            vitis::probe(&finished_build)
        );
        let log = build.directory().join("find.log");
        let found = site.run(&site.board_host, &[probes], &log, progress)?;
        if !bridge::is_built(&found) {
            progress.start("Building bridge")?;
            bridge::build(&site, build.directory(), progress)?;
        }
        let clock_hertz = match vitis::clock_hertz(&found) {
            Some(clock_hertz) => clock_hertz,
            None => {
                progress.start("Composing tick")?;
                build.compose_tick(progress)?;
                vitis::build(
                    &site,
                    &platform,
                    clock_megahertz,
                    build,
                    &finished_build,
                    progress,
                )?
            }
        };
        info!("The circuit is clocked at {:.3} MHz", clock_hertz / 1e6);

        progress.start("Starting bridge")?;
        let xclbin = format!("{finished_build}/{}", vitis::XCLBIN);
        let link = bridge::start(&site, &xclbin)
            .context("could not start the bridge")
            .map_err(CompileError::Failed)?;
        Ok(Session {
            build_id,
            link: Box::new(link),
            clock_hertz,
            clock_pace: ClockPace::RealTime,
            keep_build_dir: false,
        })
    }
}
