mod backend_config;
mod compile;
mod diff;
mod dot;
mod fuzz;
mod input;
mod numbers;
mod oracle;
mod run;
mod runner;
mod script;
mod test;
mod update;

use anyhow::Error;
use backend_config::BackendConfig;
use clap::error::ErrorKind;
use clap::{CommandFactory, Parser, Subcommand};
use std::io;
use std::num::NonZeroUsize;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Duration;

const VERSION: &str = concat!(env!("CARGO_PKG_VERSION"), " (", env!("GIT_HASH"), ")");

/// Whether the command's claim holds
type Outcome = Result<bool, Error>;

/// Compiles, runs, compares, tests and fuzzes Redpiler backends.
///
/// Exits with 0 when the command's claim holds, 1 when it doesn't (a test fails, two backends
/// differ, a fuzzed property fails or no case checked it), and 2 when it can't run.
#[derive(Parser)]
#[command(version = VERSION)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Run the RIL tests of a file, or of every RIL file under a directory
    Test {
        /// A RIL file or a directory
        path: PathBuf,
        /// Replace the expected circuit of each failing test with its result
        #[arg(long)]
        update: bool,
        /// Print each test's circuit after every stage
        #[arg(long)]
        print_after_all: bool,
    },
    /// Compile a world or a RIL circuit and write the result as RIL, or as Graphviz DOT
    #[command(after_help = backend_config::help())]
    Compile {
        /// A schematic, a plot file or a RIL file
        input: PathBuf,
        /// The backend and its flags, like "direct -o"; defaults to the first backend
        #[arg(
            short = 'b',
            long = "backend",
            value_name = "BACKEND",
            value_parser = BackendConfig::parse
        )]
        config: Option<BackendConfig>,
        /// The circuit to compile, if the RIL file holds several
        #[arg(long, value_name = "NAME")]
        circuit: Option<String>,
        /// Write the circuit after every stage, each named after its stage
        #[arg(long)]
        print_after_all: bool,
        /// Write Graphviz DOT instead of RIL
        #[arg(long)]
        dot: bool,
        /// Write to FILE instead of stdout
        #[arg(short, long, value_name = "FILE")]
        output: Option<PathBuf>,
    },
    /// Play a simulation script on a backend running by itself and time it
    #[command(after_help = backend_config::help())]
    Run {
        /// The simulation script, a TOML file
        script: PathBuf,
        /// The backend and its flags, like "direct -o"
        #[arg(
            short = 'b',
            long = "backend",
            value_name = "BACKEND",
            value_parser = BackendConfig::parse
        )]
        config: BackendConfig,
        /// Play the script this many times, each on a fresh engine
        #[arg(long, value_name = "N", default_value = "1")]
        runs: NonZeroUsize,
        /// After the script, run without a tick limit for SECONDS and print that rate too
        #[arg(long, value_name = "SECONDS", value_parser = run::seconds)]
        unlimited: Option<Duration>,
        /// Write the final state of every output port to FILE
        #[arg(long, value_name = "FILE")]
        save_outputs: Option<PathBuf>,
    },
    /// Play a script on two backend configurations and show the first tick after which a
    /// component that both show differs
    #[command(after_help = backend_config::help())]
    Diff {
        /// The simulation script, a TOML file
        script: PathBuf,
        /// Each of the two backends, like -b direct -b "direct -o"
        #[arg(
            short = 'b',
            long = "backend",
            value_name = "BACKEND",
            value_parser = BackendConfig::parse,
            required = true
        )]
        configs: Vec<BackendConfig>,
        /// Run the ticks of each step at once and compare after the step
        #[arg(long)]
        steps: bool,
    },
    /// Check a property of Redpiler on random cases
    Fuzz {
        #[command(subcommand)]
        property: fuzz::Property,
    },
    /// Update every block of a schematic or plot, run it until no tick is pending and write it as
    /// a schematic
    Update {
        /// A schematic or a plot file
        input: PathBuf,
        /// The schematic to write
        output: PathBuf,
        /// Fail if ticks are still pending after N ticks
        #[arg(long, value_name = "N", default_value = "10000")]
        settle_limit: u64,
    },
}

fn main() -> ExitCode {
    tracing_subscriber::fmt().with_writer(io::stderr).init();

    let outcome = match Cli::parse().command {
        Command::Test {
            path,
            update,
            print_after_all,
        } => test::run_tests(&path, update, print_after_all),
        Command::Compile {
            input,
            config,
            circuit,
            print_after_all,
            dot,
            output,
        } => compile::command(
            &input,
            &config.unwrap_or_default(),
            circuit.as_deref(),
            print_after_all,
            dot,
            output.as_deref(),
        ),
        Command::Run {
            script,
            config,
            runs,
            unlimited,
            save_outputs,
        } => run::command(&script, &config, runs, unlimited, save_outputs.as_deref()),
        Command::Diff {
            script,
            configs,
            steps,
        } => {
            let [first, second] = two_configs(configs);
            let compare_every = match steps {
                true => diff::CompareEvery::Step,
                false => diff::CompareEvery::Tick,
            };
            diff::command(&script, [&first, &second], compare_every)
        }
        Command::Fuzz { property } => fuzz::command(property),
        Command::Update {
            input,
            output,
            settle_limit,
        } => update::command(&input, &output, settle_limit),
    };
    match outcome {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(error) => {
            eprintln!("error: {error:#}");
            ExitCode::from(2)
        }
    }
}

fn two_configs(configs: Vec<BackendConfig>) -> [BackendConfig; 2] {
    let Ok(configs) = <[BackendConfig; 2]>::try_from(configs) else {
        let mut cli = Cli::command();
        cli.build();
        cli.find_subcommand_mut("diff")
            .expect("diff is a subcommand")
            .error(
                ErrorKind::WrongNumberOfValues,
                "diff takes exactly two backends",
            )
            .exit();
    };
    configs
}
