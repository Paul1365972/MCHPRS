use crate::progress::Progress;
use mchprs_simulation::backend::{Cancelled, CompileError};
use std::fs::File;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::time::{Duration, Instant};
use std::{io, thread};

const POLL_INTERVAL: Duration = Duration::from_millis(20);

#[derive(Debug, thiserror::Error)]
pub enum ToolError {
    #[error("could not start {program}, which has to be on the PATH")]
    Start {
        program: String,
        #[source]
        source: io::Error,
    },
    #[error("could not run {program} with the log {}", log.display())]
    Io {
        program: String,
        log: PathBuf,
        #[source]
        source: io::Error,
    },
    #[error("{program} failed with {status}: see {}", log.display())]
    Failed {
        program: String,
        status: ExitStatus,
        log: PathBuf,
    },
    #[error("{program} did not finish within {timeout:?}: see {}", log.display())]
    TimedOut {
        program: String,
        timeout: Duration,
        log: PathBuf,
    },
    #[error(transparent)]
    Cancelled(#[from] Cancelled),
}

impl From<ToolError> for CompileError {
    fn from(error: ToolError) -> CompileError {
        match error {
            ToolError::Cancelled(cancelled) => cancelled.into(),
            error => CompileError::Failed(error.into()),
        }
    }
}

pub fn run(
    command: &mut Command,
    log: &Path,
    timeout: Option<Duration>,
    progress: &Progress,
) -> Result<(), ToolError> {
    run_all([(command, log)], timeout, progress)
}

pub fn run_all<'a>(
    commands: impl IntoIterator<Item = (&'a mut Command, &'a Path)>,
    timeout: Option<Duration>,
    progress: &Progress,
) -> Result<(), ToolError> {
    let mut running = Vec::new();
    let finished = commands
        .into_iter()
        .try_for_each(|(command, log)| Tool::start(command, log).map(|tool| running.push(tool)))
        .and_then(|()| wait(&mut running, timeout, progress));
    for mut tool in running {
        kill(&mut tool.child);
        // A killed tool stuck in a kernel wait can exit late or never.
        thread::spawn(move || tool.child.wait());
    }
    finished
}

struct Tool {
    program: String,
    log: PathBuf,
    child: Child,
}

impl Tool {
    fn start(command: &mut Command, log: &Path) -> Result<Tool, ToolError> {
        let program = command.get_program().to_string_lossy().into_owned();
        let failed_io = |source| ToolError::Io {
            program: program.clone(),
            log: log.to_owned(),
            source,
        };
        let output = File::create(log).map_err(failed_io)?;
        command
            .stdin(Stdio::null())
            .stdout(output.try_clone().map_err(failed_io)?)
            .stderr(output);
        isolate_process_group(command);
        match command.spawn() {
            Ok(child) => Ok(Tool {
                program,
                log: log.to_owned(),
                child,
            }),
            Err(source) => Err(ToolError::Start { program, source }),
        }
    }

    fn has_exited(&mut self) -> Result<bool, ToolError> {
        match self.child.try_wait() {
            Ok(None) => Ok(false),
            Ok(Some(status)) if status.success() => Ok(true),
            Ok(Some(status)) => Err(ToolError::Failed {
                program: self.program.clone(),
                status,
                log: self.log.clone(),
            }),
            Err(source) => Err(ToolError::Io {
                program: self.program.clone(),
                log: self.log.clone(),
                source,
            }),
        }
    }
}

fn wait(
    running: &mut Vec<Tool>,
    timeout: Option<Duration>,
    progress: &Progress,
) -> Result<(), ToolError> {
    let started = Instant::now();
    loop {
        for index in (0..running.len()).rev() {
            if running[index].has_exited()? {
                running.swap_remove(index);
            }
        }
        let Some(tool) = running.first() else {
            return Ok(());
        };
        if progress.is_cancelled() {
            return Err(Cancelled.into());
        }
        if let Some(timeout) = timeout.filter(|&limit| started.elapsed() > limit) {
            return Err(ToolError::TimedOut {
                program: tool.program.clone(),
                timeout,
                log: tool.log.clone(),
            });
        }
        thread::sleep(POLL_INTERVAL);
    }
}

// Linux ties PDEATHSIG to the spawning thread; descendants do not inherit it.
#[cfg(target_os = "linux")]
fn isolate_process_group(command: &mut Command) {
    use nix::sys::prctl::set_pdeathsig;
    use nix::sys::signal::Signal;
    use std::os::unix::process::CommandExt;

    command.process_group(0);
    // SAFETY: set_pdeathsig makes one syscall and does not allocate.
    unsafe { command.pre_exec(|| Ok(set_pdeathsig(Signal::SIGKILL)?)) };
}

#[cfg(target_os = "linux")]
fn kill(tool: &mut Child) {
    use nix::sys::signal::{killpg, Signal};
    use nix::unistd::Pid;

    if let Ok(group) = i32::try_from(tool.id()) {
        let _ = killpg(Pid::from_raw(group), Signal::SIGKILL);
    }
}

#[cfg(not(target_os = "linux"))]
fn isolate_process_group(_: &mut Command) {}

#[cfg(not(target_os = "linux"))]
fn kill(tool: &mut Child) {
    let _ = tool.kill();
}
