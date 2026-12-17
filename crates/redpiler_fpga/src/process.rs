use crate::progress::Progress;
use anyhow::{anyhow, bail, Context};
use mchprs_simulation::backend::{Cancelled, CompileError};
use std::fs::File;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

const POLL_INTERVAL: Duration = Duration::from_millis(20);

pub fn run(
    command: &mut Command,
    log: &Path,
    timeout: Option<Duration>,
    progress: &Progress,
) -> Result<(), CompileError> {
    run_all([(command, log)], timeout, progress)
}

pub fn run_all<'a>(
    commands: impl IntoIterator<Item = (&'a mut Command, &'a Path)>,
    timeout: Option<Duration>,
    progress: &Progress,
) -> Result<(), CompileError> {
    let mut running = Vec::new();
    let finished = commands
        .into_iter()
        .try_for_each(|(command, log)| Tool::start(command, log).map(|tool| running.push(tool)))
        .map_err(CompileError::from)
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
    fn start(command: &mut Command, log: &Path) -> anyhow::Result<Tool> {
        let program = command.get_program().to_string_lossy().into_owned();
        let output = File::create(log).and_then(|output| Ok((output.try_clone()?, output)));
        let (stdout, stderr) =
            output.with_context(|| format!("could not log {program} to {}", log.display()))?;
        command.stdin(Stdio::null()).stdout(stdout).stderr(stderr);
        isolate_process_group(command);
        let child = command
            .spawn()
            .with_context(|| format!("could not start {program}, which has to be on the PATH"))?;
        Ok(Tool {
            program,
            log: log.to_owned(),
            child,
        })
    }

    fn has_exited(&mut self) -> anyhow::Result<bool> {
        let Tool { program, log, .. } = self;
        let status = self.child.try_wait();
        match status.with_context(|| format!("could not wait for {program}"))? {
            None => Ok(false),
            Some(status) if status.success() => Ok(true),
            Some(status) => bail!("{program} failed with {status}: see {}", log.display()),
        }
    }
}

fn wait(
    running: &mut Vec<Tool>,
    timeout: Option<Duration>,
    progress: &Progress,
) -> Result<(), CompileError> {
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
            let Tool { program, log, .. } = tool;
            let log = log.display();
            return Err(anyhow!("{program} did not finish within {timeout:?}: see {log}").into());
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
