use std::path::Path;
use std::process::Command;

pub struct Host {
    ssh_destination: Option<String>,
}

impl Host {
    pub fn new(ssh_destination: Option<&str>) -> Host {
        Host {
            ssh_destination: ssh_destination.map(str::to_owned),
        }
    }

    // With a terminal, the tools on the host end when their ssh does.
    pub fn tool(&self, script: &str) -> Command {
        self.shell(&["-tt"], script)
    }

    pub fn stream(&self, script: &str) -> Command {
        self.shell(&[], script)
    }

    fn shell(&self, ssh_options: &[&str], script: &str) -> Command {
        match &self.ssh_destination {
            Some(destination) => {
                let mut ssh = Command::new("ssh");
                ssh.args(ssh_options).args(["--", destination, script]);
                ssh
            }
            None => {
                let mut shell = Command::new("bash");
                shell.args(["-c", script]);
                shell
            }
        }
    }

    pub fn copy(&self, from: &Path, files: &[&str], to: &str) -> Command {
        let mut copy = match &self.ssh_destination {
            Some(destination) => {
                let mut scp = Command::new("scp");
                scp.args(["-q", "--"]).args(files);
                scp.arg(format!("{destination}:{to}/"));
                scp
            }
            None => {
                let mut cp = Command::new("cp");
                cp.arg("--").args(files).arg(to);
                cp
            }
        };
        copy.current_dir(from);
        copy
    }
}

pub fn quoted(text: &str) -> String {
    format!("'{}'", text.replace('\'', r"'\''"))
}
