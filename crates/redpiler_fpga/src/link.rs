use std::fmt;
use std::io::{self, Read, Write};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

pub trait Link: fmt::Debug + Send {
    fn exchange(&mut self, request: u64, reply: &mut [u32]) -> io::Result<()>;
}

pub fn read_reply(reader: &mut impl Read, reply: &mut [u32]) -> io::Result<()> {
    let mut bytes = vec![0u8; reply.len() * 4];
    reader.read_exact(&mut bytes)?;
    let (chunks, _) = bytes.as_chunks::<4>();
    for (word, &chunk) in reply.iter_mut().zip(chunks) {
        *word = u32::from_le_bytes(chunk);
    }
    Ok(())
}

#[derive(Debug)]
pub struct ProcessLink {
    process: Child,
    requests: ChildStdin,
    answers: ChildStdout,
}

impl ProcessLink {
    pub fn spawn(command: &mut Command) -> io::Result<ProcessLink> {
        let mut process = command
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()?;
        Ok(ProcessLink {
            requests: process.stdin.take().expect("stdin is piped"),
            answers: process.stdout.take().expect("stdout is piped"),
            process,
        })
    }
}

impl Link for ProcessLink {
    fn exchange(&mut self, request: u64, reply: &mut [u32]) -> io::Result<()> {
        self.requests.write_all(&request.to_le_bytes())?;
        self.requests.flush()?;
        read_reply(&mut self.answers, reply)
    }
}

impl Drop for ProcessLink {
    fn drop(&mut self) {
        let _ = self.process.kill();
        let _ = self.process.wait();
    }
}
