use std::fmt;
use std::io::{self, Read, Write};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

const READ_WORDS: usize = 256;

pub trait Link: fmt::Debug + Send {
    fn send(&mut self, request: u64) -> io::Result<()>;

    fn receive(&mut self, words: &mut [u32]) -> io::Result<()>;
}

pub fn read_words(reader: &mut impl Read, words: &mut [u32]) -> io::Result<()> {
    let mut bytes = [0u8; 4 * READ_WORDS];
    for words in words.chunks_mut(READ_WORDS) {
        let bytes = &mut bytes[..4 * words.len()];
        reader.read_exact(bytes)?;
        let (word_bytes, _) = bytes.as_chunks::<4>();
        for (word, &word_bytes) in words.iter_mut().zip(word_bytes) {
            *word = u32::from_le_bytes(word_bytes);
        }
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
    fn send(&mut self, request: u64) -> io::Result<()> {
        self.requests.write_all(&request.to_le_bytes())?;
        self.requests.flush()
    }

    fn receive(&mut self, words: &mut [u32]) -> io::Result<()> {
        read_words(&mut self.answers, words)
    }
}

impl Drop for ProcessLink {
    fn drop(&mut self) {
        let _ = self.process.kill();
        let _ = self.process.wait();
    }
}
