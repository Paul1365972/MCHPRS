use super::Board;
use crate::link::{read_reply, Link};
use serialport::{ClearBuffer, SerialPort, SerialPortType};
use std::fmt;
use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::time::Duration;

const ANSWER_TIMEOUT: Duration = Duration::from_secs(1);

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BoardPort {
    pub path: PathBuf,
    pub usb_serial_number: String,
}

#[derive(Debug, thiserror::Error)]
pub enum BoardPortError {
    #[error("could not list serial ports")]
    List(#[from] serialport::Error),
    #[error("no serial port of a {0} board is attached")]
    NoBoard(&'static str),
    #[error("several boards are attached, choose one with --port: {}", paths(.0))]
    SeveralBoards(Vec<PathBuf>),
    #[error("{} is not the serial port of a USB device", .0.display())]
    NotUsb(PathBuf),
    #[error("{} has no USB serial number", .0.display())]
    NoSerialNumber(PathBuf),
}

pub fn find_port(board: &Board, given: Option<&Path>) -> Result<BoardPort, BoardPortError> {
    let given = given.map(|given| fs::canonicalize(given).unwrap_or(given.to_owned()));
    let listed = serialport::available_ports()?;
    if let Some(given) = given {
        let port = listed
            .into_iter()
            .find(|port| Path::new(&port.port_name) == given)
            .ok_or_else(|| BoardPortError::NotUsb(given.clone()))?;
        let SerialPortType::UsbPort(usb) = port.port_type else {
            return Err(BoardPortError::NotUsb(given));
        };
        let usb_serial_number = usb
            .serial_number
            .ok_or_else(|| BoardPortError::NoSerialNumber(given.clone()))?;
        return Ok(BoardPort {
            path: given,
            usb_serial_number,
        });
    }
    let mut ports: Vec<_> = listed
        .into_iter()
        .filter_map(|port| {
            let SerialPortType::UsbPort(usb) = port.port_type else {
                return None;
            };
            let is_wanted = usb.manufacturer.as_deref() == Some(board.usb_manufacturer)
                && usb.interface == Some(board.serial_interface_number);
            let usb_serial_number = usb.serial_number?;
            is_wanted.then_some(BoardPort {
                path: PathBuf::from(port.port_name),
                usb_serial_number,
            })
        })
        .collect();
    match ports.len() {
        0 => Err(BoardPortError::NoBoard(board.usb_manufacturer)),
        1 => Ok(ports.remove(0)),
        _ => {
            let paths = ports.into_iter().map(|port| port.path).collect();
            Err(BoardPortError::SeveralBoards(paths))
        }
    }
}

pub struct SerialLink {
    port: Box<dyn SerialPort>,
    broken: bool,
}

impl SerialLink {
    pub fn open(path: &Path, baud: u32) -> Result<SerialLink, serialport::Error> {
        let port = serialport::new(path.to_string_lossy(), baud)
            .timeout(ANSWER_TIMEOUT)
            .open_native()?;
        if let Err(error) = set_low_latency(&port) {
            tracing::warn!("{} keeps its default latency: {error}", path.display());
        }
        Ok(SerialLink {
            port: Box::new(port),
            broken: false,
        })
    }

    pub fn discard_received(&mut self) -> Result<(), serialport::Error> {
        self.port.clear(ClearBuffer::Input)
    }
}

impl fmt::Debug for SerialLink {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_tuple("SerialLink")
            .field(&self.port.name())
            .finish()
    }
}

impl Link for SerialLink {
    fn exchange(&mut self, request: u64, reply: &mut [u32]) -> io::Result<()> {
        if self.broken {
            return Err(io::Error::new(
                io::ErrorKind::BrokenPipe,
                "serial link failed an earlier exchange",
            ));
        }
        let result = self
            .port
            .write_all(&request.to_le_bytes())
            .and_then(|()| read_reply(&mut self.port, reply));
        if result.is_err() {
            self.broken = true;
        }
        result
    }
}

// Linux ftdi_sio defaults to a 16 ms latency timer unless ASYNC_LOW_LATENCY is set
// (include/uapi/linux/serial.h and tty_flags.h).
#[cfg(target_os = "linux")]
fn set_low_latency(port: &serialport::TTYPort) -> io::Result<()> {
    use nix::libc::{c_char, c_int, c_uchar, c_uint, c_ulong, c_ushort, TIOCGSERIAL, TIOCSSERIAL};
    use std::os::fd::AsRawFd;

    const ASYNC_LOW_LATENCY: c_int = 1 << 13;

    #[repr(C)]
    struct SerialStruct {
        r#type: c_int,
        line: c_int,
        port: c_uint,
        irq: c_int,
        flags: c_int,
        xmit_fifo_size: c_int,
        custom_divisor: c_int,
        baud_base: c_int,
        close_delay: c_ushort,
        io_type: c_char,
        reserved_char: [c_char; 1],
        hub6: c_int,
        closing_wait: c_ushort,
        closing_wait2: c_ushort,
        iomem_base: *mut c_uchar,
        iomem_reg_shift: c_ushort,
        port_high: c_uint,
        iomap_base: c_ulong,
    }

    nix::ioctl_read_bad!(get_serial, TIOCGSERIAL, SerialStruct);
    nix::ioctl_write_ptr_bad!(set_serial, TIOCSSERIAL, SerialStruct);

    // SAFETY: SerialStruct is a C POD struct where all-zeros is valid.
    let mut serial: SerialStruct = unsafe { std::mem::zeroed() };
    let fd = port.as_raw_fd();
    // SAFETY: TIOCGSERIAL populates SerialStruct for the open TTY fd.
    unsafe { get_serial(fd, &mut serial) }?;
    serial.flags |= ASYNC_LOW_LATENCY;
    // SAFETY: TIOCSSERIAL reads SerialStruct for the open TTY fd.
    unsafe { set_serial(fd, &serial) }?;
    Ok(())
}

#[cfg(not(target_os = "linux"))]
fn set_low_latency<T>(_: &T) -> io::Result<()> {
    Ok(())
}

fn paths(ports: &[PathBuf]) -> String {
    ports
        .iter()
        .map(|port| port.display().to_string())
        .collect::<Vec<_>>()
        .join(", ")
}
