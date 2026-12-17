use crate::link::{read_words, Link};
use anyhow::{bail, Context};
use serialport::{ClearBuffer, SerialPort, SerialPortType};
use std::fmt;
use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::time::Duration;

const USB_MANUFACTURER: &str = "Digilent";
// FT2232HQ channel 0 is JTAG; channel 1 is UART.
const SERIAL_INTERFACE_NUMBER: u8 = 1;
// 100 MHz / 25 = 4 Mbaud = FT2232HQ 12 MHz / 3; board_pkg.sv holds the same rate.
const BAUD: u32 = 4_000_000;
const ANSWER_TIMEOUT: Duration = Duration::from_secs(1);

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BoardPort {
    pub path: PathBuf,
    pub usb_serial_number: String,
}

pub fn find_port(given: Option<&Path>) -> anyhow::Result<BoardPort> {
    let given = given.map(|given| fs::canonicalize(given).unwrap_or(given.to_owned()));
    let listed = serialport::available_ports().context("could not list serial ports")?;
    let ports = listed.into_iter().filter_map(|port| {
        let SerialPortType::UsbPort(usb) = port.port_type else {
            return None;
        };
        let path = PathBuf::from(port.port_name);
        let is_wanted = match &given {
            Some(given) => path == *given,
            None => {
                usb.manufacturer.as_deref() == Some(USB_MANUFACTURER)
                    && usb.interface == Some(SERIAL_INTERFACE_NUMBER)
            }
        };
        let usb_serial_number = usb.serial_number?;
        is_wanted.then_some(BoardPort {
            path,
            usb_serial_number,
        })
    });
    match <[BoardPort; 1]>::try_from(ports.collect::<Vec<_>>()) {
        Ok([port]) => Ok(port),
        Err(ports) if !ports.is_empty() => {
            let paths: Vec<String> = ports
                .iter()
                .map(|port| port.path.display().to_string())
                .collect();
            bail!(
                "several boards are attached, choose one with --port: {}",
                paths.join(", ")
            )
        }
        Err(_) => match given {
            Some(given) => bail!(
                "{} is not the serial port of a USB device with a serial number",
                given.display()
            ),
            None => bail!("no serial port of a {USB_MANUFACTURER} board is attached"),
        },
    }
}

pub struct SerialLink {
    port: Box<dyn SerialPort>,
}

impl SerialLink {
    pub fn open(path: &Path) -> Result<SerialLink, serialport::Error> {
        let port = serialport::new(path.to_string_lossy(), BAUD)
            .timeout(ANSWER_TIMEOUT)
            .open_native()?;
        if let Err(error) = set_low_latency(&port) {
            tracing::warn!("{} keeps its default latency: {error}", path.display());
        }
        Ok(SerialLink {
            port: Box::new(port),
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
    fn send(&mut self, request: u64) -> io::Result<()> {
        self.port.write_all(&request.to_le_bytes())
    }

    fn receive(&mut self, words: &mut [u32]) -> io::Result<()> {
        read_words(&mut self.port, words)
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
