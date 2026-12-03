//! Headless runner: boots an ELF on the emulated chip, through the boot ROM,
//! for a while, printing the defmt logs (RTT up buffer 0), what the UARTs
//! send, what the USB host sees of the device and of its serial ports, the
//! first accesses to peripherals not modelled, and why it stopped.
//!
//! run [--rom FILE] [--ms N] [--fast] [--flash MB] [--send PORT:HEX]... [--pty] ELF
//!
//! `--rom` is the boot ROM, `b2.elf` of raspberrypi/pico-bootrom-rp2040's
//! `b2` release (by default the one in `upstream/pico-bootrom-rp2040/release`
//! of the workspace). `--send` writes bytes to a CDC-ACM port of the device
//! once it is configured. `--pty` opens a pseudo-terminal for each of its
//! ports and runs in real time until interrupted: a program opens them as
//! it would the board's `/dev/ttyACM*`, and the baud rate it sets reaches
//! the device as a SET_LINE_CODING.

use std::time::{Duration, Instant};

use defmt_decoder::{DecodeError, Table};
use rp2040_rax::{Config, Rp2040, rom_image};

const PS_PER_MS: u64 = 1_000_000_000;

fn symbol(elf: &[u8], name: &str) -> Option<u32> {
    let obj = goblin::elf::Elf::parse(elf).ok()?;
    obj.syms
        .iter()
        .find(|s| obj.strtab.get_at(s.st_name) == Some(name))
        .map(|s| s.st_value as u32)
}

fn hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

/// A pseudo-terminal for a port: its master side, non-blocking.
struct Pty {
    master: i32,
    path: String,
    baud: u32,
}

impl Pty {
    fn open() -> Result<Self, String> {
        let (mut master, mut slave) = (0, 0);
        let mut name = [0 as libc::c_char; 128];
        // SAFETY: openpty fills the descriptors and the name, of 128 bytes.
        let r = unsafe {
            libc::openpty(
                &mut master,
                &mut slave,
                name.as_mut_ptr(),
                std::ptr::null(),
                std::ptr::null(),
            )
        };
        if r != 0 {
            return Err("openpty failed".into());
        }
        // SAFETY: `name` is NUL-terminated by openpty; the descriptors are
        // ours.
        let path = unsafe { std::ffi::CStr::from_ptr(name.as_ptr()) }
            .to_string_lossy()
            .into_owned();
        unsafe {
            // raw mode on the slave, the master non-blocking; the slave
            // stays open so that the master does not see a hang-up
            let mut t: libc::termios = std::mem::zeroed();
            libc::tcgetattr(slave, &mut t);
            libc::cfmakeraw(&mut t);
            libc::cfsetspeed(&mut t, libc::B115200);
            libc::tcsetattr(slave, libc::TCSANOW, &t);
            let flags = libc::fcntl(master, libc::F_GETFL);
            libc::fcntl(master, libc::F_SETFL, flags | libc::O_NONBLOCK);
        }
        Ok(Self {
            master,
            path,
            baud: 115_200,
        })
    }

    fn read(&self) -> Vec<u8> {
        let mut buf = [0u8; 4096];
        // SAFETY: a read into our buffer.
        let n = unsafe { libc::read(self.master, buf.as_mut_ptr().cast(), buf.len()) };
        if n > 0 {
            buf[..n as usize].to_vec()
        } else {
            Vec::new()
        }
    }

    fn write(&self, bytes: &[u8]) {
        // SAFETY: a write from our buffer; what the terminal cannot take is
        // dropped.
        unsafe {
            libc::write(self.master, bytes.as_ptr().cast(), bytes.len());
        }
    }

    /// The speed the program on the other side set.
    fn speed(&self) -> u32 {
        // SAFETY: tcgetattr on our descriptor.
        unsafe {
            let mut t: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(self.master, &mut t) != 0 {
                return 0;
            }
            match libc::cfgetospeed(&t) {
                libc::B9600 => 9600,
                libc::B19200 => 19_200,
                libc::B38400 => 38_400,
                libc::B57600 => 57_600,
                libc::B115200 => 115_200,
                libc::B230400 => 230_400,
                libc::B460800 => 460_800,
                libc::B500000 => 500_000,
                libc::B576000 => 576_000,
                libc::B921600 => 921_600,
                libc::B1000000 => 1_000_000,
                libc::B1500000 => 1_500_000,
                libc::B2000000 => 2_000_000,
                libc::B3000000 => 3_000_000,
                libc::B4000000 => 4_000_000,
                _ => 0,
            }
        }
    }
}

fn main() -> Result<(), String> {
    let mut rom_path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../upstream/pico-bootrom-rp2040/release/b2.elf"
    )
    .to_string();
    let mut ms = 1000u64;
    let mut fast = false;
    let mut flash_mb = 2usize;
    let mut sends: Vec<(usize, Vec<u8>)> = Vec::new();
    let mut pty = false;
    let mut elf_path = None;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--rom" => rom_path = args.next().ok_or("--rom FILE")?,
            "--ms" => ms = args.next().and_then(|v| v.parse().ok()).ok_or("--ms N")?,
            "--fast" => fast = true,
            "--flash" => {
                flash_mb = args
                    .next()
                    .and_then(|v| v.parse().ok())
                    .ok_or("--flash MB")?
            }
            "--pty" => pty = true,
            "--send" => {
                let spec = args.next().ok_or("--send PORT:HEX")?;
                let (port, data) = spec.split_once(':').ok_or("--send PORT:HEX")?;
                let port = port.parse().map_err(|_| "--send PORT:HEX")?;
                let data = data.replace(' ', "");
                let bytes = (0..data.len() / 2)
                    .map(|i| u8::from_str_radix(&data[2 * i..2 * i + 2], 16))
                    .collect::<Result<Vec<u8>, _>>()
                    .map_err(|e| format!("--send: {e}"))?;
                sends.push((port, bytes));
            }
            path => elf_path = Some(path.to_string()),
        }
    }
    let elf_path = elf_path
        .ok_or("usage: run [--rom FILE] [--ms N] [--fast] [--send PORT:HEX]... [--pty] ELF")?;
    let elf = std::fs::read(&elf_path).map_err(|e| format!("{elf_path}: {e}"))?;
    let rom = std::fs::read(&rom_path).map_err(|e| format!("{rom_path}: {e}"))?;

    let table = Table::parse(&elf).ok().flatten();
    let mut decoder = table.as_ref().map(|t| t.new_stream_decoder());
    let rtt = symbol(&elf, "_SEGGER_RTT");

    let mut config = Config::new(rom_image(&rom)?);
    config.flash_size = flash_mb << 20;
    let mut chip = Rp2040::new(config, &elf)?;
    chip.set_fast(fast);

    let started = Instant::now();
    let mut logged = 0;
    let mut stop = None;
    let mut ptys: Vec<Pty> = Vec::new();
    let mut sent = false;
    let mut elapsed_ms = 0u64;
    while pty || elapsed_ms < ms {
        let event = chip.run_for(PS_PER_MS);
        elapsed_ms += 1;
        let now_ms = chip.now() as f64 / PS_PER_MS as f64;
        if let Some(rtt) = rtt {
            let bytes = chip.rtt_read(rtt, 0);
            match decoder.as_mut() {
                Some(decoder) => {
                    decoder.received(&bytes);
                    loop {
                        match decoder.decode() {
                            Ok(frame) => {
                                let level = frame
                                    .level()
                                    .map(|l| l.as_str().to_uppercase())
                                    .unwrap_or_default();
                                println!(
                                    "{now_ms:>10.3} ms  {level:<5} {}",
                                    frame.display_message()
                                );
                            }
                            Err(DecodeError::UnexpectedEof) => break,
                            Err(DecodeError::Malformed) => println!("(malformed defmt frame)"),
                        }
                    }
                }
                None if !bytes.is_empty() => print!("{}", String::from_utf8_lossy(&bytes)),
                None => {}
            }
        }
        let mut p = chip.periph();
        for (i, uart) in p.uart.iter_mut().enumerate() {
            let out = uart.take_sent();
            if !out.is_empty() {
                let bytes: Vec<u8> = out.iter().map(|s| s.1).collect();
                println!(
                    "{now_ms:>10.3} ms  UART{i} sent at {} baud: {}",
                    out[0].2,
                    hex(&bytes)
                );
            }
        }
        for line in &p.log[logged..] {
            println!("{now_ms:>10.3} ms  {line}");
        }
        logged = p.log.len();
        let host = &mut p.usb.host;
        if host.configured() {
            // one --send every 10 ms, as a program waiting for each answer
            if elapsed_ms.is_multiple_of(10) && !sends.is_empty() {
                let (port, bytes) = sends.remove(0);
                println!(
                    "{now_ms:>10.3} ms  host sends to port {port}: {}",
                    hex(&bytes)
                );
                host.send(port, &bytes);
            }
            if !sent {
                sent = true;
                if pty {
                    for n in 0..host.ports.len() {
                        let t = Pty::open()?;
                        println!("port {n}: {}", t.path);
                        ptys.push(t);
                    }
                }
            }
            for n in 0..host.ports.len() {
                let got = host.take_received(n);
                if let Some(t) = ptys.get_mut(n) {
                    if !got.is_empty() {
                        t.write(&got);
                    }
                    let to_send = t.read();
                    if !to_send.is_empty() {
                        host.send(n, &to_send);
                    }
                    let speed = t.speed();
                    if speed != 0 && speed != t.baud {
                        t.baud = speed;
                        host.set_baud(n, speed);
                    }
                } else if !got.is_empty() {
                    println!("{now_ms:>10.3} ms  port {n} received: {}", hex(&got));
                }
            }
        }
        drop(p);
        if let Some(event) = event {
            stop = Some(event);
            break;
        }
        if pty {
            // real time: no faster than the wall clock
            let ahead = Duration::from_millis(elapsed_ms).saturating_sub(started.elapsed());
            std::thread::sleep(ahead);
        }
    }
    if std::env::var_os("RP2040_USB_DEBUG").is_some() {
        let p = chip.periph();
        eprintln!(
            "usb: pullup {} address {} main_ctrl {:#x} sie_ctrl {:#x} sie_status {:#x} inte {:#x} ints {:#x}",
            p.usb.dev.pullup(),
            p.usb.dev.address(),
            p.usb.peek(0x40),
            p.usb.peek(0x4C),
            p.usb.peek(0x50),
            p.usb.peek(0x90),
            p.usb.peek(0x98)
        );
        eprintln!("host: {:?}", p.usb.host.state_name());
    }
    let host = started.elapsed().as_secs_f64();
    if let Some(event) = &stop {
        println!("stopped: {event:?}");
        let r = chip.registers();
        println!(
            "r0 {:08x} r1 {:08x} r2 {:08x} r3 {:08x} r12 {:08x} sp {:08x} lr {:08x} pc {:08x}",
            r[0], r[1], r[2], r[3], r[12], r[13], r[14], r[15]
        );
    }
    let virtual_s = chip.now() as f64 / 1e12;
    println!(
        "{:.3} s virtual in {host:.2} s, {} instructions ({:.1} MIPS), asleep {:.1} %, clk_sys {} MHz, resets {:?}",
        virtual_s,
        chip.instructions,
        chip.instructions as f64 / host / 1e6,
        100.0 * chip.asleep as f64 / chip.now().max(1) as f64,
        chip.periph().freqs().sys / 1_000_000,
        chip.resets
    );
    Ok(())
}
