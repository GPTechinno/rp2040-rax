//! A USB host on the chip's USB port, at full speed: it enumerates the
//! device the firmware presents and drives its CDC-ACM serial ports.
//!
//! Once the device pulls D+ up, the host waits 10 ms, resets the bus for
//! 10 ms, then reads the device descriptor, sets address 1, reads the
//! device and configuration descriptors and the strings (manufacturer,
//! product, serial number), and sets configuration 1. Each pair of a
//! communications interface (class 2, subclass 2) and its data interface
//! (class 10) becomes a [`Port`]: the host sets its line coding (115200 8N1
//! unless asked otherwise) and raises DTR and RTS, as a terminal opening it
//! would, sends what is written to it on its bulk OUT endpoint and reads its
//! bulk IN endpoint. A vendor-specific interface (class 0xFF) with a bulk IN
//! and a bulk OUT endpoint is a [`Port`] too, carrying frames: each frame
//! is one transfer, ended by a short packet (an empty one after a frame of a
//! whole number of packets), as postcard-rpc's USB transport has them.
//!
//! A transaction takes the time of its bytes at 12 Mbit/s, at least 10 µs.
//! The host retries a transaction the device NAKed when the device next
//! changes its endpoints, and otherwise waits for something to send.

use std::collections::VecDeque;

use crate::devices::usb::{Device, Handshake};

const PS_PER_US: u64 = 1_000_000;
const ADDRESS: u8 = 1;

/// A CDC-ACM serial port of the device, or a vendor interface's bulk
/// endpoints.
#[derive(Debug, Clone, Default)]
pub struct Port {
    /// The communications interface, or the vendor interface.
    pub interface: u8,
    /// A vendor interface: frames rather than bytes.
    pub vendor: bool,
    /// Frames for the device, and how much of the first is sent.
    frames_out: VecDeque<Vec<u8>>,
    out_pos: usize,
    /// Frames from the device, and the one coming.
    frames_in: VecDeque<Vec<u8>>,
    partial_in: Vec<u8>,
    pub ep_in: u8,
    pub ep_out: u8,
    pub mps_in: usize,
    pub mps_out: usize,
    /// Bytes for the device.
    to_device: VecDeque<u8>,
    /// Bytes from the device.
    from_device: Vec<u8>,
    /// Baud rate, stop bits (0: 1, 1: 1.5, 2: 2), parity (0 none), data
    /// bits.
    pub line_coding: (u32, u8, u8, u8),
    pub dtr: bool,
    pub rts: bool,
    toggle_in: bool,
    toggle_out: bool,
}

/// The device as enumerated.
#[derive(Debug, Clone, Default)]
pub struct DeviceInfo {
    pub vendor: u16,
    pub product: u16,
    pub release: u16,
    pub manufacturer: String,
    pub product_name: String,
    pub serial: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Detached,
    /// Waiting for the connection to settle, then the reset to end.
    Debounce(u64),
    Reset(u64),
    Enumerating,
    Configured,
}

/// What a control transfer's answer is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Purpose {
    DeviceDescriptor8,
    SetAddress,
    DeviceDescriptor,
    ConfigHeader,
    Config,
    Languages,
    String(u8),
    SetConfiguration,
    /// A class request to a port: nothing to keep.
    Port,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stage {
    Setup,
    Data,
    Status,
}

#[derive(Debug, Clone)]
struct Control {
    setup: [u8; 8],
    data_out: Vec<u8>,
    data_in: Vec<u8>,
    purpose: Purpose,
    stage: Stage,
    toggle: bool,
    /// The address it goes to.
    address: u8,
}

impl Control {
    fn new(setup: [u8; 8], data_out: Vec<u8>, purpose: Purpose, address: u8) -> Self {
        Self {
            setup,
            data_out,
            data_in: Vec::new(),
            purpose,
            stage: Stage::Setup,
            toggle: true,
            address,
        }
    }

    fn length(&self) -> usize {
        usize::from(u16::from_le_bytes([self.setup[6], self.setup[7]]))
    }

    fn reads(&self) -> bool {
        self.setup[0] & 0x80 != 0
    }
}

fn get_descriptor(kind: u8, index: u8, language: u16, length: u16) -> [u8; 8] {
    let l = language.to_le_bytes();
    let n = length.to_le_bytes();
    [0x80, 6, index, kind, l[0], l[1], n[0], n[1]]
}

#[derive(Debug, Clone)]
pub struct Host {
    state: State,
    /// The address the device answers at.
    address: u8,
    mps0: usize,
    controls: VecDeque<Control>,
    pub info: DeviceInfo,
    config: Vec<u8>,
    language: u16,
    pub ports: Vec<Port>,
    /// The port served next.
    turn: usize,
    /// Something to send arrived.
    dirty: bool,
    /// The line coding a port gets when it opens.
    pub default_baud: u32,
    pub notes: Vec<String>,
}

impl Default for Host {
    fn default() -> Self {
        Self {
            state: State::Detached,
            address: 0,
            // until the device descriptor tells: a packet under 64 bytes ends a
            // transfer, as hosts do for the first request
            mps0: 64,
            controls: VecDeque::new(),
            info: DeviceInfo::default(),
            config: Vec::new(),
            language: 0x0409,
            ports: Vec::new(),
            turn: 0,
            dirty: false,
            default_baud: 115_200,
            notes: Vec::new(),
        }
    }
}

/// How long a transaction carrying `bytes` takes.
fn duration(bytes: usize) -> u64 {
    // token, data packet and handshake, about 24 bytes of overhead
    (((bytes + 24) * 8) as u64 * PS_PER_US / 12).max(10 * PS_PER_US)
}

impl Host {
    /// The enumeration's state, for a report.
    pub fn state_name(&self) -> String {
        format!(
            "{:?}, {} control transfer(s) queued",
            self.state,
            self.controls.len()
        )
    }

    /// Whether the device is configured and its ports open.
    pub fn configured(&self) -> bool {
        self.state == State::Configured
    }

    /// Queues `bytes` for port `n`.
    pub fn send(&mut self, n: usize, bytes: &[u8]) {
        if let Some(port) = self.ports.get_mut(n) {
            port.to_device.extend(bytes);
            self.dirty = true;
        }
    }

    /// Queues a frame for vendor port `n`.
    pub fn send_frame(&mut self, n: usize, frame: &[u8]) {
        if let Some(port) = self.ports.get_mut(n) {
            port.frames_out.push_back(frame.to_vec());
            self.dirty = true;
        }
    }

    /// The frames vendor port `n` received since the last call.
    pub fn take_frames(&mut self, n: usize) -> Vec<Vec<u8>> {
        self.ports
            .get_mut(n)
            .map(|p| p.frames_in.drain(..).collect())
            .unwrap_or_default()
    }

    /// What port `n` received since the last call.
    pub fn take_received(&mut self, n: usize) -> Vec<u8> {
        self.ports
            .get_mut(n)
            .map(|p| std::mem::take(&mut p.from_device))
            .unwrap_or_default()
    }

    /// Sets port `n`'s line coding (8N1 at `baud`), as a terminal changing
    /// its speed.
    pub fn set_baud(&mut self, n: usize, baud: u32) {
        let Some(port) = self.ports.get_mut(n) else {
            return;
        };
        if port.line_coding.0 == baud {
            return;
        }
        port.line_coding = (baud, 0, 0, 8);
        let interface = port.interface;
        let coding = Self::coding(baud);
        self.controls.push_back(Control::new(
            [0x21, 0x20, 0, 0, interface, 0, 7, 0],
            coding,
            Purpose::Port,
            self.address,
        ));
        self.dirty = true;
    }

    fn coding(baud: u32) -> Vec<u8> {
        let mut c = baud.to_le_bytes().to_vec();
        c.extend([0, 0, 8]);
        c
    }

    /// Whether something arrived to send since the host last looked.
    pub fn has_work(&mut self) -> bool {
        std::mem::take(&mut self.dirty)
    }

    fn detach(&mut self) {
        if self.state != State::Detached {
            self.notes.push("USB: the device went away".into());
        }
        *self = Self {
            default_baud: self.default_baud,
            notes: std::mem::take(&mut self.notes),
            ..Self::default()
        };
    }

    /// Does what is due at `now`; when it looks next (`None`: when the
    /// device changes something, or something arrives to send).
    pub fn poll(&mut self, now: u64, dev: &mut Device) -> Option<u64> {
        if !dev.pullup() {
            self.detach();
            return None;
        }
        match self.state {
            State::Detached => {
                self.state = State::Debounce(now + 10_000 * PS_PER_US);
                Some(now + 10_000 * PS_PER_US)
            }
            State::Debounce(t) | State::Reset(t) if now < t => Some(t),
            State::Debounce(_) => {
                dev.bus_reset();
                self.state = State::Reset(now + 10_000 * PS_PER_US);
                Some(now + 10_000 * PS_PER_US)
            }
            State::Reset(_) => {
                self.state = State::Enumerating;
                self.address = 0;
                self.controls.push_back(Control::new(
                    get_descriptor(1, 0, 0, 64),
                    Vec::new(),
                    Purpose::DeviceDescriptor8,
                    0,
                ));
                Some(now + 10 * PS_PER_US)
            }
            State::Enumerating | State::Configured => self.transact(now, dev),
        }
    }

    /// One transaction: the control transfer under way, or the ports' data.
    fn transact(&mut self, now: u64, dev: &mut Device) -> Option<u64> {
        if let Some(mut control) = self.controls.pop_front() {
            let result = self.control_step(&mut control, dev);
            return match result {
                Step::Moved(bytes) => {
                    self.controls.push_front(control);
                    Some(now + duration(bytes))
                }
                Step::Done(bytes) => {
                    self.finish(control);
                    Some(now + duration(bytes))
                }
                Step::Wait => {
                    self.controls.push_front(control);
                    None
                }
                Step::Failed(why) => {
                    self.notes.push(format!(
                        "USB: control request {:02x?} failed: {why}",
                        control.setup
                    ));
                    Some(now + 10 * PS_PER_US)
                }
            };
        }
        if self.state != State::Configured || self.ports.is_empty() {
            return None;
        }
        // the ports in turn: OUT if there is something to send, then IN
        let mut moved = 0;
        let mut any = false;
        for k in 0..self.ports.len() {
            let n = (self.turn + k) % self.ports.len();
            let port = &mut self.ports[n];
            if port.vendor {
                if let Some(frame) = port.frames_out.front() {
                    let mps = port.mps_out.max(1);
                    let rest = &frame[port.out_pos..];
                    let chunk = rest[..rest.len().min(mps)].to_vec();
                    match dev.transact_out(port.ep_out, &chunk, port.toggle_out) {
                        Handshake::Ack => {
                            port.toggle_out = !port.toggle_out;
                            port.out_pos += chunk.len();
                            moved += chunk.len();
                            any = true;
                            // a short packet ends the transfer
                            if chunk.len() < mps {
                                port.frames_out.pop_front();
                                port.out_pos = 0;
                            }
                        }
                        Handshake::Stall => {
                            self.notes.push(format!("USB: port {n} OUT stalled"));
                            port.frames_out.clear();
                            port.out_pos = 0;
                        }
                        _ => {}
                    }
                }
            } else if !port.to_device.is_empty() {
                let len = port.to_device.len().min(port.mps_out.max(1));
                let chunk: Vec<u8> = port.to_device.iter().take(len).copied().collect();
                match dev.transact_out(port.ep_out, &chunk, port.toggle_out) {
                    Handshake::Ack => {
                        port.to_device.drain(..len);
                        port.toggle_out = !port.toggle_out;
                        moved += len;
                        any = true;
                    }
                    Handshake::Stall => {
                        self.notes.push(format!("USB: port {n} OUT stalled"));
                        port.to_device.clear();
                    }
                    _ => {}
                }
            }
            let port = &mut self.ports[n];
            if let Handshake::Data(data, pid) = dev.transact_in(port.ep_in) {
                if pid != port.toggle_in {
                    self.notes.push(format!(
                        "USB: port {n} IN came with DATA{}, DATA{} expected",
                        u8::from(pid),
                        u8::from(port.toggle_in)
                    ));
                }
                port.toggle_in = !pid;
                moved += data.len();
                if port.vendor {
                    let short = data.len() < port.mps_in.max(1);
                    port.partial_in.extend(data);
                    if short {
                        let frame = std::mem::take(&mut port.partial_in);
                        port.frames_in.push_back(frame);
                    }
                } else {
                    port.from_device.extend(data);
                }
                any = true;
            }
        }
        self.turn = (self.turn + 1) % self.ports.len().max(1);
        if any {
            Some(now + duration(moved))
        } else {
            None
        }
    }

    fn control_step(&mut self, c: &mut Control, dev: &mut Device) -> Step {
        if dev.address() != c.address && c.stage == Stage::Setup {
            // the device has not taken its address yet
            return Step::Wait;
        }
        match c.stage {
            Stage::Setup => {
                dev.setup(c.setup);
                c.stage = if c.length() > 0 {
                    Stage::Data
                } else {
                    Stage::Status
                };
                c.toggle = true;
                Step::Moved(8)
            }
            Stage::Data if c.reads() => match dev.transact_in(0) {
                Handshake::Data(data, pid) => {
                    if pid != c.toggle {
                        self.notes.push(format!(
                            "USB: control IN with DATA{}, DATA{} expected",
                            u8::from(pid),
                            u8::from(c.toggle)
                        ));
                    }
                    c.toggle = !c.toggle;
                    let short = data.len() < self.mps0;
                    let n = data.len();
                    c.data_in.extend(data);
                    if short || c.data_in.len() >= c.length() {
                        c.stage = Stage::Status;
                    }
                    Step::Moved(n)
                }
                Handshake::Nak => Step::Wait,
                Handshake::Stall => Step::Failed("stalled".into()),
                other => Step::Failed(format!("{other:?}")),
            },
            Stage::Data => {
                let len = c.data_out.len().min(self.mps0);
                let chunk: Vec<u8> = c.data_out[..len].to_vec();
                match dev.transact_out(0, &chunk, c.toggle) {
                    Handshake::Ack => {
                        c.data_out.drain(..len);
                        c.toggle = !c.toggle;
                        if c.data_out.is_empty() {
                            c.stage = Stage::Status;
                        }
                        Step::Moved(len)
                    }
                    Handshake::Nak => Step::Wait,
                    Handshake::Stall => Step::Failed("stalled".into()),
                    other => Step::Failed(format!("{other:?}")),
                }
            }
            Stage::Status => {
                // the other direction, an empty DATA1 packet
                let handshake = if c.reads() && c.length() > 0 {
                    dev.transact_out(0, &[], true)
                } else {
                    dev.transact_in(0)
                };
                match handshake {
                    Handshake::Ack | Handshake::Data(_, _) => Step::Done(0),
                    Handshake::Nak => Step::Wait,
                    Handshake::Stall => Step::Failed("stalled in its status stage".into()),
                    other => Step::Failed(format!("{other:?}")),
                }
            }
        }
    }

    /// A control transfer ended: what it brought, and what comes next.
    fn finish(&mut self, c: Control) {
        let data = c.data_in;
        let request = |s: [u8; 8], p: Purpose, a: u8| Control::new(s, Vec::new(), p, a);
        match c.purpose {
            Purpose::DeviceDescriptor8 => {
                self.mps0 = data.get(7).map_or(8, |&m| usize::from(m.max(8)));
                self.controls.push_back(request(
                    [0x00, 5, ADDRESS, 0, 0, 0, 0, 0],
                    Purpose::SetAddress,
                    0,
                ));
            }
            Purpose::SetAddress => {
                self.address = ADDRESS;
                self.controls.push_back(request(
                    get_descriptor(1, 0, 0, 18),
                    Purpose::DeviceDescriptor,
                    ADDRESS,
                ));
            }
            Purpose::DeviceDescriptor => {
                if data.len() >= 18 {
                    let w = |i: usize| u16::from_le_bytes([data[i], data[i + 1]]);
                    self.info.vendor = w(8);
                    self.info.product = w(10);
                    self.info.release = w(12);
                }
                self.controls.push_back(request(
                    get_descriptor(2, 0, 0, 9),
                    Purpose::ConfigHeader,
                    ADDRESS,
                ));
            }
            Purpose::ConfigHeader => {
                let total = data
                    .get(2..4)
                    .map_or(9, |b| u16::from_le_bytes([b[0], b[1]]));
                self.controls.push_back(request(
                    get_descriptor(2, 0, 0, total),
                    Purpose::Config,
                    ADDRESS,
                ));
            }
            Purpose::Config => {
                self.config = data;
                self.controls.push_back(request(
                    get_descriptor(3, 0, 0, 255),
                    Purpose::Languages,
                    ADDRESS,
                ));
            }
            Purpose::Languages => {
                if let Some(l) = data.get(2..4) {
                    self.language = u16::from_le_bytes([l[0], l[1]]);
                }
                // the strings the device descriptor names, then the
                // configuration; the device descriptor is not kept, so ask
                // for indices 1 to 3, the usual ones
                for index in 1..=3 {
                    self.controls.push_back(request(
                        get_descriptor(3, index, self.language, 255),
                        Purpose::String(index),
                        ADDRESS,
                    ));
                }
                self.controls.push_back(request(
                    [0x00, 9, 1, 0, 0, 0, 0, 0],
                    Purpose::SetConfiguration,
                    ADDRESS,
                ));
            }
            Purpose::String(index) => {
                let units: Vec<u16> = data
                    .get(2..)
                    .unwrap_or(&[])
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|c| u16::from_le_bytes(*c))
                    .collect();
                let text = String::from_utf16_lossy(&units);
                match index {
                    1 => self.info.manufacturer = text,
                    2 => self.info.product_name = text,
                    _ => self.info.serial = text,
                }
            }
            Purpose::SetConfiguration => {
                self.state = State::Configured;
                self.ports = find_ports(&self.config);
                for n in 0..self.ports.len() {
                    let port = &mut self.ports[n];
                    if port.vendor {
                        continue;
                    }
                    port.line_coding = (self.default_baud, 0, 0, 8);
                    port.dtr = true;
                    port.rts = true;
                    let interface = port.interface;
                    self.controls.push_back(Control::new(
                        [0x21, 0x20, 0, 0, interface, 0, 7, 0],
                        Self::coding(self.default_baud),
                        Purpose::Port,
                        ADDRESS,
                    ));
                    self.controls.push_back(Control::new(
                        [0x21, 0x22, 3, 0, interface, 0, 0, 0],
                        Vec::new(),
                        Purpose::Port,
                        ADDRESS,
                    ));
                }
                self.notes.push(format!(
                    "USB: {:04x}:{:04x} \"{}\" \"{}\" serial \"{}\" configured, {} port(s)",
                    self.info.vendor,
                    self.info.product,
                    self.info.manufacturer,
                    self.info.product_name,
                    self.info.serial,
                    self.ports.len()
                ));
            }
            Purpose::Port => {}
        }
    }
}

enum Step {
    /// A transaction went through, carrying that many bytes.
    Moved(usize),
    /// The transfer ended with this transaction.
    Done(usize),
    /// NAKed: try again when the device changes something.
    Wait,
    Failed(String),
}

/// The ports of a configuration descriptor: a communications interface
/// (class 2, subclass 2) and the bulk endpoints of the data interface (class
/// 10) after it, or a vendor interface (class 0xFF) and its bulk endpoints.
fn find_ports(config: &[u8]) -> Vec<Port> {
    let mut ports = Vec::new();
    let mut i = 0;
    let mut current: Option<Port> = None;
    let mut in_data = false;
    while i + 2 <= config.len() {
        let len = usize::from(config[i]);
        if len < 2 || i + len > config.len() {
            break;
        }
        let d = &config[i..i + len];
        match d[1] {
            // interface
            4 if len >= 9 => {
                let (class, subclass) = (d[5], d[6]);
                if (class == 2 && subclass == 2) || class == 0xFF {
                    if let Some(p) = current.take().filter(|p| p.ep_in != 0 && p.ep_out != 0) {
                        ports.push(p);
                    }
                    current = Some(Port {
                        interface: d[2],
                        vendor: class == 0xFF,
                        ..Port::default()
                    });
                    in_data = class == 0xFF;
                } else {
                    in_data = class == 10 && current.is_some();
                }
            }
            // endpoint
            5 if len >= 7 && in_data => {
                if let Some(p) = current.as_mut()
                    && d[3] & 3 == 2
                {
                    let mps = usize::from(u16::from_le_bytes([d[4], d[5]]));
                    if d[2] & 0x80 != 0 {
                        p.ep_in = d[2] & 0xF;
                        p.mps_in = mps;
                    } else {
                        p.ep_out = d[2] & 0xF;
                        p.mps_out = mps;
                    }
                }
            }
            _ => {}
        }
        i += len;
    }
    if let Some(p) = current.filter(|p| p.ep_in != 0 && p.ep_out != 0) {
        ports.push(p);
    }
    ports
}
