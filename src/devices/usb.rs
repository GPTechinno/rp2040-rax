//! The USB controller in device mode (datasheet 4.1) and its 4 KB DPRAM,
//! with a USB host on the other end of the cable ([`crate::host::Host`]).
//!
//! The host's transactions act on the DPRAM as the controller does: a SETUP
//! lands in its first 8 bytes and sets SIE_STATUS.SETUP_REC; an IN takes
//! the buffer of an endpoint whose buffer control says AVAILABLE (NAK
//! otherwise, STALL if asked), an OUT fills one, and either clears AVAILABLE,
//! sets FULL and LENGTH for an OUT, and raises the endpoint's bit of
//! BUFF_STATUS. Endpoint 0 uses the buffer at 0x100 both ways; the others
//! the buffer their endpoint control names, once enabled. A bus reset sets
//! SIE_STATUS.BUS_RESET. Interrupts: INTR's bits from SIE_STATUS and
//! BUFF_STATUS, masked by INTE, forced by INTF.
//!
//! The host notices the device's changes to the DPRAM a microsecond after
//! them.

use crate::host::Host;

const DPRAM_SIZE: usize = 0x1000;
/// SIE_CTRL bits.
const SIE_PULLUP_EN: u32 = 1 << 16;
const SIE_EP0_INT_1BUF: u32 = 1 << 29;
/// SIE_STATUS bits.
const ST_VBUS_DETECTED: u32 = 1 << 0;
const ST_SUSPENDED: u32 = 1 << 4;
const ST_RESUME: u32 = 1 << 11;
const ST_CONNECTED: u32 = 1 << 16;
const ST_SETUP_REC: u32 = 1 << 17;
const ST_TRANS_COMPLETE: u32 = 1 << 18;
const ST_BUS_RESET: u32 = 1 << 19;
const ST_DATA_SEQ_ERROR: u32 = 1 << 31;
const ST_W1C: u32 = 0xFF0F_0C10;
/// INTR bits.
const INT_TRANS_COMPLETE: u32 = 1 << 3;
const INT_BUFF_STATUS: u32 = 1 << 4;
const INT_ERROR_DATA_SEQ: u32 = 1 << 5;
const INT_VBUS_DETECT: u32 = 1 << 11;
const INT_BUS_RESET: u32 = 1 << 12;
const INT_DEV_SUSPEND: u32 = 1 << 14;
const INT_DEV_RESUME: u32 = 1 << 15;
const INT_SETUP_REQ: u32 = 1 << 16;
/// Buffer control bits (buffer 0).
const BUF_LENGTH: u32 = 0x3FF;
const BUF_AVAILABLE: u32 = 1 << 10;
const BUF_STALL: u32 = 1 << 11;
const BUF_PID: u32 = 1 << 13;
const BUF_FULL: u32 = 1 << 15;
/// Endpoint control bits.
const EP_ENABLE: u32 = 1 << 31;
const EP_INTERRUPT_PER_BUFF: u32 = 1 << 29;
/// The host's latency after a change of the device's.
const NOTICE: u64 = 1_000_000;

/// The answer to a transaction.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Handshake {
    /// IN: the data and its PID (true: DATA1).
    Data(Vec<u8>, bool),
    Ack,
    Nak,
    Stall,
    /// No answer: the endpoint is not enabled.
    Timeout,
}

/// The controller's registers and DPRAM, as the host reaches them.
#[derive(Debug, Clone)]
pub struct Device {
    regs: [u32; 0x9C / 4 + 1],
    sie_status: u32,
    buff_status: u32,
    pub dpram: Vec<u8>,
    /// The device changed something the host may be waiting for.
    pub changed: bool,
    pub notes: Vec<String>,
}

impl Default for Device {
    fn default() -> Self {
        Self {
            regs: [0; 0x9C / 4 + 1],
            sie_status: 0,
            buff_status: 0,
            dpram: vec![0; DPRAM_SIZE],
            changed: false,
            notes: Vec::new(),
        }
    }
}

impl Device {
    fn reg(&self, offset: u32) -> u32 {
        self.regs[offset as usize / 4]
    }

    fn word(&self, offset: usize) -> u32 {
        u32::from_le_bytes(self.dpram[offset..offset + 4].try_into().unwrap_or([0; 4]))
    }

    fn set_word(&mut self, offset: usize, value: u32) {
        self.dpram[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
    }

    /// The pull-up on D+: the device shows itself to the host.
    pub fn pullup(&self) -> bool {
        self.reg(0x40) & 1 != 0 && self.reg(0x4C) & SIE_PULLUP_EN != 0
    }

    /// The device's address (ADDR_ENDP).
    pub fn address(&self) -> u8 {
        (self.reg(0x00) & 0x7F) as u8
    }

    pub fn bus_reset(&mut self) {
        self.sie_status |= ST_BUS_RESET;
    }

    pub fn setup(&mut self, packet: [u8; 8]) {
        self.dpram[..8].copy_from_slice(&packet);
        self.sie_status |= ST_SETUP_REC;
        // a SETUP disarms the stalls of endpoint 0
        self.regs[0x68 / 4] = 0;
    }

    /// The offsets of endpoint `ep`'s buffer control and buffer, in or out.
    fn endpoint(&self, ep: u8, input: bool) -> Option<(usize, usize, bool)> {
        let ep = usize::from(ep & 0xF);
        let bufctrl = 0x80 + 8 * ep + if input { 0 } else { 4 };
        if ep == 0 {
            let interrupt = self.reg(0x4C) & SIE_EP0_INT_1BUF != 0;
            return Some((bufctrl, 0x100, interrupt));
        }
        let epctrl = self.word(8 * ep + if input { 0 } else { 4 });
        if epctrl & EP_ENABLE == 0 {
            return None;
        }
        Some((
            bufctrl,
            (epctrl & 0xFFFF) as usize & !0x3F,
            epctrl & EP_INTERRUPT_PER_BUFF != 0,
        ))
    }

    fn stalled(&self, ep: u8, input: bool, bufctrl: u32) -> bool {
        if bufctrl & BUF_STALL == 0 {
            return false;
        }
        // endpoint 0 stalls only while EP_STALL_ARM is set too
        ep != 0 || self.reg(0x68) & if input { 1 } else { 2 } != 0
    }

    fn buffer_done(&mut self, ep: u8, input: bool, interrupt: bool) {
        if interrupt {
            self.buff_status |= 1 << (2 * u32::from(ep & 0xF) + u32::from(!input));
        }
        self.sie_status |= ST_TRANS_COMPLETE;
    }

    /// An IN token to endpoint `ep`.
    pub fn transact_in(&mut self, ep: u8) -> Handshake {
        let Some((ctrl_at, buf, interrupt)) = self.endpoint(ep, true) else {
            return Handshake::Timeout;
        };
        let ctrl = self.word(ctrl_at);
        if self.stalled(ep, true, ctrl) {
            return Handshake::Stall;
        }
        if ctrl & BUF_AVAILABLE == 0 {
            return Handshake::Nak;
        }
        let len = (ctrl & BUF_LENGTH) as usize;
        let data = self.dpram[buf..(buf + len).min(DPRAM_SIZE)].to_vec();
        self.set_word(ctrl_at, ctrl & !(BUF_AVAILABLE | BUF_FULL));
        self.buffer_done(ep, true, interrupt);
        Handshake::Data(data, ctrl & BUF_PID != 0)
    }

    /// An OUT token to endpoint `ep` with `data` as DATA0 or DATA1 (`pid`).
    pub fn transact_out(&mut self, ep: u8, data: &[u8], pid: bool) -> Handshake {
        let Some((ctrl_at, buf, interrupt)) = self.endpoint(ep, false) else {
            return Handshake::Timeout;
        };
        let ctrl = self.word(ctrl_at);
        if self.stalled(ep, false, ctrl) {
            return Handshake::Stall;
        }
        if ctrl & BUF_AVAILABLE == 0 {
            return Handshake::Nak;
        }
        if (ctrl & BUF_PID != 0) != pid {
            self.sie_status |= ST_DATA_SEQ_ERROR;
            self.notes.push(format!(
                "USB: OUT to endpoint {ep} with DATA{}, the device expects DATA{}",
                u8::from(pid),
                u8::from(!pid)
            ));
        }
        let room = (ctrl & BUF_LENGTH) as usize;
        let len = data.len().min(room).min(DPRAM_SIZE - buf);
        self.dpram[buf..buf + len].copy_from_slice(&data[..len]);
        let ctrl = (ctrl & !(BUF_AVAILABLE | BUF_LENGTH)) | BUF_FULL | len as u32;
        self.set_word(ctrl_at, ctrl);
        self.buffer_done(ep, false, interrupt);
        Handshake::Ack
    }

    fn sie_status(&self) -> u32 {
        let mut st = self.sie_status;
        let pwr = self.reg(0x78);
        // USB_PWR: VBUS_DETECT with its override, or the cable's VBUS
        if pwr & (1 << 3) == 0 || pwr & (1 << 2) != 0 {
            st |= ST_VBUS_DETECTED;
        }
        if self.pullup() {
            st |= ST_CONNECTED;
        }
        st
    }

    fn intr(&self) -> u32 {
        let st = self.sie_status();
        let mut intr = 0;
        let map = [
            (ST_TRANS_COMPLETE, INT_TRANS_COMPLETE),
            (ST_DATA_SEQ_ERROR, INT_ERROR_DATA_SEQ),
            (ST_VBUS_DETECTED, INT_VBUS_DETECT),
            (ST_BUS_RESET, INT_BUS_RESET),
            (ST_SUSPENDED, INT_DEV_SUSPEND),
            (ST_RESUME, INT_DEV_RESUME),
            (ST_SETUP_REC, INT_SETUP_REQ),
        ];
        for (status, bit) in map {
            if st & status != 0 {
                intr |= bit;
            }
        }
        if self.buff_status != 0 {
            intr |= INT_BUFF_STATUS;
        }
        intr
    }

    pub fn irq(&self) -> bool {
        (self.intr() & self.reg(0x90)) | self.reg(0x94) != 0
    }

    pub fn peek(&self, offset: u32) -> u32 {
        match offset {
            0x50 => self.sie_status(),
            0x58 => self.buff_status,
            0x5C => self.buff_status,
            0x8C => self.intr(),
            0x98 => (self.intr() & self.reg(0x90)) | self.reg(0x94),
            o if (o as usize) < self.regs.len() * 4 => self.reg(o),
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            0x50 => self.sie_status &= !(value & ST_W1C),
            0x58 => self.buff_status &= !value,
            0x5C | 0x8C | 0x98 => {}
            o if (o as usize) < self.regs.len() * 4 => self.regs[o as usize / 4] = value,
            _ => {}
        }
        self.changed = true;
    }
}

#[derive(Default)]
pub struct Usb {
    pub dev: Device,
    pub host: Host,
    /// The device is on another host's bus, which drives [`Usb::dev`]:
    /// [`Usb::host`] stays idle.
    pub external_host: bool,
    /// When the host looks next.
    next: Option<u64>,
}

impl Usb {
    /// The controller's registers back to their reset values (the DPRAM
    /// keeps its bytes); the host sees the device go.
    pub fn reset(&mut self, now: u64) {
        let dpram = std::mem::take(&mut self.dev.dpram);
        self.dev = Device {
            dpram,
            ..Device::default()
        };
        self.next = Some(now);
    }

    pub fn dpram_read(&self, offset: u32) -> u32 {
        self.dev.word(offset as usize & !3 & (DPRAM_SIZE - 4))
    }

    pub fn dpram_write(&mut self, offset: u32, size: u32, value: u32, now: u64) {
        let offset = offset as usize & (DPRAM_SIZE - 1);
        let bytes = value.to_le_bytes();
        for i in 0..size as usize {
            if offset + i < DPRAM_SIZE {
                self.dev.dpram[offset + i] = bytes[i];
            }
        }
        if offset < 0x100 {
            self.notice(now);
        }
    }

    fn notice(&mut self, now: u64) {
        let at = now + NOTICE;
        self.next = Some(self.next.map_or(at, |n| n.min(at)));
    }

    pub fn peek(&self, offset: u32) -> u32 {
        self.dev.peek(offset)
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64) {
        self.dev.write(offset, value);
        self.notice(now);
    }

    pub fn irq(&self) -> bool {
        self.dev.irq()
    }

    /// Runs the host up to `now`; when it looks next.
    pub fn update(&mut self, now: u64) -> Option<u64> {
        if self.external_host {
            return None;
        }
        if self.host.has_work() {
            self.notice(now);
        }
        while let Some(t) = self.next.filter(|&t| t <= now) {
            self.next = self.host.poll(t, &mut self.dev);
        }
        self.next
    }

    pub fn take_notes(&mut self) -> Vec<String> {
        let mut notes = std::mem::take(&mut self.dev.notes);
        notes.append(&mut self.host.notes);
        notes
    }
}
