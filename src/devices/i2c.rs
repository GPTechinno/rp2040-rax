//! I2C0 and I2C1 as masters, Synopsys DW_apb_i2c (datasheet 4.3), with the
//! devices of the board on their bus.
//!
//! The commands of IC_DATA_CMD run in turn at the bus's pace: a START (or
//! RESTART, or a change of direction) addresses IC_TAR, then each command
//! writes or reads a byte, nine SCL periods each (HCNT + LCNT cycles of
//! clk_peri), and its STOP bit ends the transfer. The master acknowledges
//! every byte it reads but the one before a STOP. An address or a byte the
//! device does not acknowledge aborts the transfer: TX_ABRT with its source,
//! the commands left flushed until IC_CLR_TX_ABRT is read, a STOP. Without
//! a STOP the master holds the bus once its FIFO is empty.

use std::collections::{BTreeMap, VecDeque};

use super::clocks::Freqs;

/// A device on an I2C bus.
pub trait I2cDevice: Send {
    /// A START (or repeated START) addressed this device, for reading or
    /// writing. Returns the ACK.
    fn start(&mut self, read: bool) -> bool {
        let _ = read;
        true
    }
    /// A byte written by the master. Returns the ACK.
    fn write(&mut self, byte: u8) -> bool;
    /// A byte read by the master; `ack` is the master's acknowledge of it.
    fn read(&mut self, ack: bool) -> u8;
    /// STOP condition.
    fn stop(&mut self) {}
}

/// The devices on one bus, by 7-bit address.
pub type I2cBus = BTreeMap<u8, Box<dyn I2cDevice>>;

const FIFO_DEPTH: usize = 16;
/// RAW_INTR_STAT bits.
const RX_UNDER: u32 = 1 << 0;
const RX_OVER: u32 = 1 << 1;
const RX_FULL: u32 = 1 << 2;
const TX_OVER: u32 = 1 << 3;
const TX_EMPTY: u32 = 1 << 4;
const TX_ABRT: u32 = 1 << 6;
const ACTIVITY: u32 = 1 << 8;
const STOP_DET: u32 = 1 << 9;
const START_DET: u32 = 1 << 10;
const RESTART_DET: u32 = 1 << 12;
/// The latched bits, cleared by their IC_CLR registers.
const LATCHED: u32 = RX_UNDER
    | RX_OVER
    | TX_OVER
    | TX_ABRT
    | ACTIVITY
    | STOP_DET
    | START_DET
    | RESTART_DET
    | (1 << 5)
    | (1 << 7)
    | (1 << 11);
/// TX_ABRT_SOURCE bits.
const ABRT_7B_ADDR_NOACK: u32 = 1 << 0;
const ABRT_TXDATA_NOACK: u32 = 1 << 3;
/// IC_DATA_CMD bits.
const CMD_READ: u32 = 1 << 8;
const CMD_STOP: u32 = 1 << 9;
const CMD_RESTART: u32 = 1 << 10;
/// IC_CON.TX_EMPTY_CTRL.
const CON_TX_EMPTY_CTRL: u32 = 1 << 8;

pub struct I2c {
    con: u32,
    tar: u32,
    regs: [u32; 64],
    intr_mask: u32,
    raw: u32,
    rx_tl: u32,
    tx_tl: u32,
    enable: u32,
    abrt_source: u32,
    tx: VecDeque<u32>,
    rx: VecDeque<u8>,
    /// The command on the bus and when it ends.
    current: Option<(u64, u32)>,
    /// The device addressed and the direction, while the master holds the
    /// bus.
    addressed: Option<(u8, bool)>,
    /// Commands are flushed until IC_CLR_TX_ABRT is read.
    flushing: bool,
    pub bus: I2cBus,
}

impl Default for I2c {
    fn default() -> Self {
        let mut regs = [0; 64];
        for (offset, value) in [
            (0x08, 0x055),
            (0x14, 0x28),
            (0x18, 0x2F),
            (0x1C, 0x06),
            (0x20, 0x0D),
            (0x7C, 0x1),
            (0x94, 0x64),
            (0x98, 0x1),
            (0xA0, 0x07),
            (0xF4, 0x00FF_FFEF),
            (0xF8, 0x3230_312A),
            (0xFC, 0x4457_0140),
        ] {
            regs[offset / 4] = value;
        }
        Self {
            con: 0x65,
            tar: 0x55,
            regs,
            intr_mask: 0x8FF,
            raw: 0,
            rx_tl: 0,
            tx_tl: 0,
            enable: 0,
            abrt_source: 0,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            current: None,
            addressed: None,
            flushing: false,
            bus: I2cBus::new(),
        }
    }
}

impl I2c {
    /// The registers back to their reset values; the devices stay.
    pub fn reset(&mut self) {
        let bus = std::mem::take(&mut self.bus);
        *self = Self::default();
        self.bus = bus;
    }

    /// One SCL period, picoseconds.
    fn scl_period(&self, freqs: &Freqs) -> u64 {
        let (h, l) = if (self.con >> 1) & 3 == 1 {
            (self.regs[0x14 / 4], self.regs[0x18 / 4])
        } else {
            (self.regs[0x1C / 4], self.regs[0x20 / 4])
        };
        Freqs::period(freqs.peri) * u64::from(h + l).max(16)
    }

    fn raw_intr(&self) -> u32 {
        let mut raw = self.raw;
        if self.rx.len() > self.rx_tl as usize {
            raw |= RX_FULL;
        }
        let done = self.con & CON_TX_EMPTY_CTRL == 0 || self.current.is_none();
        if self.enable & 1 != 0 && self.tx.len() <= self.tx_tl as usize && done {
            raw |= TX_EMPTY;
        }
        raw
    }

    /// Ends a transfer: STOP on the bus.
    fn stop(&mut self) {
        if let Some((address, _)) = self.addressed.take()
            && let Some(device) = self.bus.get_mut(&address)
        {
            device.stop();
        }
        self.raw |= STOP_DET;
    }

    fn abort(&mut self, source: u32) {
        self.abrt_source |= source;
        self.raw |= TX_ABRT;
        self.tx.clear();
        self.flushing = true;
        self.stop();
    }

    /// Runs `cmd` on the bus: its START or RESTART and address if needed,
    /// its byte, its STOP.
    fn execute(&mut self, cmd: u32) {
        let read = cmd & CMD_READ != 0;
        let address = (self.tar & 0x7F) as u8;
        let restart = cmd & CMD_RESTART != 0;
        let needs_start = match self.addressed {
            None => true,
            Some((a, r)) => a != address || r != read || restart,
        };
        if needs_start {
            self.raw |= if self.addressed.is_some() {
                RESTART_DET
            } else {
                START_DET
            };
            self.raw |= ACTIVITY;
            let ack = self
                .bus
                .get_mut(&address)
                .is_some_and(|device| device.start(read));
            if !ack {
                self.addressed = Some((address, read));
                self.abort(ABRT_7B_ADDR_NOACK);
                return;
            }
            self.addressed = Some((address, read));
        }
        let stop = cmd & CMD_STOP != 0;
        if read {
            let byte = self
                .bus
                .get_mut(&address)
                .map_or(0xFF, |device| device.read(!stop));
            if self.rx.len() < FIFO_DEPTH {
                self.rx.push_back(byte);
            } else {
                self.raw |= RX_OVER;
            }
        } else {
            let ack = self
                .bus
                .get_mut(&address)
                .is_some_and(|device| device.write(cmd as u8));
            if !ack {
                self.abort(ABRT_TXDATA_NOACK);
                return;
            }
        }
        if stop {
            self.stop();
        }
    }

    /// Runs the commands due by `now`.
    fn advance(&mut self, now: u64, freqs: &Freqs) {
        if self.enable & 1 == 0 {
            return;
        }
        let period = self.scl_period(freqs);
        loop {
            match self.current {
                Some((end, cmd)) if end <= now => {
                    self.current = None;
                    self.execute(cmd);
                    if let Some(next) = self.tx.pop_front() {
                        self.current = Some((end + self.duration(next, period), next));
                    }
                }
                Some(_) => return,
                None => match self.tx.pop_front() {
                    Some(next) => self.current = Some((now + self.duration(next, period), next)),
                    None => return,
                },
            }
        }
    }

    /// How long `cmd` takes on the bus, its START and address included.
    fn duration(&self, cmd: u32, period: u64) -> u64 {
        let read = cmd & CMD_READ != 0;
        let address = (self.tar & 0x7F) as u8;
        let start = match self.addressed {
            None => true,
            Some((a, r)) => a != address || r != read || cmd & CMD_RESTART != 0,
        };
        let bits = 9 + if start { 10 } else { 0 } + if cmd & CMD_STOP != 0 { 1 } else { 0 };
        bits * period
    }

    pub fn peek(&self, offset: u32) -> u32 {
        match offset {
            0x00 => self.con,
            0x04 => self.tar,
            0x10 => self.rx.front().copied().map_or(0, u32::from),
            0x2C => self.raw_intr() & self.intr_mask,
            0x30 => self.intr_mask,
            0x34 => self.raw_intr(),
            0x38 => self.rx_tl,
            0x3C => self.tx_tl,
            0x6C => self.enable,
            0x70 => {
                let busy =
                    self.current.is_some() || self.addressed.is_some() || !self.tx.is_empty();
                u32::from(busy)
                    | (u32::from(self.tx.len() < FIFO_DEPTH) << 1)
                    | (u32::from(self.tx.is_empty()) << 2)
                    | (u32::from(!self.rx.is_empty()) << 3)
                    | (u32::from(self.rx.len() >= FIFO_DEPTH) << 4)
                    | (u32::from(busy) << 5)
            }
            0x74 => self.tx.len() as u32,
            0x78 => self.rx.len() as u32,
            0x80 => self.abrt_source,
            0x9C => self.enable & 1,
            o => self.regs[(o as usize / 4) & 63],
        }
    }

    pub fn read(&mut self, offset: u32, now: u64, freqs: &Freqs) -> u32 {
        self.advance(now, freqs);
        let value = self.peek(offset);
        match offset {
            0x10 => {
                if self.rx.pop_front().is_none() {
                    self.raw |= RX_UNDER;
                }
            }
            0x40 => {
                self.raw &= !LATCHED;
                self.abrt_source = 0;
                self.flushing = false;
            }
            0x44 => self.raw &= !RX_UNDER,
            0x48 => self.raw &= !RX_OVER,
            0x4C => self.raw &= !TX_OVER,
            0x50 => self.raw &= !(1 << 5),
            0x54 => {
                self.raw &= !TX_ABRT;
                self.abrt_source = 0;
                self.flushing = false;
            }
            0x58 => self.raw &= !(1 << 7),
            0x5C => self.raw &= !ACTIVITY,
            0x60 => self.raw &= !STOP_DET,
            0x64 => self.raw &= !START_DET,
            0x68 => self.raw &= !(1 << 11),
            0xA8 => self.raw &= !RESTART_DET,
            _ => {}
        }
        value
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64, freqs: &Freqs) {
        self.advance(now, freqs);
        match offset {
            0x00 => self.con = value & 0x7FF,
            0x04 => self.tar = value & 0xFFF,
            0x10 => {
                if self.enable & 1 == 0 || self.flushing {
                    return;
                }
                if self.tx.len() >= FIFO_DEPTH {
                    self.raw |= TX_OVER;
                } else {
                    self.tx.push_back(value & 0x7FF);
                }
            }
            0x30 => self.intr_mask = value & 0x1FFF,
            0x38 => self.rx_tl = value & 0xFF,
            0x3C => self.tx_tl = value & 0xFF,
            0x6C => {
                if value & 1 == 0 && self.enable & 1 != 0 {
                    // disabled: the FIFOs empty, a transfer under way stops
                    self.tx.clear();
                    self.rx.clear();
                    self.current = None;
                    if self.addressed.is_some() {
                        self.stop();
                    }
                }
                self.enable = value & 7;
            }
            0x2C | 0x34 | 0x40..=0x68 | 0x70..=0x80 | 0x9C | 0xA8 | 0xF4..=0xFC => {}
            o => self.regs[(o as usize / 4) & 63] = value,
        }
        self.advance(now, freqs);
    }

    /// Advances to `now`; when the command on the bus ends.
    pub fn update(&mut self, now: u64, freqs: &Freqs) -> Option<u64> {
        self.advance(now, freqs);
        self.current.map(|(end, _)| end)
    }

    pub fn irq(&self) -> bool {
        self.raw_intr() & self.intr_mask != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A register file: the first byte written is the register, the next
    /// ones are written to it, reads return it and go on.
    struct Regs {
        reg: usize,
        first: bool,
        data: [u8; 4],
    }

    impl I2cDevice for Regs {
        fn start(&mut self, read: bool) -> bool {
            self.first = !read;
            true
        }
        fn write(&mut self, byte: u8) -> bool {
            if self.first {
                self.reg = byte as usize % 4;
                self.first = false;
            } else {
                self.data[self.reg] = byte;
                self.reg = (self.reg + 1) % 4;
            }
            true
        }
        fn read(&mut self, _ack: bool) -> u8 {
            let b = self.data[self.reg];
            self.reg = (self.reg + 1) % 4;
            b
        }
    }

    #[test]
    fn a_write_read_and_a_missing_device() {
        let f = Freqs {
            peri: 125_000_000,
            ..Freqs::default()
        };
        let mut i2c = I2c::default();
        i2c.bus.insert(
            0x4C,
            Box::new(Regs {
                reg: 0,
                first: false,
                data: [1, 2, 3, 4],
            }),
        );
        i2c.write(0x04, 0x4C, 0, &f);
        i2c.write(0x6C, 1, 0, &f);
        i2c.write(0x10, 2, 0, &f);
        i2c.write(0x10, CMD_READ | CMD_RESTART, 0, &f);
        i2c.write(0x10, CMD_READ | CMD_STOP, 0, &f);
        let done = i2c.update(0, &f).unwrap();
        let mut t = done;
        while let Some(next) = i2c.update(t, &f) {
            t = next;
        }
        assert_eq!(i2c.read(0x78, t, &f), 2);
        assert_eq!(i2c.read(0x10, t, &f), 3);
        assert_eq!(i2c.read(0x10, t, &f), 4);
        assert_ne!(i2c.read(0x34, t, &f) & STOP_DET, 0);
        i2c.read(0x60, t, &f);
        i2c.write(0x6C, 0, t, &f);
        i2c.write(0x04, 0x50, t, &f);
        i2c.write(0x6C, 1, t, &f);
        i2c.write(0x10, CMD_READ | CMD_STOP, t, &f);
        i2c.update(t + 1_000_000_000, &f);
        assert_ne!(i2c.read(0x34, t + 1_000_000_000, &f) & TX_ABRT, 0);
        assert_eq!(i2c.read(0x80, t + 1_000_000_000, &f), ABRT_7B_ADDR_NOACK);
    }
}
