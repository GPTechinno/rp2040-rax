//! The XIP controller (XIP_CTRL), its SSI (a DW_apb_ssi, datasheet 4.10)
//! and the serial NOR flash behind it.
//!
//! The core reads the flash through the XIP addresses directly (the bus
//! serves them from the flash's bytes, whatever the SSI is set to). The SSI
//! itself shifts frames out of its TX FIFO into the flash and the flash's
//! answers into its RX FIFO, a frame of `DFS_32 + 1` bits taking that many
//! cycles of clk_sys × BAUDR; it selects the flash while it has frames to
//! shift (its chip select, unless IO_QSPI's override forces SS). In EEPROM
//! read mode it then shifts in CTRLR1.NDF + 1 frames. The frames of the
//! dual and quad formats (the XIP's own reads, which the boot stage 2 sets
//! up) reach the flash as nothing, and read back zero.
//!
//! The flash is a Winbond W25Q-like device: the standard SPI commands read,
//! fast read, read status 1-3, write enable and disable, write status, page
//! program, 4 KB, 32 KB and 64 KB and chip erase, unique ID, JEDEC ID, SFDP,
//! release from power-down. Program and erase happen when the chip select
//! goes high, at once (the status's BUSY never shows).

use std::collections::VecDeque;

use super::clocks::Freqs;
use super::gpio::Io;
use super::{Ctx, XIP_CTRL};

const FIFO_DEPTH: usize = 16;
/// SR bits.
const SR_BUSY: u32 = 1 << 0;
const SR_TFNF: u32 = 1 << 1;
const SR_TFE: u32 = 1 << 2;
const SR_RFNE: u32 = 1 << 3;
const SR_RFF: u32 = 1 << 4;
/// CTRLR0.TMOD values.
const TMOD_TX_AND_RX: u32 = 0;
const TMOD_TX_ONLY: u32 = 1;
const TMOD_RX_ONLY: u32 = 2;
const TMOD_EEPROM: u32 = 3;

#[derive(Debug, Clone)]
pub struct Xip {
    ctrl: u32,
    xip_regs: [u32; 8],
    ssi: [u32; 64],
    tx: VecDeque<u32>,
    rx: VecDeque<u32>,
    /// The SSI selects the flash (a transfer under way).
    selecting: bool,
    /// The end of the frame being shifted, and what it carries out.
    frame: Option<(u64, Option<u32>)>,
    /// Frames left to shift in (EEPROM read, RX only).
    to_receive: u32,
    pub flash: SpiFlash,
}

impl Xip {
    pub fn new(flash_size: usize) -> Self {
        let mut ssi = [0; 64];
        ssi[0x58 / 4] = 0x5153_5049; // IDR
        ssi[0x5C / 4] = 0x3430_312A; // SSI_VERSION_ID
        ssi[0xF4 / 4] = 0x0300_0000; // SPI_CTRLR0
        Self {
            ctrl: 0x3,
            xip_regs: [0; 8],
            ssi,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            selecting: false,
            frame: None,
            to_receive: 0,
            flash: SpiFlash::new(flash_size),
        }
    }

    pub fn reset(&mut self) {
        let flash = self.flash.clone();
        *self = Self::new(flash.size);
        self.flash = flash;
        self.flash.selected = false;
    }

    fn reg(&self, offset: u32) -> u32 {
        self.ssi[(offset as usize / 4) & 63]
    }

    fn tmod(&self) -> u32 {
        (self.reg(0x00) >> 8) & 3
    }

    fn standard(&self) -> bool {
        (self.reg(0x00) >> 21) & 3 == 0
    }

    fn frame_bits(&self) -> u64 {
        u64::from((self.reg(0x00) >> 16) & 0x1F) + 1
    }

    fn frame_time(&self, freqs: &Freqs) -> Option<u64> {
        let baud = u64::from(self.reg(0x14) & 0xFFFE);
        let period = Freqs::period(freqs.sys);
        (baud > 0 && period > 0).then(|| self.frame_bits() * baud * period)
    }

    fn enabled(&self) -> bool {
        self.reg(0x08) & 1 != 0
    }

    /// Tells the flash whether it is selected now (the SSI, or IO_QSPI's
    /// override of SS).
    pub fn sync_cs(&mut self, io: &Io) {
        let selected = io.flash_selected(self.selecting);
        if selected == self.flash.selected {
            return;
        }
        if selected {
            self.flash.select();
        } else {
            self.flash.deselect();
        }
    }

    /// Applies to `flash` the programs and erases the flash took since the
    /// last call; the ranges changed (offsets and lengths).
    pub fn commit(&mut self, flash: &mut [u8]) -> Vec<(u32, u32)> {
        self.flash.commit(flash)
    }

    /// Shifts the frames due by `ctx.now`.
    fn advance(&mut self, ctx: &mut Ctx, freqs: &Freqs, io: &Io) {
        let Some(frame_time) = self.frame_time(freqs).filter(|_| self.enabled()) else {
            return;
        };
        loop {
            if let Some((end, out)) = self.frame {
                if end > ctx.now {
                    return;
                }
                self.frame = None;
                let mut answer = 0;
                if self.standard() {
                    self.sync_cs(io);
                    if self.flash.selected
                        && let Some(flash) = ctx.flash
                    {
                        let bits = self.frame_bits();
                        let word = out.unwrap_or(0);
                        // the frame's bytes, most significant first
                        let bytes = bits.div_ceil(8) as u32;
                        for i in (0..bytes).rev() {
                            let byte = self.flash.exchange((word >> (8 * i)) as u8, flash);
                            answer = (answer << 8) | u32::from(byte);
                        }
                    }
                }
                let keep = out.is_none() || matches!(self.tmod(), TMOD_TX_AND_RX);
                if keep && self.rx.len() < FIFO_DEPTH {
                    self.rx.push_back(answer);
                }
                let start = end;
                if !self.start_frame(start, frame_time) {
                    self.selecting = false;
                    self.sync_cs(io);
                    return;
                }
            } else {
                if !self.start_frame(ctx.now, frame_time) {
                    if self.selecting {
                        self.selecting = false;
                        self.sync_cs(io);
                    }
                    return;
                }
                self.sync_cs(io);
            }
        }
    }

    /// Starts the next frame at `at`, if there is one.
    fn start_frame(&mut self, at: u64, frame_time: u64) -> bool {
        if let Some(word) = self.tx.pop_front() {
            self.selecting = true;
            self.frame = Some((at + frame_time, Some(word)));
            if self.tx.is_empty() && self.tmod() == TMOD_EEPROM {
                self.to_receive = (self.reg(0x04) & 0xFFFF) + 1;
            }
            return true;
        }
        if self.to_receive > 0 {
            self.to_receive -= 1;
            self.selecting = true;
            self.frame = Some((at + frame_time, None));
            return true;
        }
        false
    }

    fn sr(&self) -> u32 {
        let mut sr = 0;
        if self.frame.is_some() || !self.tx.is_empty() || self.to_receive > 0 {
            sr |= SR_BUSY;
        }
        if self.tx.len() < FIFO_DEPTH {
            sr |= SR_TFNF;
        }
        if self.tx.is_empty() {
            sr |= SR_TFE;
        }
        if !self.rx.is_empty() {
            sr |= SR_RFNE;
        }
        if self.rx.len() >= FIFO_DEPTH {
            sr |= SR_RFF;
        }
        sr
    }

    pub fn peek(&self, base: u32, offset: u32) -> u32 {
        if base == XIP_CTRL {
            return match offset {
                0x00 => self.ctrl,
                // STAT: FLUSH_READY, FIFO_EMPTY
                0x08 => 0x3,
                o => self.xip_regs.get(o as usize / 4).copied().unwrap_or(0),
            };
        }
        match offset {
            0x20 => self.tx.len() as u32,
            0x24 => self.rx.len() as u32,
            0x28 => self.sr(),
            0x60..=0x9C => self.rx.front().copied().unwrap_or(0),
            o => self.reg(o),
        }
    }

    pub fn read(&mut self, base: u32, offset: u32, ctx: &mut Ctx, freqs: &Freqs, io: &Io) -> u32 {
        if base == XIP_CTRL {
            return self.peek(base, offset);
        }
        self.advance(ctx, freqs, io);
        match offset {
            0x60..=0x9C => self.rx.pop_front().unwrap_or(0),
            o => self.peek(base, o),
        }
    }

    pub fn write(
        &mut self,
        base: u32,
        offset: u32,
        value: u32,
        ctx: &mut Ctx,
        freqs: &Freqs,
        io: &Io,
    ) {
        if base == XIP_CTRL {
            match offset {
                0x00 => self.ctrl = value & 0xB,
                0x04 | 0x08 => {}
                o => {
                    if let Some(r) = self.xip_regs.get_mut(o as usize / 4) {
                        *r = value;
                    }
                }
            }
            return;
        }
        self.advance(ctx, freqs, io);
        match offset {
            0x08 => {
                self.ssi[2] = value & 1;
                if value & 1 == 0 {
                    // disabling empties the FIFOs and ends a transfer
                    self.tx.clear();
                    self.rx.clear();
                    self.frame = None;
                    self.to_receive = 0;
                    self.selecting = false;
                    self.sync_cs(io);
                }
            }
            0x20 | 0x24 | 0x28 | 0x58 | 0x5C => {}
            0x60..=0x9C => {
                if self.enabled() && self.tx.len() < FIFO_DEPTH {
                    self.tx.push_back(value);
                    if self.tmod() == TMOD_RX_ONLY {
                        // a write starts the reception of NDF + 1 frames
                        self.tx.clear();
                        self.to_receive = (self.reg(0x04) & 0xFFFF) + 1;
                    }
                }
            }
            o => self.ssi[(o as usize / 4) & 63] = value,
        }
        let _ = TMOD_TX_ONLY;
        self.advance(ctx, freqs, io);
    }
}

/// A serial NOR flash on the SSI's standard SPI frames.
#[derive(Debug, Clone)]
pub struct SpiFlash {
    pub size: usize,
    pub selected: bool,
    /// The bytes received since the chip select went low.
    received: Vec<u8>,
    status: [u8; 3],
    pub unique_id: [u8; 8],
    /// The JEDEC ID: manufacturer, memory type, capacity.
    pub jedec_id: [u8; 3],
    /// Programs and erases taken, not applied yet.
    pending: Vec<Op>,
}

/// A program (start, bytes) or an erase (start, size) of the flash.
#[derive(Debug, Clone)]
enum Op {
    Program(usize, Vec<u8>),
    Erase(usize, usize),
}

const WIP: u8 = 1;
const WEL: u8 = 2;

impl SpiFlash {
    pub fn new(size: usize) -> Self {
        let capacity = size.max(1).next_power_of_two().trailing_zeros() as u8;
        Self {
            size,
            selected: false,
            received: Vec::new(),
            status: [0, 0, 0],
            unique_id: [0xE6, 0x61, 0x38, 0x52, 0x83, 0x2A, 0x4F, 0x2D],
            jedec_id: [0xEF, 0x40, capacity],
            pending: Vec::new(),
        }
    }

    pub fn select(&mut self) {
        self.selected = true;
        self.received.clear();
    }

    fn address(&self) -> usize {
        let b = &self.received;
        ((usize::from(b[1]) << 16) | (usize::from(b[2]) << 8) | usize::from(b[3]))
            % self.size.max(1)
    }

    /// The SFDP table: a header, one parameter header, the basic parameter
    /// table's first two words (its density).
    fn sfdp(&self, at: usize) -> u8 {
        let bits = (self.size as u64 * 8).saturating_sub(1) as u32;
        let mut table = [0xFFu8; 0x88];
        table[..16].copy_from_slice(&[
            b'S', b'F', b'D', b'P', 0x06, 0x01, 0x00, 0xFF, 0x00, 0x06, 0x01, 0x10, 0x80, 0x00,
            0x00, 0xFF,
        ]);
        table[0x80..0x84].copy_from_slice(&0xFFF9_20E5u32.to_le_bytes());
        table[0x84..0x88].copy_from_slice(&bits.to_le_bytes());
        table.get(at).copied().unwrap_or(0xFF)
    }

    /// One byte each way.
    pub fn exchange(&mut self, out: u8, flash: &[u8]) -> u8 {
        if !self.selected {
            return 0xFF;
        }
        self.received.push(out);
        let n = self.received.len();
        let cmd = self.received[0];
        // the byte the flash shifts out while this one comes in
        let data = |skip: usize| -> Option<usize> { (n > skip).then(|| n - skip - 1) };
        match cmd {
            0x03 => data(4).map_or(0xFF, |i| self.byte(flash, self.address() + i)),
            0x0B => data(5).map_or(0xFF, |i| self.byte(flash, self.address() + i)),
            0x05 => self.status[0],
            0x35 => self.status[1],
            0x15 => self.status[2],
            0x4B => data(5).map_or(0xFF, |i| self.unique_id[i % 8]),
            0x9F => data(1).map_or(0xFF, |i| self.jedec_id[i % 3]),
            0x5A => data(5).map_or(0xFF, |i| {
                let at = self.address() + i;
                self.sfdp(at)
            }),
            0xAB => data(4).map_or(0xFF, |_| self.jedec_id[2] - 1),
            0x90 => data(4).map_or(0xFF, |i| {
                if i % 2 == 0 {
                    self.jedec_id[0]
                } else {
                    self.jedec_id[2] - 1
                }
            }),
            _ => 0xFF,
        }
    }

    fn byte(&self, flash: &[u8], at: usize) -> u8 {
        flash.get(at % self.size.max(1)).copied().unwrap_or(0xFF)
    }

    /// The chip select goes high: a write command takes effect, a program or
    /// an erase when [`SpiFlash::commit`] next applies it.
    pub fn deselect(&mut self) {
        self.selected = false;
        let received = std::mem::take(&mut self.received);
        let Some(&cmd) = received.first() else {
            return;
        };
        let writable = self.status[0] & WEL != 0;
        match cmd {
            0x06 => self.status[0] |= WEL,
            0x04 => self.status[0] &= !WEL,
            0x01 if writable => {
                if let Some(&s1) = received.get(1) {
                    self.status[0] = (s1 & !(WIP | WEL)) | (self.status[0] & (WIP | WEL));
                }
                if let Some(&s2) = received.get(2) {
                    self.status[1] = s2;
                }
            }
            0x31 if writable => {
                if let Some(&s2) = received.get(1) {
                    self.status[1] = s2;
                }
            }
            0x11 if writable => {
                if let Some(&s3) = received.get(1) {
                    self.status[2] = s3;
                }
            }
            0x02 if writable && received.len() > 4 => {
                self.received = received;
                let start = self.address();
                let data = self.received[4..].to_vec();
                self.received.clear();
                self.pending.push(Op::Program(start, data));
            }
            0x20 | 0x52 | 0xD8 if writable && received.len() >= 4 => {
                self.received = received;
                let size = match cmd {
                    0x20 => 0x1000,
                    0x52 => 0x8000,
                    _ => 0x10000,
                };
                let start = self.address() & !(size - 1);
                self.received.clear();
                self.pending.push(Op::Erase(start, size));
            }
            0xC7 | 0x60 if writable => self.pending.push(Op::Erase(0, self.size)),
            _ => return,
        }
        if matches!(
            cmd,
            0x01 | 0x31 | 0x11 | 0x02 | 0x20 | 0x52 | 0xD8 | 0xC7 | 0x60
        ) {
            self.status[0] &= !WEL;
        }
    }

    /// Applies the programs and erases taken to `flash`; the ranges changed.
    pub fn commit(&mut self, flash: &mut [u8]) -> Vec<(u32, u32)> {
        let mut changed = Vec::new();
        for op in std::mem::take(&mut self.pending) {
            match op {
                // within the page, wrapping
                Op::Program(start, data) => {
                    let page = start & !0xFF;
                    for (i, b) in data.into_iter().enumerate() {
                        if let Some(cell) = flash.get_mut(page + ((start + i) & 0xFF)) {
                            *cell &= b;
                        }
                    }
                    changed.push((page as u32, 0x100));
                }
                Op::Erase(start, size) => {
                    if let Some(block) = flash.get_mut(start..(start + size).min(flash.len())) {
                        block.fill(0xFF);
                    }
                    changed.push((start as u32, size as u32));
                }
            }
        }
        changed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn command(flash: &mut SpiFlash, image: &mut [u8], bytes: &[u8]) -> Vec<u8> {
        flash.select();
        let out = bytes.iter().map(|&b| flash.exchange(b, image)).collect();
        flash.deselect();
        flash.commit(image);
        out
    }

    #[test]
    fn the_flash_programs_erases_and_reads() {
        let mut image = vec![0xFF; 0x20_0000];
        let mut flash = SpiFlash::new(image.len());
        assert_eq!(
            command(&mut flash, &mut image, &[0x9F, 0, 0, 0])[1..],
            [0xEF, 0x40, 0x15]
        );
        command(&mut flash, &mut image, &[0x02, 0, 0x10, 0x00, 0x12, 0x34]);
        assert_eq!(image[0x1000], 0xFF, "no write enable");
        command(&mut flash, &mut image, &[0x06]);
        assert_eq!(command(&mut flash, &mut image, &[0x05, 0])[1], WEL);
        command(&mut flash, &mut image, &[0x02, 0, 0x10, 0xFF, 0x12, 0x34]);
        assert_eq!(
            (image[0x10FF], image[0x1000]),
            (0x12, 0x34),
            "wraps in the page"
        );
        let read = command(&mut flash, &mut image, &[0x03, 0, 0x10, 0xFF, 0, 0]);
        assert_eq!(read[4..], [0x12, 0xFF]);
        command(&mut flash, &mut image, &[0x06]);
        command(&mut flash, &mut image, &[0x20, 0, 0x10, 0x80]);
        assert!(image[0x1000..0x2000].iter().all(|&b| b == 0xFF));
        let uid = command(
            &mut flash,
            &mut image,
            &[0x4B, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        );
        assert_eq!(uid[5..], flash.unique_id);
    }
}
