//! The SPI controllers (ARM PrimeCell PL022), as masters in the Motorola
//! format: their FIFOs of eight frames, the frames shifted one after the
//! other at clk_peri / (CPSDVSR × (1 + SCR)), the device on the bus (a
//! [`SpiDevice`]) taking each frame as its last bit goes and answering one,
//! their interrupts and data requests. Chip selects are the board's GPIO.

use std::collections::VecDeque;

use super::clocks::{Freqs, PS_PER_S};

/// A device on an SPI bus.
pub trait SpiDevice: Send {
    /// The frame `word` of `bits` bits, its last bit shifted at `at` with
    /// the GPIO at `pins` (the levels then, by pin); returns the frame the
    /// device shifted back.
    fn transfer(&mut self, at: u64, word: u16, bits: u32, pins: u32) -> u16;
}

const FIFO_DEPTH: usize = 8;

/// SSPCR1 bits.
const CR1_LBM: u32 = 1 << 0;
const CR1_SSE: u32 = 1 << 1;
/// SSPSR bits.
const SR_TFE: u32 = 1 << 0;
const SR_TNF: u32 = 1 << 1;
const SR_RNE: u32 = 1 << 2;
const SR_RFF: u32 = 1 << 3;
const SR_BSY: u32 = 1 << 4;
/// Interrupt bits: receive overrun, receive timeout, receive FIFO half full,
/// transmit FIFO half empty.
const INT_ROR: u32 = 1 << 0;
const INT_RT: u32 = 1 << 1;
const INT_RX: u32 = 1 << 2;
const INT_TX: u32 = 1 << 3;
/// SSPDMACR bits.
const DMA_RX: u32 = 1 << 0;
const DMA_TX: u32 = 1 << 1;
const PERIPH_ID: [u32; 8] = [0x22, 0x10, 0x34, 0x00, 0x0D, 0xF0, 0x05, 0xB1];

pub struct Spi {
    cr0: u32,
    cr1: u32,
    cpsr: u32,
    imsc: u32,
    /// The latched interrupts: receive overrun and timeout.
    ris: u32,
    dmacr: u32,
    tx: VecDeque<u16>,
    /// The frame on the bus, and when its last bit goes.
    shifting: Option<(u64, u16)>,
    rx: VecDeque<u16>,
    /// When the bus last went idle.
    idle_since: u64,
    /// The GPIO levels, as of the last look.
    pins: u32,
    /// The device on the bus, if any.
    pub device: Option<Box<dyn SpiDevice>>,
}

impl Default for Spi {
    fn default() -> Self {
        Self {
            cr0: 0,
            cr1: 0,
            cpsr: 0,
            imsc: 0,
            ris: 0,
            dmacr: 0,
            tx: VecDeque::new(),
            shifting: None,
            rx: VecDeque::new(),
            idle_since: 0,
            pins: 0,
            device: None,
        }
    }
}

impl Spi {
    /// The registers and FIFOs back to their reset values; the device stays.
    pub fn reset(&mut self) {
        let device = self.device.take();
        *self = Self::default();
        self.device = device;
    }

    /// Bits a frame.
    fn bits(&self) -> u32 {
        (self.cr0 & 0xF) + 1
    }

    /// The bit rate, from clk_peri; 0 while the prescaler is not set.
    pub fn bit_rate(&self, freqs: &Freqs) -> u64 {
        let scr = u64::from((self.cr0 >> 8) & 0xFF);
        let cpsdvsr = u64::from(self.cpsr & 0xFE);
        if cpsdvsr == 0 {
            return 0;
        }
        freqs.peri / (cpsdvsr * (1 + scr))
    }

    fn frame_time(&self, freqs: &Freqs) -> Option<u64> {
        let rate = self.bit_rate(freqs);
        (rate > 0).then(|| u64::from(self.bits()) * PS_PER_S / rate)
    }

    fn enabled(&self) -> bool {
        self.cr1 & CR1_SSE != 0
    }

    /// The raw interrupts: the latched ones and the FIFOs' levels.
    fn raw(&self) -> u32 {
        let mut ris = self.ris;
        if self.rx.len() >= FIFO_DEPTH / 2 {
            ris |= INT_RX;
        }
        if self.tx.len() <= FIFO_DEPTH / 2 {
            ris |= INT_TX;
        }
        ris
    }

    /// The frame that ended at `end` goes to the device; the one it shifted
    /// back comes into the receive FIFO.
    fn finish(&mut self, end: u64, word: u16) {
        let bits = self.bits();
        let mask = ((1u32 << bits) - 1) as u16;
        let back = if self.cr1 & CR1_LBM != 0 {
            word
        } else {
            match &mut self.device {
                Some(device) => device.transfer(end, word & mask, bits, self.pins),
                None => 0,
            }
        } & mask;
        if self.rx.len() < FIFO_DEPTH {
            self.rx.push_back(back);
        } else {
            self.ris |= INT_ROR;
        }
    }

    /// Shifts the frames due by `now`, each one right after the one before.
    fn advance(&mut self, now: u64, freqs: &Freqs) {
        if !self.enabled() {
            return;
        }
        let Some(frame) = self.frame_time(freqs) else {
            return;
        };
        loop {
            match self.shifting {
                Some((end, word)) if end <= now => {
                    self.shifting = None;
                    self.finish(end, word);
                    match self.tx.pop_front() {
                        Some(next) => self.shifting = Some((end + frame, next)),
                        None => self.idle_since = end,
                    }
                }
                Some(_) => break,
                None => match self.tx.pop_front() {
                    Some(next) => self.shifting = Some((now.max(self.idle_since) + frame, next)),
                    None => break,
                },
            }
        }
    }

    pub fn peek(&self, offset: u32) -> u32 {
        match offset {
            0x00 => self.cr0,
            0x04 => self.cr1,
            0x08 => self.rx.front().copied().map_or(0, u32::from),
            0x0C => {
                let mut sr = 0;
                if self.tx.is_empty() {
                    sr |= SR_TFE;
                }
                if self.tx.len() < FIFO_DEPTH {
                    sr |= SR_TNF;
                }
                if !self.rx.is_empty() {
                    sr |= SR_RNE;
                }
                if self.rx.len() == FIFO_DEPTH {
                    sr |= SR_RFF;
                }
                if !self.tx.is_empty() || self.shifting.is_some() {
                    sr |= SR_BSY;
                }
                sr
            }
            0x10 => self.cpsr,
            0x14 => self.imsc,
            0x18 => self.raw(),
            0x1C => self.raw() & self.imsc,
            0x24 => self.dmacr,
            0xFE0..=0xFFC => PERIPH_ID[((offset - 0xFE0) / 4) as usize],
            _ => 0,
        }
    }

    /// A read with its effects: the data register takes a frame off the
    /// receive FIFO. `pins` are the GPIO levels now.
    pub fn read(&mut self, offset: u32, now: u64, freqs: &Freqs, pins: u32) -> u32 {
        self.pins = pins;
        self.advance(now, freqs);
        match offset {
            0x08 => {
                let value = self.rx.pop_front().map_or(0, u32::from);
                if self.rx.is_empty() {
                    self.ris &= !INT_RT;
                }
                value
            }
            _ => self.peek(offset),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64, freqs: &Freqs, pins: u32) {
        self.pins = pins;
        self.advance(now, freqs);
        match offset {
            0x00 => self.cr0 = value & 0xFFFF,
            0x04 => {
                let was = self.enabled();
                self.cr1 = value & 0xF;
                if !was && self.enabled() {
                    self.idle_since = now;
                }
            }
            0x08 => {
                if self.tx.len() < FIFO_DEPTH {
                    self.tx.push_back(value as u16);
                }
            }
            0x10 => self.cpsr = value & 0xFF,
            0x14 => self.imsc = value & 0xF,
            0x20 => self.ris &= !(value & (INT_ROR | INT_RT)),
            0x24 => self.dmacr = value & 3,
            _ => {}
        }
        self.advance(now, freqs);
    }

    /// Advances to `now` with the GPIO at `pins`; the time the frame on the
    /// bus ends.
    pub fn update(&mut self, now: u64, freqs: &Freqs, pins: u32) -> Option<u64> {
        self.pins = pins;
        self.advance(now, freqs);
        self.shifting.map(|(end, _)| end)
    }

    pub fn irq(&self) -> bool {
        self.raw() & self.imsc != 0
    }

    pub fn tx_dreq(&self) -> bool {
        self.dmacr & DMA_TX != 0 && self.tx.len() < FIFO_DEPTH
    }

    pub fn rx_dreq(&self) -> bool {
        self.dmacr & DMA_RX != 0 && !self.rx.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Mutex};

    /// Keeps what it got and answers its complement.
    struct Probe(Arc<Mutex<Vec<(u64, u16, u32)>>>);

    impl SpiDevice for Probe {
        fn transfer(&mut self, at: u64, word: u16, _bits: u32, pins: u32) -> u16 {
            self.0.lock().unwrap().push((at, word, pins));
            !word
        }
    }

    fn freqs() -> Freqs {
        Freqs {
            peri: 125_000_000,
            ..Freqs::default()
        }
    }

    /// 8-bit frames at 62.5 MHz: 128 ns each.
    fn spi(seen: &Arc<Mutex<Vec<(u64, u16, u32)>>>) -> Spi {
        let mut spi = Spi::default();
        spi.device = Some(Box::new(Probe(seen.clone())));
        let f = freqs();
        spi.write(0x00, 7, 0, &f, 0);
        spi.write(0x10, 2, 0, &f, 0);
        spi.write(0x04, CR1_SSE, 0, &f, 0);
        spi
    }

    #[test]
    fn frames_go_one_after_the_other_at_the_bit_rate() {
        let seen = Arc::new(Mutex::new(Vec::new()));
        let mut spi = spi(&seen);
        let f = freqs();
        for b in [0x11, 0x22, 0x33] {
            spi.write(0x08, b, 1_000, &f, 0b100);
        }
        assert_ne!(spi.peek(0x0C) & SR_BSY, 0);
        assert_eq!(spi.update(1_000, &f, 0b100), Some(1_000 + 128_000));
        spi.update(1_000_000, &f, 0b100);
        let got = seen.lock().unwrap().clone();
        assert_eq!(
            got,
            vec![
                (129_000, 0x11, 0b100),
                (257_000, 0x22, 0b100),
                (385_000, 0x33, 0b100)
            ]
        );
        assert_eq!(spi.peek(0x0C) & SR_BSY, 0);
        assert_eq!(spi.read(0x08, 1_000_000, &f, 0), 0xEE);
        assert_eq!(spi.read(0x08, 1_000_000, &f, 0), 0xDD);
    }

    #[test]
    fn a_full_receive_fifo_overruns() {
        let seen = Arc::new(Mutex::new(Vec::new()));
        let mut spi = spi(&seen);
        let f = freqs();
        for i in 0..8 {
            spi.write(0x08, i, 0, &f, 0);
        }
        spi.update(10_000_000, &f, 0);
        spi.write(0x08, 8, 10_000_000, &f, 0);
        spi.update(20_000_000, &f, 0);
        assert_eq!(seen.lock().unwrap().len(), 9);
        assert_ne!(spi.peek(0x18) & INT_ROR, 0);
        assert_ne!(spi.peek(0x0C) & SR_RFF, 0);
        spi.write(0x20, INT_ROR, 20_000_000, &f, 0);
        assert_eq!(spi.peek(0x18) & INT_ROR, 0);
    }

    #[test]
    fn the_transmit_request_follows_the_fifo() {
        let seen = Arc::new(Mutex::new(Vec::new()));
        let mut spi = spi(&seen);
        let f = freqs();
        assert!(!spi.tx_dreq());
        spi.write(0x24, DMA_TX, 0, &f, 0);
        assert!(spi.tx_dreq());
        for i in 0..9 {
            spi.write(0x08, i, 0, &f, 0);
        }
        // one on the bus, eight waiting
        assert!(!spi.tx_dreq());
        spi.update(128_000, &f, 0);
        assert!(spi.tx_dreq());
    }
}
