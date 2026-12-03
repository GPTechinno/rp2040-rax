//! UART0 and UART1, ARM PL011s (datasheet 4.2).
//!
//! The line is modelled a character at a time: what the UART sends comes
//! out on [`Uart::take_sent`] when its last stop bit has gone, with the baud
//! rate it was sent at; what the board sends ([`Uart::receive`]) arrives
//! when its own last bit has, and reads with a framing error if the two baud
//! rates differ by more than 3 %. A character takes its start bit, data
//! bits, parity and stop bits at the rate of clk_peri / (16 × (IBRD + FBRD /
//! 64)).
//!
//! FIFOs of 32 when LCR_H.FEN, one place otherwise. The interrupts: RX at
//! or above IFLS's level, receive timeout 32 bit periods after the last
//! character with characters left, TX when the FIFO falls to IFLS's level
//! (a transition), the overrun of the receive FIFO.

use std::collections::VecDeque;

use super::clocks::{Freqs, PS_PER_S};

const FIFO_DEPTH: usize = 32;
/// FR bits.
const FR_BUSY: u32 = 1 << 3;
const FR_RXFE: u32 = 1 << 4;
const FR_TXFF: u32 = 1 << 5;
const FR_RXFF: u32 = 1 << 6;
const FR_TXFE: u32 = 1 << 7;
/// Interrupt bits.
const INT_RX: u32 = 1 << 4;
const INT_TX: u32 = 1 << 5;
const INT_RT: u32 = 1 << 6;
const INT_OE: u32 = 1 << 10;
/// DR error bits.
const DR_FE: u32 = 1 << 8;
const DR_OE: u32 = 1 << 11;
/// CR bits.
const CR_UARTEN: u32 = 1 << 0;
const CR_TXE: u32 = 1 << 8;
const CR_RXE: u32 = 1 << 9;
/// LCR_H.FEN.
const LCR_FEN: u32 = 1 << 4;
const PERIPH_ID: [u32; 8] = [0x11, 0x10, 0x34, 0x00, 0x0D, 0xF0, 0x05, 0xB1];

#[derive(Debug, Clone)]
pub struct Uart {
    ibrd: u32,
    fbrd: u32,
    lcr_h: u32,
    cr: u32,
    ifls: u32,
    imsc: u32,
    ris: u32,
    dmacr: u32,
    ilpr: u32,
    rsr: u32,
    tx: VecDeque<u8>,
    /// The character on the line, and when its last bit goes.
    shifting: Option<(u64, u8)>,
    rx: VecDeque<u32>,
    /// Characters from the board: when their last bit arrives, the byte, the
    /// baud rate it was sent at.
    incoming: VecDeque<(u64, u8, u32)>,
    /// When the last character arrived.
    last_rx: u64,
    /// What went out: when, the byte, the baud rate.
    sent: Vec<(u64, u8, u32)>,
}

impl Default for Uart {
    fn default() -> Self {
        Self {
            ibrd: 0,
            fbrd: 0,
            lcr_h: 0,
            cr: CR_TXE | CR_RXE,
            ifls: 0x12,
            imsc: 0,
            ris: 0,
            dmacr: 0,
            ilpr: 0,
            rsr: 0,
            tx: VecDeque::new(),
            shifting: None,
            rx: VecDeque::new(),
            incoming: VecDeque::new(),
            last_rx: 0,
            sent: Vec::new(),
        }
    }
}

/// A FIFO level of IFLS's 3-bit field: 1/8 to 7/8 of 32.
fn level(sel: u32) -> usize {
    match sel & 7 {
        0 => 4,
        1 => 8,
        2 => 16,
        3 => 24,
        _ => 28,
    }
}

impl Uart {
    /// The registers back to their reset values; what the board sent and
    /// what went out are dropped.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// The baud rate set, from clk_peri.
    pub fn baud(&self, freqs: &Freqs) -> u32 {
        let divisor = u64::from(self.ibrd) * 64 + u64::from(self.fbrd);
        if divisor == 0 {
            return 0;
        }
        (freqs.peri * 4 / divisor) as u32
    }

    /// Bits per character: start, data, parity, stop.
    fn frame_bits(&self) -> u64 {
        let data = 5 + u64::from((self.lcr_h >> 5) & 3);
        let parity = u64::from((self.lcr_h >> 1) & 1);
        let stop = 1 + u64::from((self.lcr_h >> 3) & 1);
        1 + data + parity + stop
    }

    fn bit_time(&self, freqs: &Freqs) -> Option<u64> {
        let baud = u64::from(self.baud(freqs));
        (baud > 0).then(|| PS_PER_S / baud)
    }

    fn depth(&self) -> usize {
        if self.lcr_h & LCR_FEN != 0 {
            FIFO_DEPTH
        } else {
            1
        }
    }

    /// The board sends `byte` at `baud`, its last bit arriving at `at`.
    pub fn receive(&mut self, at: u64, byte: u8, baud: u32) {
        self.incoming.push_back((at, byte, baud));
    }

    /// What the UART sent since the last call: when the last bit of each
    /// character went, the byte, the baud rate.
    pub fn take_sent(&mut self) -> Vec<(u64, u8, u32)> {
        std::mem::take(&mut self.sent)
    }

    fn tx_level_ris(&mut self, before: usize) {
        let trigger = level(self.ifls);
        if self.lcr_h & LCR_FEN == 0 {
            if self.tx.is_empty() && before > 0 {
                self.ris |= INT_TX;
            }
        } else if before > trigger && self.tx.len() <= trigger {
            self.ris |= INT_TX;
        }
    }

    fn rx_level_ris(&mut self) {
        let trigger = if self.lcr_h & LCR_FEN != 0 {
            level(self.ifls >> 3)
        } else {
            1
        };
        if self.rx.len() >= trigger {
            self.ris |= INT_RX;
        } else {
            self.ris &= !INT_RX;
        }
    }

    /// Moves the line on to `now`: characters sent, characters arrived.
    fn advance(&mut self, now: u64, freqs: &Freqs) {
        let enabled = self.cr & CR_UARTEN != 0;
        // transmit
        if let Some(bit) = self
            .bit_time(freqs)
            .filter(|_| enabled && self.cr & CR_TXE != 0)
        {
            let char_time = bit * self.frame_bits();
            let baud = self.baud(freqs);
            loop {
                match self.shifting {
                    Some((end, byte)) if end <= now => {
                        self.sent.push((end, byte, baud));
                        self.shifting = None;
                        let before = self.tx.len();
                        if let Some(next) = self.tx.pop_front() {
                            self.shifting = Some((end + char_time, next));
                            self.tx_level_ris(before);
                        }
                    }
                    Some(_) => break,
                    None => {
                        let before = self.tx.len();
                        match self.tx.pop_front() {
                            Some(next) => {
                                self.shifting = Some((now + char_time, next));
                                self.tx_level_ris(before);
                            }
                            None => break,
                        }
                    }
                }
            }
        }
        // receive
        while let Some(&(at, byte, baud)) = self.incoming.front() {
            if at > now {
                break;
            }
            self.incoming.pop_front();
            if !(enabled && self.cr & CR_RXE != 0) {
                continue;
            }
            let ours = self.baud(freqs);
            let framing = ours == 0
                || (i64::from(ours) - i64::from(baud)).unsigned_abs() * 100 > u64::from(baud) * 3;
            let value = u32::from(byte) | if framing { DR_FE } else { 0 };
            if self.rx.len() >= self.depth() {
                // the FIFO is full: the character is lost, the last one marked
                if let Some(last) = self.rx.back_mut() {
                    *last |= DR_OE;
                }
                self.ris |= INT_OE;
            } else {
                self.rx.push_back(value);
            }
            self.last_rx = at;
        }
        self.rx_level_ris();
        if let Some(bit) = self.bit_time(freqs)
            && !self.rx.is_empty()
            && now >= self.last_rx + 32 * bit
        {
            self.ris |= INT_RT;
        }
    }

    pub fn peek(&self, offset: u32) -> u32 {
        match offset {
            0x00 => self.rx.front().copied().unwrap_or(0),
            0x04 => self.rsr,
            0x18 => {
                let mut fr = 0;
                if self.shifting.is_some() || !self.tx.is_empty() {
                    fr |= FR_BUSY;
                }
                if self.rx.is_empty() {
                    fr |= FR_RXFE;
                }
                if self.tx.len() >= self.depth() {
                    fr |= FR_TXFF;
                }
                if self.rx.len() >= self.depth() {
                    fr |= FR_RXFF;
                }
                if self.tx.is_empty() {
                    fr |= FR_TXFE;
                }
                fr
            }
            0x20 => self.ilpr,
            0x24 => self.ibrd,
            0x28 => self.fbrd,
            0x2C => self.lcr_h,
            0x30 => self.cr,
            0x34 => self.ifls,
            0x38 => self.imsc,
            0x3C => self.ris,
            0x40 => self.ris & self.imsc,
            0x48 => self.dmacr,
            0xFE0..=0xFFC => PERIPH_ID[(offset - 0xFE0) as usize / 4],
            _ => 0,
        }
    }

    pub fn read(&mut self, offset: u32, now: u64, freqs: &Freqs) -> u32 {
        self.advance(now, freqs);
        if offset == 0x00 {
            let Some(value) = self.rx.pop_front() else {
                return 0;
            };
            self.rsr = (value >> 8) & 0xF;
            self.rx_level_ris();
            if self.rx.is_empty() {
                self.ris &= !INT_RT;
            }
            return value;
        }
        self.peek(offset)
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64, freqs: &Freqs) {
        self.advance(now, freqs);
        match offset {
            0x00 => {
                if self.tx.len() < self.depth() {
                    self.tx.push_back(value as u8);
                    let trigger = level(self.ifls);
                    if self.lcr_h & LCR_FEN == 0 || self.tx.len() > trigger {
                        self.ris &= !INT_TX;
                    }
                }
            }
            0x04 => self.rsr = 0,
            0x20 => self.ilpr = value & 0xFF,
            0x24 => self.ibrd = value & 0xFFFF,
            0x28 => self.fbrd = value & 0x3F,
            0x2C => {
                if (self.lcr_h ^ value) & LCR_FEN != 0 {
                    self.tx.clear();
                    self.rx.clear();
                }
                self.lcr_h = value & 0xFF;
            }
            0x30 => self.cr = value & 0xFF87,
            0x34 => self.ifls = value & 0x3F,
            0x38 => self.imsc = value & 0x7FF,
            0x44 => self.ris &= !(value & 0x7FF),
            0x48 => self.dmacr = value & 7,
            _ => {}
        }
        self.advance(now, freqs);
    }

    /// Advances to `now`; the time of the next character to go or arrive.
    pub fn update(&mut self, now: u64, freqs: &Freqs) -> Option<u64> {
        self.advance(now, freqs);
        let mut next = self.shifting.map(|(end, _)| end);
        if let Some(&(at, _, _)) = self.incoming.front() {
            next = Some(next.map_or(at, |n| n.min(at)));
        }
        if let Some(bit) = self.bit_time(freqs)
            && !self.rx.is_empty()
            && self.ris & INT_RT == 0
        {
            let timeout = self.last_rx + 32 * bit;
            next = Some(next.map_or(timeout, |n| n.min(timeout)));
        }
        next
    }

    pub fn irq(&self) -> bool {
        self.ris & self.imsc != 0
    }

    pub fn tx_dreq(&self) -> bool {
        self.dmacr & 2 != 0 && self.tx.len() < self.depth()
    }

    pub fn rx_dreq(&self) -> bool {
        self.dmacr & 1 != 0 && !self.rx.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn freqs() -> Freqs {
        Freqs {
            peri: 125_000_000,
            ..Freqs::default()
        }
    }

    /// 115200 baud from 125 MHz, 8N1 with FIFOs.
    fn uart() -> Uart {
        let f = freqs();
        let mut u = Uart::default();
        u.write(0x24, 67, 0, &f);
        u.write(0x28, 52, 0, &f);
        u.write(0x2C, (3 << 5) | LCR_FEN, 0, &f);
        u.write(0x30, CR_UARTEN | CR_TXE | CR_RXE, 0, &f);
        u
    }

    #[test]
    fn characters_go_and_come_at_the_baud_rate() {
        let f = freqs();
        let mut u = uart();
        let baud = u.baud(&f);
        assert!((115_100..115_300).contains(&baud), "{baud}");
        u.write(0x00, 0x55, 0, &f);
        u.write(0x00, 0xAA, 0, &f);
        let char_time = 10 * (PS_PER_S / u64::from(baud));
        assert!(u.update(char_time - 1, &f).is_some());
        assert!(u.take_sent().is_empty());
        u.update(2 * char_time, &f);
        let sent: Vec<u8> = u.take_sent().iter().map(|s| s.1).collect();
        assert_eq!(sent, [0x55, 0xAA]);
        u.receive(3 * char_time, 0x42, 115_200);
        u.receive(4 * char_time, 0x43, 9600);
        u.update(5 * char_time, &f);
        assert_eq!(u.read(0x00, 5 * char_time, &f), 0x42);
        assert_eq!(
            u.read(0x00, 5 * char_time, &f),
            0x43 | DR_FE,
            "another baud rate"
        );
    }
}
