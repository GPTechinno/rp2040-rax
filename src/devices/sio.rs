//! The SIO of core 0 (datasheet 2.3.1): CPUID, the GPIO's outputs and
//! output enables and their inputs, the FIFOs between the cores, the
//! hardware divider and the spinlocks. Not the interpolators (registers that
//! keep what is written).
//!
//! Core 1 is not run: it stays in the boot ROM, waiting on its FIFO, where
//! it echoes what core 0 sends, as the ROM does while core 0 goes through
//! the launch sequence (0, 0, 1, vector table, stack pointer, entry). A
//! complete sequence is noted in [`Sio::core1_launch`].

use std::collections::VecDeque;

const FIFO_DEPTH: usize = 8;
const ST_VLD: u32 = 1 << 0;
const ST_RDY: u32 = 1 << 1;
const ST_WOF: u32 = 1 << 2;
const ST_ROE: u32 = 1 << 3;

#[derive(Debug, Clone, Default)]
pub struct Sio {
    pub gpio_out: u32,
    pub gpio_oe: u32,
    pub gpio_hi_out: u32,
    pub gpio_hi_oe: u32,
    /// From core 1 to core 0.
    rx: VecDeque<u32>,
    wof: bool,
    roe: bool,
    /// What core 1's ROM has received of the launch sequence.
    launch: Vec<u32>,
    /// The vector table, stack pointer and entry core 1 was launched with.
    pub core1_launch: Option<(u32, u32, u32)>,
    dividend: u32,
    divisor: u32,
    quotient: u32,
    remainder: u32,
    dirty: bool,
    spinlocks: u32,
    interp: [u32; 32],
}

impl Sio {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// SIO_IRQ_PROC0: data in the FIFO, or an error flag.
    pub fn irq(&self) -> bool {
        !self.rx.is_empty() || self.wof || self.roe
    }

    fn fifo_st(&self) -> u32 {
        let mut st = ST_RDY;
        if !self.rx.is_empty() {
            st |= ST_VLD;
        }
        if self.wof {
            st |= ST_WOF;
        }
        if self.roe {
            st |= ST_ROE;
        }
        st
    }

    /// Core 1, in the ROM, gets `value`.
    fn send_to_core1(&mut self, value: u32) {
        const SEQUENCE: [Option<u32>; 3] = [Some(0), Some(0), Some(1)];
        let step = self.launch.len();
        let expected = SEQUENCE.get(step).copied().flatten();
        if step < 3 && expected != Some(value) {
            self.launch.clear();
            if value == 0 {
                self.launch.push(0);
            }
        } else {
            self.launch.push(value);
        }
        if self.launch.len() == 6 {
            self.core1_launch = Some((self.launch[3], self.launch[4], self.launch[5]));
            self.launch.clear();
        }
        // the ROM echoes each word
        if self.rx.len() < FIFO_DEPTH {
            self.rx.push_back(value);
        }
    }

    fn divide(&mut self, signed: bool) {
        let (q, r) = if signed {
            let (n, d) = (self.dividend as i32, self.divisor as i32);
            if d == 0 {
                (if n < 0 { 1 } else { -1i32 } as u32, n as u32)
            } else {
                (n.wrapping_div(d) as u32, n.wrapping_rem(d) as u32)
            }
        } else {
            match self.dividend.checked_div(self.divisor) {
                Some(q) => (q, self.dividend % self.divisor),
                None => (u32::MAX, self.dividend),
            }
        };
        self.quotient = q;
        self.remainder = r;
        self.dirty = true;
    }

    /// A read; `pins` are the levels of GPIO0-29, `hi` those of the QSPI
    /// pins (SCLK, SS, SD0-3).
    pub fn read(&mut self, offset: u32, pins: u32, hi: u32) -> u32 {
        match offset {
            0x000 => 0,
            0x004 => pins,
            0x008 => hi,
            0x010..=0x01C => self.gpio_out,
            0x020..=0x02C => self.gpio_oe,
            0x030..=0x03C => self.gpio_hi_out,
            0x040..=0x04C => self.gpio_hi_oe,
            0x050 => self.fifo_st(),
            0x054 => 0,
            0x058 => match self.rx.pop_front() {
                Some(v) => v,
                None => {
                    self.roe = true;
                    0
                }
            },
            0x05C => self.spinlocks,
            0x060 | 0x068 => self.dividend,
            0x064 | 0x06C => self.divisor,
            0x070 => {
                self.dirty = false;
                self.quotient
            }
            0x074 => self.remainder,
            // DIV_CSR: READY, DIRTY
            0x078 => 1 | if self.dirty { 2 } else { 0 },
            0x080..=0x0FC => self.interp[(offset - 0x080) as usize / 4],
            0x100..=0x17C => {
                let bit = 1 << ((offset - 0x100) / 4);
                if self.spinlocks & bit != 0 {
                    0
                } else {
                    self.spinlocks |= bit;
                    bit
                }
            }
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        const LOW: u32 = 0x3FFF_FFFF;
        const HI: u32 = 0x3F;
        let set = |reg: &mut u32, op: u32, mask: u32| {
            *reg = match op {
                0 => value,
                1 => *reg | value,
                2 => *reg & !value,
                _ => *reg ^ value,
            } & mask;
        };
        match offset {
            0x010..=0x01C => set(&mut self.gpio_out, (offset - 0x010) / 4, LOW),
            0x020..=0x02C => set(&mut self.gpio_oe, (offset - 0x020) / 4, LOW),
            0x030..=0x03C => set(&mut self.gpio_hi_out, (offset - 0x030) / 4, HI),
            0x040..=0x04C => set(&mut self.gpio_hi_oe, (offset - 0x040) / 4, HI),
            // FIFO_ST: write to clear WOF and ROE
            0x050 => {
                if value & ST_WOF != 0 {
                    self.wof = false;
                }
                if value & ST_ROE != 0 {
                    self.roe = false;
                }
            }
            0x054 => self.send_to_core1(value),
            0x060 | 0x064 => {
                if offset == 0x060 {
                    self.dividend = value;
                } else {
                    self.divisor = value;
                }
                self.divide(false);
            }
            0x068 | 0x06C => {
                if offset == 0x068 {
                    self.dividend = value;
                } else {
                    self.divisor = value;
                }
                self.divide(true);
            }
            0x070 => {
                self.quotient = value;
                self.dirty = true;
            }
            0x074 => {
                self.remainder = value;
                self.dirty = true;
            }
            0x080..=0x0FC => self.interp[(offset - 0x080) as usize / 4] = value,
            0x100..=0x17C => self.spinlocks &= !(1 << ((offset - 0x100) / 4)),
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_divider_divides_signed_and_unsigned_and_by_zero() {
        let mut sio = Sio::default();
        sio.write(0x060, 100);
        sio.write(0x064, 7);
        assert_eq!((sio.read(0x070, 0, 0), sio.read(0x074, 0, 0)), (14, 2));
        sio.write(0x068, (-100i32) as u32);
        sio.write(0x06C, 7);
        assert_eq!(sio.read(0x070, 0, 0) as i32, -14);
        assert_eq!(sio.read(0x074, 0, 0) as i32, -2);
        sio.write(0x064, 0);
        assert_eq!(sio.read(0x070, 0, 0), u32::MAX);
    }

    #[test]
    fn a_spinlock_is_taken_once_and_core1_echoes_the_launch_sequence() {
        let mut sio = Sio::default();
        assert_eq!(sio.read(0x17C, 0, 0), 1 << 31);
        assert_eq!(sio.read(0x17C, 0, 0), 0);
        sio.write(0x17C, 1);
        assert_eq!(sio.read(0x05C, 0, 0), 0);
        for v in [0, 0, 1, 0x1000_0100, 0x2004_0000, 0x1000_0201] {
            sio.write(0x054, v);
            assert_eq!(sio.read(0x058, 0, 0), v);
        }
        assert_eq!(
            sio.core1_launch,
            Some((0x1000_0100, 0x2004_0000, 0x1000_0201))
        );
    }
}
