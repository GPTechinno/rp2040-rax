//! The DMA (datasheet 2.5): twelve channels, each moving TRANS_COUNT words
//! of DATA_SIZE from READ_ADDR to WRITE_ADDR, paced by its data request
//! (TREQ_SEL: a peripheral's DREQ, or none, 0x3F).
//!
//! A write to a channel's trigger register (CTRL_TRIG and the last register
//! of each alias group; a write of zero is a null trigger) starts it with
//! the count written to TRANS_COUNT, if CTRL.EN; so does MULTI_CHAN_TRIGGER
//! and the end of the channel that chains to it. At its end a channel raises
//! its interrupt (unless IRQ_QUIET) on DMA_IRQ_0 or 1, as INTE0 or INTE1
//! ask. The sniffer computes the CRC-32 or the sum of what a channel reads.
//! Unpaced channels move a word each time the machine looks (instantly, as
//! seen from the core); the pacing timers are not modelled (always ready).

const CHANNELS: usize = 12;
const CTRL_EN: u32 = 1 << 0;
const CTRL_HIGH_PRIORITY: u32 = 1 << 1;
const CTRL_INCR_READ: u32 = 1 << 4;
const CTRL_INCR_WRITE: u32 = 1 << 5;
const CTRL_RING_SEL: u32 = 1 << 10;
const CTRL_IRQ_QUIET: u32 = 1 << 21;
const CTRL_BSWAP: u32 = 1 << 22;
const CTRL_SNIFF_EN: u32 = 1 << 23;
const CTRL_BUSY: u32 = 1 << 24;
const CTRL_READ_ERROR: u32 = 1 << 30;

#[derive(Debug, Clone, Copy, Default)]
struct Channel {
    read: u32,
    write: u32,
    /// Transfers left.
    count: u32,
    /// TRANS_COUNT as written: loaded at the next trigger.
    reload: u32,
    ctrl: u32,
    busy: bool,
}

#[derive(Debug, Clone, Default)]
pub struct Dma {
    ch: [Channel; CHANNELS],
    intr: u32,
    inte: [u32; 2],
    intf: [u32; 2],
    timers: [u32; 4],
    sniff_ctrl: u32,
    sniff_data: u32,
    /// The channel served last, for the round robin.
    last: usize,
}

impl Dma {
    pub fn busy(&self) -> bool {
        self.ch.iter().any(|c| c.busy)
    }

    pub fn treq(&self, ch: usize) -> u32 {
        (self.ch[ch].ctrl >> 15) & 0x3F
    }

    fn size(&self, ch: usize) -> u32 {
        1 << ((self.ch[ch].ctrl >> 2) & 3)
    }

    fn trigger(&mut self, n: usize) {
        let c = &mut self.ch[n];
        if c.ctrl & CTRL_EN == 0 {
            return;
        }
        c.count = c.reload;
        c.busy = true;
        if c.count == 0 {
            self.finish(n);
        }
    }

    fn finish(&mut self, n: usize) {
        let c = &mut self.ch[n];
        c.busy = false;
        let ctrl = c.ctrl;
        if ctrl & CTRL_IRQ_QUIET == 0 {
            self.intr |= 1 << n;
        }
        let chain = ((ctrl >> 11) & 0xF) as usize;
        if chain != n && chain < CHANNELS {
            self.trigger(chain);
        }
    }

    /// The next transfer to make, the requests asserted being `dreq(treq)`:
    /// the channel, the read and write addresses, the size in bytes. High
    /// priority channels first, then in turn.
    pub fn next_transfer(&mut self, dreq: impl Fn(u32) -> bool) -> Option<(usize, u32, u32, u32)> {
        let ready = |d: &Self, n: usize| d.ch[n].busy && dreq(d.treq(n));
        let order: Vec<usize> = (1..=CHANNELS).map(|k| (self.last + k) % CHANNELS).collect();
        let pick = order
            .iter()
            .copied()
            .find(|&n| ready(self, n) && self.ch[n].ctrl & CTRL_HIGH_PRIORITY != 0)
            .or_else(|| order.iter().copied().find(|&n| ready(self, n)))?;
        self.last = pick;
        let c = self.ch[pick];
        Some((pick, c.read, c.write, self.size(pick)))
    }

    /// Passes the value read through the sniffer and the byte swap.
    pub fn through(&mut self, n: usize, value: u32) -> u32 {
        let ctrl = self.ch[n].ctrl;
        let size = self.size(n);
        if ctrl & CTRL_SNIFF_EN != 0
            && self.sniff_ctrl & 1 != 0
            && ((self.sniff_ctrl >> 1) & 0xF) as usize == n
        {
            self.sniff(value, size);
        }
        if ctrl & CTRL_BSWAP != 0 {
            match size {
                4 => value.swap_bytes(),
                2 => (value as u16).swap_bytes() as u32,
                _ => value,
            }
        } else {
            value
        }
    }

    fn sniff(&mut self, value: u32, size: u32) {
        match (self.sniff_ctrl >> 5) & 0xF {
            // CRC-32 (IEEE 802.3), most significant bit first, byte by byte
            0x0 => {
                for i in 0..size {
                    let byte = (value >> (8 * i)) as u8;
                    self.sniff_data ^= u32::from(byte) << 24;
                    for _ in 0..8 {
                        self.sniff_data = if self.sniff_data & 0x8000_0000 != 0 {
                            (self.sniff_data << 1) ^ 0x04C1_1DB7
                        } else {
                            self.sniff_data << 1
                        };
                    }
                }
            }
            0xF => self.sniff_data = self.sniff_data.wrapping_add(value),
            0xE => self.sniff_data ^= u32::from(value.count_ones() & 1 == 1),
            _ => {}
        }
    }

    /// A transfer of channel `n` was made (`ok`: no bus error): its
    /// addresses and count move on.
    pub fn transferred(&mut self, n: usize, ok: bool) {
        let size = self.size(n);
        let c = &mut self.ch[n];
        let ring = (c.ctrl >> 6) & 0xF;
        let step = |addr: u32, ring_here: bool| -> u32 {
            let next = addr.wrapping_add(size);
            if ring != 0 && ring_here {
                let mask = (1u32 << ring) - 1;
                (addr & !mask) | (next & mask)
            } else {
                next
            }
        };
        if c.ctrl & CTRL_INCR_READ != 0 {
            c.read = step(c.read, c.ctrl & CTRL_RING_SEL == 0);
        }
        if c.ctrl & CTRL_INCR_WRITE != 0 {
            c.write = step(c.write, c.ctrl & CTRL_RING_SEL != 0);
        }
        if !ok {
            c.ctrl |= CTRL_READ_ERROR;
        }
        c.count = c.count.saturating_sub(1);
        if c.count == 0 {
            self.finish(n);
        }
    }

    pub fn peek(&self, offset: u32) -> u32 {
        if offset < 0x40 * CHANNELS as u32 {
            let c = &self.ch[offset as usize / 0x40];
            let ctrl = (c.ctrl & !CTRL_BUSY) | if c.busy { CTRL_BUSY } else { 0 };
            return match offset % 0x40 {
                0x00 | 0x14 | 0x28 | 0x3C => c.read,
                0x04 | 0x18 | 0x2C | 0x34 => c.write,
                0x08 | 0x1C | 0x24 | 0x38 => c.count,
                _ => ctrl,
            };
        }
        match offset {
            0x400 => self.intr,
            0x404 => self.inte[0],
            0x408 => self.intf[0],
            0x40C => (self.intr & self.inte[0]) | self.intf[0],
            0x414 => self.inte[1],
            0x418 => self.intf[1],
            0x41C => (self.intr & self.inte[1]) | self.intf[1],
            0x420..=0x42C => self.timers[(offset - 0x420) as usize / 4],
            0x434 => self.sniff_ctrl,
            0x438 => self.sniff_data,
            0x448 => CHANNELS as u32,
            0x800..=0xAFC => {
                let n = (offset - 0x800) as usize / 0x40;
                match (offset % 0x40, self.ch.get(n)) {
                    (0x04, Some(c)) => c.reload,
                    _ => 0,
                }
            }
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        if offset < 0x40 * CHANNELS as u32 {
            let n = offset as usize / 0x40;
            let c = &mut self.ch[n];
            let reg = offset % 0x40;
            match reg {
                0x00 | 0x14 | 0x28 | 0x3C => c.read = value,
                0x04 | 0x18 | 0x2C | 0x34 => c.write = value,
                0x08 | 0x1C | 0x24 | 0x38 => c.reload = value,
                _ => {
                    // WRITE_ERROR and READ_ERROR: write 1 to clear
                    let errors = c.ctrl & (3 << 29) & !(value & (3 << 29));
                    c.ctrl = (value & 0x00FF_FFFF) | errors;
                }
            }
            // the trigger registers; a write of zero to one is a null trigger
            if matches!(reg, 0x0C | 0x1C | 0x2C | 0x3C) && value != 0 {
                self.trigger(n);
            }
            return;
        }
        match offset {
            0x400 | 0x40C | 0x41C => self.intr &= !value,
            0x404 => self.inte[0] = value & 0xFFF,
            0x408 => self.intf[0] = value & 0xFFF,
            0x414 => self.inte[1] = value & 0xFFF,
            0x418 => self.intf[1] = value & 0xFFF,
            0x420..=0x42C => self.timers[(offset - 0x420) as usize / 4] = value,
            0x430 => {
                for n in 0..CHANNELS {
                    if value & (1 << n) != 0 {
                        self.trigger(n);
                    }
                }
            }
            0x434 => self.sniff_ctrl = value,
            0x438 => self.sniff_data = value,
            0x444 => {
                for (n, c) in self.ch.iter_mut().enumerate() {
                    if value & (1 << n) != 0 {
                        c.busy = false;
                    }
                }
            }
            _ => {}
        }
    }

    /// DMA_IRQ_0 and DMA_IRQ_1.
    pub fn irq(&self) -> [bool; 2] {
        [0, 1].map(|i| (self.intr & self.inte[i]) | self.intf[i] != 0)
    }
}
