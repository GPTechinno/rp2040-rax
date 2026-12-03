//! RESETS, the clock generators and the clock tree, and the watchdog with
//! its tick (datasheet 2.14 to 2.18).
//!
//! The ring oscillator runs at its nominal 6.5 MHz, the crystal oscillator
//! at 12 MHz once enabled (stable at once), a PLL at `xosc / REFDIV × FBDIV
//! / (POSTDIV1 × POSTDIV2)` once powered (locked at once). The clocks follow
//! their source and divider; a glitchless mux (clk_ref, clk_sys) switches
//! at once, and its SELECTED shows the source.
//!
//! The watchdog's tick, `TICK.CYCLES` cycles of clk_ref, drives the timer;
//! its counter goes down by two each tick, as on the chip (erratum
//! RP2040-E1), and resets the chip when it reaches zero.

use super::{PLL_SYS, PLL_USB, ROSC, ResetCause, XOSC, reset_bit};

pub const PS_PER_S: u64 = 1_000_000_000_000;

/// The frequencies of the clocks, Hz (0 for a clock stopped).
#[derive(Debug, Clone, Copy, Default)]
pub struct Freqs {
    pub rosc: u64,
    pub xosc: u64,
    pub pll_sys: u64,
    pub pll_usb: u64,
    pub reference: u64,
    pub sys: u64,
    pub peri: u64,
    pub usb: u64,
    pub adc: u64,
    pub rtc: u64,
}

impl Freqs {
    /// Picoseconds per cycle of `hz` (0 for a clock stopped).
    pub fn period(hz: u64) -> u64 {
        PS_PER_S.checked_div(hz).unwrap_or(0)
    }
}

#[derive(Debug, Clone)]
pub struct Resets {
    reset: u32,
    wdsel: u32,
}

impl Default for Resets {
    fn default() -> Self {
        Self {
            reset: reset_bit::ALL,
            wdsel: 0,
        }
    }
}

impl Resets {
    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            0x00 => self.reset,
            0x04 => self.wdsel,
            0x08 => !self.reset & reset_bit::ALL,
            _ => 0,
        }
    }

    /// A write; returns the blocks newly put into reset.
    pub fn write(&mut self, offset: u32, value: u32) -> u32 {
        match offset {
            0x00 => {
                let value = value & reset_bit::ALL;
                let asserted = value & !self.reset;
                self.reset = value;
                asserted
            }
            0x04 => {
                self.wdsel = value & reset_bit::ALL;
                0
            }
            _ => 0,
        }
    }

    /// Whether the blocks of `bits` are out of reset.
    pub fn running(&self, bits: u32) -> bool {
        self.reset & bits == 0
    }
}

const ROSC_HZ: u64 = 6_500_000;
pub const XOSC_HZ: u64 = 12_000_000;
const ENABLE_MAGIC: u32 = 0xFAB;
const DISABLE_MAGIC: u32 = 0xD1E;

#[derive(Debug, Clone)]
pub struct Pll {
    cs: u32,
    pwr: u32,
    fbdiv: u32,
    prim: u32,
}

impl Default for Pll {
    fn default() -> Self {
        Self {
            cs: 1,
            pwr: 0x2D,
            fbdiv: 0,
            prim: 0x0007_7000,
        }
    }
}

const PLL_LOCK: u32 = 1 << 31;
const PLL_BYPASS: u32 = 1 << 8;
const PWR_PD: u32 = 1 << 0;
const PWR_POSTDIVPD: u32 = 1 << 3;
const PWR_VCOPD: u32 = 1 << 5;

impl Pll {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    fn refdiv(&self) -> u64 {
        u64::from(self.cs & 0x3F)
    }

    fn locked(&self) -> bool {
        self.pwr & (PWR_PD | PWR_VCOPD) == 0
            && self.refdiv() > 0
            && (16..=320).contains(&self.fbdiv)
    }

    /// The output, from the crystal's `xosc`.
    fn freq(&self, xosc: u64) -> u64 {
        if self.cs & PLL_BYPASS != 0 {
            return xosc;
        }
        if !self.locked() || self.pwr & PWR_POSTDIVPD != 0 {
            return 0;
        }
        let pd1 = u64::from((self.prim >> 16) & 7);
        let pd2 = u64::from((self.prim >> 12) & 7);
        if pd1 == 0 || pd2 == 0 {
            return 0;
        }
        xosc / self.refdiv() * u64::from(self.fbdiv) / (pd1 * pd2)
    }

    fn read(&self, offset: u32) -> u32 {
        match offset {
            0x00 => (self.cs & !PLL_LOCK) | if self.locked() { PLL_LOCK } else { 0 },
            0x04 => self.pwr,
            0x08 => self.fbdiv,
            0x0C => self.prim,
            _ => 0,
        }
    }

    fn write(&mut self, offset: u32, value: u32) {
        match offset {
            0x00 => self.cs = value & (PLL_BYPASS | 0x3F),
            0x04 => self.pwr = value & 0x2D,
            0x08 => self.fbdiv = value & 0xFFF,
            0x0C => self.prim = value & 0x0007_7000,
            _ => {}
        }
    }
}

/// The clock slices, by index: their CTRL, DIV at `0x0C × index`.
const CLK_REF: usize = 4;
const CLK_SYS: usize = 5;
const CLK_PERI: usize = 6;
const CLK_USB: usize = 7;
const CLK_ADC: usize = 8;
const CLK_RTC: usize = 9;
const SLICES: usize = 10;
const ENABLE: u32 = 1 << 11;

#[derive(Debug, Clone)]
pub struct Clocks {
    ctrl: [u32; SLICES],
    div: [u32; SLICES],
    resus_ctrl: u32,
    fc0: [u32; 6],
    fc0_result: u32,
    wake_sleep: [u32; 4],
    inte: u32,
    intf: u32,
    xosc_ctrl: u32,
    xosc_regs: [u32; 8],
    rosc_ctrl: u32,
    rosc_regs: [u32; 9],
    pub pll_sys: Pll,
    pub pll_usb: Pll,
    /// The ring oscillator's random bits.
    rng: u64,
}

impl Clocks {
    pub fn new(seed: u64) -> Self {
        let mut div = [0x100; SLICES];
        div[CLK_PERI] = 0;
        Self {
            ctrl: [0; SLICES],
            div,
            resus_ctrl: 0xFF,
            fc0: [0, 0, 0x01FF_FFFF, 1, 8, 0],
            fc0_result: 0,
            wake_sleep: [u32::MAX, 0xFFFF, u32::MAX, 0xFFFF],
            inte: 0,
            intf: 0,
            xosc_ctrl: 0,
            xosc_regs: [0, 0, 0, 0xC4, 0, 0, 0, 0],
            rosc_ctrl: 0x0000_0AA0,
            rosc_regs: [0, 0, 0, 0, 0, 0, 0, 0, 0],
            pll_sys: Pll::default(),
            pll_usb: Pll::default(),
            rng: seed | 1,
        }
    }

    /// The registers back to their reset values (a chip reset).
    pub fn reset(&mut self) {
        let rng = self.rng;
        *self = Self::new(rng);
    }

    fn xosc_on(&self) -> bool {
        (self.xosc_ctrl >> 12) & 0xFFF == ENABLE_MAGIC
    }

    fn rosc_on(&self) -> bool {
        (self.rosc_ctrl >> 12) & 0xFFF != DISABLE_MAGIC
    }

    pub fn freqs(&self) -> Freqs {
        let rosc = if self.rosc_on() { ROSC_HZ } else { 0 };
        let xosc = if self.xosc_on() { XOSC_HZ } else { 0 };
        let pll_sys = self.pll_sys.freq(xosc);
        let pll_usb = self.pll_usb.freq(xosc);
        let aux = |ctrl: u32, sources: &[u64]| -> u64 {
            sources
                .get(((ctrl >> 5) & 7) as usize)
                .copied()
                .unwrap_or(0)
        };
        // integer and fraction of a slice's divider; an integer of 0 means
        // 2^bits
        let divide = |freq: u64, div: u32, int_bits: u32, frac: bool| -> u64 {
            let int = if frac { div >> 8 } else { (div >> 8) & 3 };
            let int = if int == 0 {
                1u64 << int_bits
            } else {
                u64::from(int)
            };
            let fixed = int * 256 + if frac { u64::from(div & 0xFF) } else { 0 };
            freq * 256 / fixed
        };
        let ref_ctrl = self.ctrl[CLK_REF];
        let ref_src = match ref_ctrl & 3 {
            0 => rosc,
            1 => aux(ref_ctrl, &[pll_usb]),
            2 => xosc,
            _ => 0,
        };
        let reference = divide(ref_src, self.div[CLK_REF], 2, false);
        let sys_ctrl = self.ctrl[CLK_SYS];
        let sys_src = match sys_ctrl & 1 {
            0 => reference,
            _ => aux(sys_ctrl, &[pll_sys, pll_usb, rosc, xosc]),
        };
        let sys = divide(sys_src, self.div[CLK_SYS], 24, true);
        let enabled = |slice: usize, freq: u64| -> u64 {
            if self.ctrl[slice] & ENABLE != 0 {
                freq
            } else {
                0
            }
        };
        let peri = enabled(
            CLK_PERI,
            aux(self.ctrl[CLK_PERI], &[sys, pll_sys, pll_usb, rosc, xosc]),
        );
        let usb = enabled(
            CLK_USB,
            divide(
                aux(self.ctrl[CLK_USB], &[pll_usb, pll_sys, rosc, xosc]),
                self.div[CLK_USB],
                2,
                false,
            ),
        );
        let adc = enabled(
            CLK_ADC,
            divide(
                aux(self.ctrl[CLK_ADC], &[pll_usb, pll_sys, rosc, xosc]),
                self.div[CLK_ADC],
                2,
                false,
            ),
        );
        let rtc = enabled(
            CLK_RTC,
            divide(
                aux(self.ctrl[CLK_RTC], &[pll_usb, pll_sys, rosc, xosc]),
                self.div[CLK_RTC],
                24,
                true,
            ),
        );
        Freqs {
            rosc,
            xosc,
            pll_sys,
            pll_usb,
            reference,
            sys,
            peri,
            usb,
            adc,
            rtc,
        }
    }

    pub fn peek(&self, base: u32, offset: u32) -> u32 {
        match base {
            XOSC => match offset {
                0x00 => self.xosc_ctrl,
                // STATUS: FREQ_RANGE, ENABLED, STABLE
                0x04 => {
                    if self.xosc_on() {
                        (1 << 31) | (1 << 12)
                    } else {
                        0
                    }
                }
                o => self.xosc_regs.get(o as usize / 4).copied().unwrap_or(0),
            },
            ROSC => match offset {
                0x00 => self.rosc_ctrl,
                // STATUS: STABLE, ENABLED, DIV_RUNNING
                0x18 => {
                    if self.rosc_on() {
                        (1 << 31) | (1 << 16) | (1 << 12)
                    } else {
                        0
                    }
                }
                0x1C => (self.rng >> 63) as u32,
                o => self.rosc_regs.get(o as usize / 4).copied().unwrap_or(0),
            },
            PLL_SYS => self.pll_sys.read(offset),
            PLL_USB => self.pll_usb.read(offset),
            _ => self.clocks_read(offset),
        }
    }

    pub fn read(&mut self, base: u32, offset: u32) -> u32 {
        let value = self.peek(base, offset);
        if base == ROSC && offset == 0x1C {
            // xorshift
            self.rng ^= self.rng << 13;
            self.rng ^= self.rng >> 7;
            self.rng ^= self.rng << 17;
        }
        value
    }

    fn clocks_read(&self, offset: u32) -> u32 {
        let slice = (offset / 0x0C) as usize;
        if slice < SLICES {
            return match offset % 0x0C {
                0x00 => self.ctrl[slice],
                0x04 => self.div[slice],
                // SELECTED: one-hot source of a glitchless mux, 1 elsewhere
                _ => match slice {
                    CLK_REF => 1 << (self.ctrl[CLK_REF] & 3),
                    CLK_SYS => 1 << (self.ctrl[CLK_SYS] & 1),
                    _ => 1,
                },
            };
        }
        match offset {
            0x78 => self.resus_ctrl,
            0x7C => 0,
            0x80..=0x94 => self.fc0[(offset - 0x80) as usize / 4],
            // FC0_STATUS: PASS, DONE
            0x98 => 0x11,
            0x9C => self.fc0_result,
            0xA0..=0xAC => self.wake_sleep[(offset - 0xA0) as usize / 4],
            0xB0 => u32::MAX,
            0xB4 => 0xFFFF,
            0xB8 => 0,
            0xBC => self.inte,
            0xC0 => self.intf,
            0xC4 => self.intf & 1,
            _ => 0,
        }
    }

    pub fn write(&mut self, base: u32, offset: u32, value: u32) {
        match base {
            XOSC => match offset {
                0x00 => {
                    let enable = (value >> 12) & 0xFFF;
                    if enable == ENABLE_MAGIC || enable == DISABLE_MAGIC {
                        self.xosc_ctrl = value & 0x00FF_FFFF;
                    } else {
                        self.xosc_ctrl = (self.xosc_ctrl & 0x00FF_F000) | (value & 0xFFF);
                    }
                }
                0x04 => {}
                o => {
                    if let Some(r) = self.xosc_regs.get_mut(o as usize / 4) {
                        *r = value;
                    }
                }
            },
            ROSC => match offset {
                0x00 => self.rosc_ctrl = value & 0x00FF_FFFF,
                0x18 | 0x1C => {}
                o => {
                    if let Some(r) = self.rosc_regs.get_mut(o as usize / 4) {
                        *r = value;
                    }
                }
            },
            PLL_SYS => self.pll_sys.write(offset, value),
            PLL_USB => self.pll_usb.write(offset, value),
            _ => self.clocks_write(offset, value),
        }
    }

    fn clocks_write(&mut self, offset: u32, value: u32) {
        let slice = (offset / 0x0C) as usize;
        if slice < SLICES {
            match offset % 0x0C {
                0x00 => self.ctrl[slice] = value,
                0x04 => self.div[slice] = value,
                _ => {}
            }
            return;
        }
        match offset {
            0x78 => self.resus_ctrl = value,
            0x80..=0x90 => self.fc0[(offset - 0x80) as usize / 4] = value,
            // FC0_SRC: counts at once
            0x94 => {
                self.fc0[5] = value;
                let f = self.freqs();
                let hz = match value & 0xFF {
                    0x01 => f.pll_sys,
                    0x02 => f.pll_usb,
                    0x03 | 0x04 => f.rosc,
                    0x05 => f.xosc,
                    0x08 => f.reference,
                    0x09 => f.sys,
                    0x0A => f.peri,
                    0x0B => f.usb,
                    0x0C => f.adc,
                    0x0D => f.rtc,
                    _ => 0,
                };
                // KHZ in 29:5, a fraction of 1/32 kHz below
                self.fc0_result = ((hz * 32 / 1000) as u32) & 0x3FFF_FFFF;
            }
            0xA0..=0xAC => self.wake_sleep[(offset - 0xA0) as usize / 4] = value,
            0xBC => self.inte = value & 1,
            0xC0 => self.intf = value & 1,
            _ => {}
        }
    }
}

/// CTRL.TRIGGER, ENABLE.
const WD_TRIGGER: u32 = 1 << 31;
const WD_ENABLE: u32 = 1 << 30;
/// TICK.ENABLE, RUNNING.
const TICK_ENABLE: u32 = 1 << 9;
const TICK_RUNNING: u32 = 1 << 10;
/// REASON.TIMER, FORCE.
const REASON_TIMER: u32 = 1;
const REASON_FORCE: u32 = 2;

#[derive(Debug, Clone)]
pub struct Watchdog {
    ctrl: u32,
    reason: u32,
    pub scratch: [u32; 8],
    tick: u32,
    /// The counter, in ticks × 1 (it goes down by 2 per tick).
    count: u32,
    /// When `count` was last brought up to date, and the picoseconds of the
    /// tick under way then.
    synced: u64,
    partial: u64,
    /// The next reset was asked by TRIGGER.
    forced: bool,
}

impl Default for Watchdog {
    fn default() -> Self {
        Self {
            ctrl: 0x0700_0000,
            reason: 0,
            scratch: [0; 8],
            tick: TICK_ENABLE,
            count: 0,
            synced: 0,
            partial: 0,
            forced: false,
        }
    }
}

impl Watchdog {
    /// The period of the tick, picoseconds; `None` while it does not run.
    pub fn tick_period(&self, freqs: &Freqs) -> Option<u64> {
        let cycles = u64::from(self.tick & 0x1FF);
        if self.tick & TICK_ENABLE == 0 || cycles == 0 || freqs.reference == 0 {
            return None;
        }
        Some(cycles * PS_PER_S / freqs.reference)
    }

    /// The reset of the chip by `cause`: the scratch registers stay, REASON
    /// tells why.
    pub fn chip_reset(&mut self, cause: ResetCause) {
        let ResetCause::Watchdog = cause;
        self.reason = if self.forced {
            REASON_FORCE
        } else {
            REASON_TIMER
        };
        self.ctrl = 0x0700_0000;
        self.count = 0;
        self.forced = false;
    }

    /// Brings the counter up to `now`.
    fn sync(&mut self, now: u64, freqs: &Freqs) {
        let elapsed = now.saturating_sub(self.synced) + self.partial;
        self.synced = now;
        match self.tick_period(freqs) {
            Some(period) => {
                let ticks = elapsed / period;
                self.partial = elapsed % period;
                if self.ctrl & WD_ENABLE != 0 {
                    self.count = self
                        .count
                        .saturating_sub(u32::try_from(ticks.saturating_mul(2)).unwrap_or(u32::MAX));
                }
            }
            None => self.partial = 0,
        }
    }

    pub fn peek(&self, offset: u32, _now: u64) -> u32 {
        match offset {
            0x00 => (self.ctrl & !0x00FF_FFFF) | (self.count & 0x00FF_FFFF),
            0x04 => 0,
            0x08 => self.reason,
            0x0C..=0x28 => self.scratch[(offset - 0x0C) as usize / 4],
            0x2C => {
                let running = if self.tick & TICK_ENABLE != 0 && self.tick & 0x1FF != 0 {
                    TICK_RUNNING
                } else {
                    0
                };
                (self.tick & 0x3FF) | running
            }
            _ => 0,
        }
    }

    /// A write; whether it resets the chip (CTRL.TRIGGER).
    pub fn write(&mut self, offset: u32, value: u32, now: u64, freqs: &Freqs) -> bool {
        self.sync(now, freqs);
        match offset {
            0x00 => {
                self.ctrl = value & 0x4700_0000;
                if value & WD_TRIGGER != 0 {
                    self.forced = true;
                    return true;
                }
            }
            0x04 => self.count = value & 0x00FF_FFFF,
            0x0C..=0x28 => self.scratch[(offset - 0x0C) as usize / 4] = value,
            0x2C => self.tick = value & 0x3FF,
            _ => {}
        }
        false
    }

    /// The time it runs out, and whether it ran out by `now`.
    pub fn update(&mut self, now: u64, freqs: &Freqs) -> (Option<u64>, bool) {
        self.sync(now, freqs);
        if self.ctrl & WD_ENABLE == 0 {
            return (None, false);
        }
        if self.count == 0 {
            return (None, true);
        }
        let Some(period) = self.tick_period(freqs) else {
            return (None, false);
        };
        let ticks = u64::from(self.count.div_ceil(2));
        (Some(now + ticks * period - self.partial), false)
    }
}
