//! TIMER (datasheet 4.6): a 64-bit count of the watchdog's ticks (1 µs
//! once the tick is set up), four alarms on its low 32 bits.
//!
//! An armed alarm fires when the count reaches its value: it disarms and
//! raises its interrupt (TIMER_IRQ_n). Reading TIMELR latches the high half
//! for TIMEHR; writing TIMELW then TIMEHW sets the count.

use super::clocks::{Freqs, Watchdog};

#[derive(Debug, Clone, Default)]
pub struct Timer {
    time: u64,
    /// When `time` was last brought up to date, and the picoseconds of the
    /// tick under way then.
    synced: u64,
    partial: u64,
    latched_high: u32,
    written_low: u32,
    alarm: [u32; 4],
    armed: u32,
    intr: u32,
    inte: u32,
    intf: u32,
    pause: bool,
    dbgpause: u32,
}

impl Timer {
    /// Brings the count up to `now`, firing the alarms it passes.
    pub fn sync(&mut self, now: u64, wd: &Watchdog, freqs: &Freqs) {
        let elapsed = now.saturating_sub(self.synced) + self.partial;
        self.synced = now;
        let Some(period) = wd.tick_period(freqs).filter(|_| !self.pause) else {
            self.partial = 0;
            return;
        };
        let ticks = elapsed / period;
        self.partial = elapsed % period;
        if ticks == 0 {
            return;
        }
        let old = self.time as u32;
        for n in 0..4 {
            let bit = 1 << n;
            if self.armed & bit == 0 {
                continue;
            }
            // the alarm is in (old, old + ticks]
            let ahead = u64::from(self.alarm[n].wrapping_sub(old).wrapping_sub(1)) + 1;
            if ahead <= ticks {
                self.armed &= !bit;
                self.intr |= bit;
            }
        }
        self.time += ticks;
    }

    pub fn peek(&self, offset: u32) -> u32 {
        match offset {
            0x08 => self.latched_high,
            0x0C | 0x28 => self.time as u32,
            0x24 => (self.time >> 32) as u32,
            0x10..=0x1C => self.alarm[(offset - 0x10) as usize / 4],
            0x20 => self.armed,
            0x2C => self.dbgpause,
            0x30 => u32::from(self.pause),
            0x34 => self.intr,
            0x38 => self.inte,
            0x3C => self.intf,
            0x40 => (self.intr | self.intf) & self.inte,
            _ => 0,
        }
    }

    pub fn read(&mut self, offset: u32, now: u64, wd: &Watchdog, freqs: &Freqs) -> u32 {
        self.sync(now, wd, freqs);
        if offset == 0x0C {
            self.latched_high = (self.time >> 32) as u32;
        }
        self.peek(offset)
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64, wd: &Watchdog, freqs: &Freqs) {
        self.sync(now, wd, freqs);
        match offset {
            0x00 => self.time = (u64::from(value) << 32) | u64::from(self.written_low),
            0x04 => self.written_low = value,
            0x10..=0x1C => {
                let n = (offset - 0x10) as usize / 4;
                self.alarm[n] = value;
                self.armed |= 1 << n;
            }
            0x20 => self.armed &= !(value & 0xF),
            0x2C => self.dbgpause = value & 6,
            0x30 => self.pause = value & 1 != 0,
            0x34 => self.intr &= !(value & 0xF),
            0x38 => self.inte = value & 0xF,
            0x3C => self.intf = value & 0xF,
            _ => {}
        }
    }

    /// Advances to `now`; the time of the next alarm.
    pub fn update(&mut self, now: u64, wd: &Watchdog, freqs: &Freqs) -> Option<u64> {
        self.sync(now, wd, freqs);
        let period = wd.tick_period(freqs).filter(|_| !self.pause)?;
        let low = self.time as u32;
        (0..4)
            .filter(|n| self.armed & (1 << n) != 0)
            .map(|n| {
                let ahead = u64::from(self.alarm[n].wrapping_sub(low).wrapping_sub(1)) + 1;
                now + ahead * period - self.partial
            })
            .min()
    }

    /// TIMER_IRQ_0 to 3, as bits 0 to 3.
    pub fn irq_lines(&self) -> u32 {
        (self.intr | self.intf) & self.inte
    }
}
