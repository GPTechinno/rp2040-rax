//! PIO0 and PIO1 (datasheet 3): four state machines each, sharing 32
//! instructions, with their FIFOs, IRQ flags and the pins they drive.
//!
//! An enabled state machine runs one instruction per cycle of clk_sys /
//! (INT + FRAC / 256), its delay cycles after it, its side-set at its start.
//! The machine catches up when the PIO is looked at (a register access, the
//! machine servicing the peripherals); a state machine stalled on something
//! only the core or the DMA changes (a FIFO, an IRQ flag) skips to now. Its
//! pin changes are kept with their times for the board
//! ([`Pio::take_pin_changes`]). A write to SMn_INSTR runs the instruction
//! at once, enabled or not.

use std::collections::VecDeque;

use super::clocks::Freqs;

const SMS: usize = 4;

#[derive(Debug, Clone)]
struct Sm {
    clkdiv: u32,
    execctrl: u32,
    shiftctrl: u32,
    pinctrl: u32,
    pc: u32,
    x: u32,
    y: u32,
    isr: u32,
    isr_count: u32,
    osr: u32,
    /// Bits shifted out of the OSR (32: empty).
    osr_count: u32,
    tx: VecDeque<u32>,
    rx: VecDeque<u32>,
    delay: u32,
    /// An instruction to run instead of the next one (SMn_INSTR, OUT EXEC,
    /// MOV EXEC).
    exec: Option<u16>,
    /// The instruction last run or stalled on.
    current: u16,
    stalled: bool,
    /// When the next cycle runs, picoseconds.
    next_cycle: u64,
}

impl Default for Sm {
    fn default() -> Self {
        Self {
            clkdiv: 0x0001_0000,
            execctrl: 0x0001_F000,
            shiftctrl: 0x000C_0000,
            pinctrl: 0x1400_0000,
            pc: 0,
            x: 0,
            y: 0,
            isr: 0,
            isr_count: 0,
            osr: 0,
            osr_count: 32,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            delay: 0,
            exec: None,
            current: 0,
            stalled: false,
            next_cycle: 0,
        }
    }
}

impl Sm {
    fn tx_depth(&self) -> usize {
        match (self.shiftctrl >> 30) & 3 {
            1 => 8,
            2 => 0,
            _ => 4,
        }
    }

    fn rx_depth(&self) -> usize {
        match (self.shiftctrl >> 30) & 3 {
            2 => 8,
            1 => 0,
            _ => 4,
        }
    }

    fn pull_thresh(&self) -> u32 {
        match (self.shiftctrl >> 25) & 0x1F {
            0 => 32,
            n => n,
        }
    }

    fn push_thresh(&self) -> u32 {
        match (self.shiftctrl >> 20) & 0x1F {
            0 => 32,
            n => n,
        }
    }

    fn out_right(&self) -> bool {
        self.shiftctrl & (1 << 19) != 0
    }

    fn in_right(&self) -> bool {
        self.shiftctrl & (1 << 18) != 0
    }

    fn autopull(&self) -> bool {
        self.shiftctrl & (1 << 17) != 0
    }

    fn autopush(&self) -> bool {
        self.shiftctrl & (1 << 16) != 0
    }

    fn wrap_top(&self) -> u32 {
        (self.execctrl >> 12) & 0x1F
    }

    fn wrap_bottom(&self) -> u32 {
        (self.execctrl >> 7) & 0x1F
    }

    /// The period of a cycle, picoseconds.
    fn cycle(&self, freqs: &Freqs) -> u64 {
        let int = u64::from(self.clkdiv >> 16);
        let int = if int == 0 { 65_536 } else { int };
        let frac = u64::from((self.clkdiv >> 8) & 0xFF);
        (Freqs::period(freqs.sys) * (int * 256 + frac) / 256).max(1)
    }

    fn restart(&mut self) {
        self.isr = 0;
        self.isr_count = 0;
        self.osr = 0;
        self.osr_count = 32;
        self.delay = 0;
        self.stalled = false;
        self.exec = None;
    }
}

#[derive(Debug, Clone, Default)]
pub struct Pio {
    instr: [u16; 32],
    enabled: u32,
    fdebug: u32,
    irq_flags: u32,
    input_sync_bypass: u32,
    inte: [u32; 2],
    intf: [u32; 2],
    sm: [Sm; SMS],
    pins_out: u32,
    pins_oe: u32,
    /// The levels of the GPIO as the inputs see them.
    pub inputs: u32,
    /// When the state machines were last brought up to date.
    synced: u64,
    pin_changes: Vec<(u64, u32, u32)>,
    notes: Vec<String>,
}

/// Bits `count` of `value` from bit 0, `count` of 32 meaning all.
fn low(value: u32, count: u32) -> u32 {
    if count >= 32 {
        value
    } else {
        value & ((1 << count) - 1)
    }
}

/// The mask of `count` pins from `base`, wrapping at 32.
fn pin_mask(base: u32, count: u32) -> u32 {
    low(u32::MAX, count).rotate_left(base)
}

impl Pio {
    pub fn reset(&mut self) {
        let inputs = self.inputs;
        *self = Self::default();
        self.inputs = inputs;
    }

    /// The pins' outputs and output enables.
    pub fn pins(&self) -> (u32, u32) {
        (self.pins_out, self.pins_oe)
    }

    pub fn take_pin_changes(&mut self) -> Vec<(u64, u32, u32)> {
        std::mem::take(&mut self.pin_changes)
    }

    pub fn take_notes(&mut self) -> Vec<String> {
        std::mem::take(&mut self.notes)
    }

    fn set_pins(&mut self, at: u64, mask: u32, values: u32, dirs: bool) {
        let (out, oe) = (self.pins_out, self.pins_oe);
        if dirs {
            self.pins_oe = (oe & !mask) | (values & mask);
        } else {
            self.pins_out = (out & !mask) | (values & mask);
        }
        if (self.pins_out, self.pins_oe) != (out, oe) {
            self.pin_changes.push((at, self.pins_out, self.pins_oe));
        }
    }

    pub fn tx_dreq(&self, sm: usize) -> bool {
        self.sm[sm].tx.len() < self.sm[sm].tx_depth()
    }

    pub fn rx_dreq(&self, sm: usize) -> bool {
        !self.sm[sm].rx.is_empty()
    }

    fn intr(&self) -> u32 {
        let mut intr = (self.irq_flags & 0xF) << 8;
        for (i, sm) in self.sm.iter().enumerate() {
            if !sm.rx.is_empty() {
                intr |= 1 << i;
            }
            if sm.tx.len() < sm.tx_depth() {
                intr |= 1 << (4 + i);
            }
        }
        intr
    }

    /// PIOn_IRQ_0 and PIOn_IRQ_1.
    pub fn irq(&self) -> [bool; 2] {
        let intr = self.intr();
        [0, 1].map(|i| (intr & self.inte[i]) | self.intf[i] != 0)
    }

    /// The IRQ flag an instruction's index names for state machine `n`.
    fn irq_index(index: u32, n: usize) -> u32 {
        if index & 0x10 != 0 {
            (index & 4) | ((index + n as u32) & 3)
        } else {
            index & 7
        }
    }

    /// Runs the state machines up to `now`.
    fn advance(&mut self, now: u64, freqs: &Freqs) {
        if self.enabled == 0 || freqs.sys == 0 {
            self.synced = now;
            return;
        }
        // in turn, a cycle at a time, so that they see each other's flags
        loop {
            let next = (0..SMS)
                .filter(|&n| self.enabled & (1 << n) != 0)
                .map(|n| (self.sm[n].next_cycle.max(self.synced), n))
                .min();
            let Some((at, n)) = next else { break };
            if at > now {
                break;
            }
            let cycle = self.sm[n].cycle(freqs);
            self.step(n, at);
            let sm = &mut self.sm[n];
            if sm.stalled && sm.delay == 0 && self.only_external_stall(n) {
                // nothing the other state machines do frees it: skip to now
                let skipped = (now - at) / cycle;
                self.sm[n].next_cycle = at + (skipped + 1) * cycle;
            } else {
                self.sm[n].next_cycle = at + cycle;
            }
        }
        self.synced = now;
    }

    /// Whether state machine `n` waits on something only the core, the DMA
    /// or the pins change (a FIFO, a pin), not another state machine.
    fn only_external_stall(&self, n: usize) -> bool {
        let op = self.sm[n].current >> 13;
        // WAIT on an IRQ flag or IRQ with wait: another state machine may
        // change it
        !(op == 1 && (self.sm[n].current >> 5) & 3 == 2 || op == 6)
            || self.enabled.count_ones() == 1
    }

    /// One cycle of state machine `n` at `at`.
    fn step(&mut self, n: usize, at: u64) {
        if self.sm[n].delay > 0 {
            self.sm[n].delay -= 1;
            return;
        }
        let (instr, forced) = match self.sm[n].exec {
            Some(i) => (i, true),
            None => (self.instr[self.sm[n].pc as usize & 31], false),
        };
        self.execute(n, instr, forced, at);
    }

    /// Runs `instr` on state machine `n`: its side-set, its operation; then,
    /// unless it stalled, its delay and the next PC.
    fn execute(&mut self, n: usize, instr: u16, forced: bool, at: u64) {
        let instr32 = u32::from(instr);
        let pinctrl = self.sm[n].pinctrl;
        let execctrl = self.sm[n].execctrl;
        let sideset_count = (pinctrl >> 29) & 7;
        let side_en = execctrl & (1 << 30) != 0;
        let field = (instr32 >> 8) & 0x1F;
        let delay_bits = 5 - sideset_count;
        let delay = low(field, delay_bits);
        let side = field >> delay_bits;
        // side-set, at the start of the instruction, stalled or not
        let side_bits = if side_en {
            sideset_count.saturating_sub(1)
        } else {
            sideset_count
        };
        let side_on = side_bits > 0 && (!side_en || side & (1 << side_bits) != 0);
        if side_on {
            let base = (pinctrl >> 10) & 0x1F;
            let value = low(side, side_bits);
            let dirs = execctrl & (1 << 29) != 0;
            self.set_pins(at, pin_mask(base, side_bits), value.rotate_left(base), dirs);
        }
        self.sm[n].current = instr;
        let mut jumped = false;
        let stalled = match instr32 >> 13 {
            0 => {
                let sm = &mut self.sm[n];
                let take = match (instr32 >> 5) & 7 {
                    0 => true,
                    1 => sm.x == 0,
                    2 => {
                        let t = sm.x != 0;
                        sm.x = sm.x.wrapping_sub(1);
                        t
                    }
                    3 => sm.y == 0,
                    4 => {
                        let t = sm.y != 0;
                        sm.y = sm.y.wrapping_sub(1);
                        t
                    }
                    5 => sm.x != sm.y,
                    6 => {
                        let pin = (execctrl >> 24) & 0x1F;
                        self.inputs & (1 << pin) != 0
                    }
                    _ => sm.osr_count < sm.pull_thresh(),
                };
                if take {
                    self.sm[n].pc = instr32 & 0x1F;
                    jumped = true;
                }
                false
            }
            1 => {
                let polarity = instr32 & 0x80 != 0;
                let index = instr32 & 0x1F;
                match (instr32 >> 5) & 3 {
                    0 => (self.inputs & (1 << index) != 0) != polarity,
                    1 => {
                        let base = (pinctrl >> 15) & 0x1F;
                        (self.inputs.rotate_right(base) & (1 << index) != 0) != polarity
                    }
                    2 => {
                        let flag = 1 << Self::irq_index(index, n);
                        let set = self.irq_flags & flag != 0;
                        if set == polarity && polarity {
                            self.irq_flags &= !flag;
                        }
                        set != polarity
                    }
                    _ => false,
                }
            }
            2 => self.op_in(n, instr32),
            3 => self.op_out(n, instr32, at, &mut jumped),
            4 => {
                if instr32 & 0x80 == 0 {
                    self.op_push(n, instr32)
                } else {
                    self.op_pull(n, instr32)
                }
            }
            5 => self.op_mov(n, instr32, at, &mut jumped),
            6 => {
                let flag = 1 << Self::irq_index(instr32 & 0x1F, n);
                let clear = instr32 & 0x40 != 0;
                let wait = instr32 & 0x20 != 0;
                let sm = &self.sm[n];
                if clear {
                    self.irq_flags &= !flag;
                    false
                } else if sm.stalled && sm.current == instr {
                    // waiting for it to be cleared
                    self.irq_flags & flag != 0
                } else {
                    self.irq_flags |= flag;
                    wait
                }
            }
            _ => {
                let data = instr32 & 0x1F;
                match (instr32 >> 5) & 7 {
                    0 | 4 => {
                        let base = (pinctrl >> 5) & 0x1F;
                        let count = (pinctrl >> 26) & 7;
                        let dirs = (instr32 >> 5) & 7 == 4;
                        self.set_pins(at, pin_mask(base, count), data.rotate_left(base), dirs);
                    }
                    1 => self.sm[n].x = data,
                    2 => self.sm[n].y = data,
                    _ => {}
                }
                false
            }
        };
        let sm = &mut self.sm[n];
        sm.stalled = stalled;
        if stalled {
            if forced {
                sm.exec = Some(instr);
            }
            return;
        }
        if forced && sm.exec == Some(instr) {
            sm.exec = None;
        }
        sm.delay = delay;
        if !jumped && !forced {
            sm.pc = if sm.pc == sm.wrap_top() {
                sm.wrap_bottom()
            } else {
                (sm.pc + 1) & 31
            };
        }
    }

    fn op_in(&mut self, n: usize, instr: u32) -> bool {
        let count = match instr & 0x1F {
            0 => 32,
            c => c,
        };
        let base = (self.sm[n].pinctrl >> 15) & 0x1F;
        let inputs = self.inputs;
        let sm = &mut self.sm[n];
        if sm.autopush() && sm.isr_count >= sm.push_thresh() {
            if sm.rx.len() >= sm.rx_depth() {
                return true;
            }
            sm.rx.push_back(sm.isr);
            sm.isr = 0;
            sm.isr_count = 0;
        }
        let source = match (instr >> 5) & 7 {
            0 => inputs.rotate_right(base),
            1 => sm.x,
            2 => sm.y,
            6 => sm.isr,
            7 => sm.osr,
            _ => 0,
        };
        let bits = low(source, count);
        sm.isr = if count == 32 {
            bits
        } else if sm.in_right() {
            (sm.isr >> count) | (bits << (32 - count))
        } else {
            (sm.isr << count) | bits
        };
        sm.isr_count = (sm.isr_count + count).min(32);
        if sm.autopush() && sm.isr_count >= sm.push_thresh() && sm.rx.len() < sm.rx_depth() {
            sm.rx.push_back(sm.isr);
            sm.isr = 0;
            sm.isr_count = 0;
        }
        false
    }

    fn op_out(&mut self, n: usize, instr: u32, at: u64, jumped: &mut bool) -> bool {
        let count = match instr & 0x1F {
            0 => 32,
            c => c,
        };
        let sm = &mut self.sm[n];
        if sm.autopull() && sm.osr_count >= sm.pull_thresh() {
            match sm.tx.pop_front() {
                Some(word) => {
                    sm.osr = word;
                    sm.osr_count = 0;
                }
                None => {
                    self.fdebug |= 1 << (24 + n);
                    return true;
                }
            }
        }
        let value = if sm.out_right() {
            let v = low(sm.osr, count);
            sm.osr = if count == 32 { 0 } else { sm.osr >> count };
            v
        } else {
            let v = if count == 32 {
                sm.osr
            } else {
                sm.osr >> (32 - count)
            };
            sm.osr = if count == 32 { 0 } else { sm.osr << count };
            v
        };
        sm.osr_count = (sm.osr_count + count).min(32);
        let pinctrl = sm.pinctrl;
        match (instr >> 5) & 7 {
            0 | 4 => {
                let base = pinctrl & 0x1F;
                let out_count = (pinctrl >> 20) & 0x3F;
                let dirs = (instr >> 5) & 7 == 4;
                self.set_pins(at, pin_mask(base, out_count), value.rotate_left(base), dirs);
            }
            1 => sm.x = value,
            2 => sm.y = value,
            5 => {
                sm.pc = value & 0x1F;
                *jumped = true;
            }
            6 => {
                sm.isr = value;
                sm.isr_count = count;
            }
            7 => {
                sm.exec = Some(value as u16);
                *jumped = true;
            }
            _ => {}
        }
        false
    }

    fn op_push(&mut self, n: usize, instr: u32) -> bool {
        let sm = &mut self.sm[n];
        let if_full = instr & 0x40 != 0;
        let block = instr & 0x20 != 0;
        if if_full && sm.isr_count < sm.push_thresh() {
            return false;
        }
        if sm.rx.len() >= sm.rx_depth() {
            if block {
                return true;
            }
            self.fdebug |= 1 << n;
        } else {
            sm.rx.push_back(sm.isr);
        }
        sm.isr = 0;
        sm.isr_count = 0;
        false
    }

    fn op_pull(&mut self, n: usize, instr: u32) -> bool {
        let sm = &mut self.sm[n];
        let if_empty = instr & 0x40 != 0;
        let block = instr & 0x20 != 0;
        if (if_empty || sm.autopull()) && sm.osr_count < sm.pull_thresh() {
            return false;
        }
        match sm.tx.pop_front() {
            Some(word) => sm.osr = word,
            None if block => {
                self.fdebug |= 1 << (24 + n);
                return true;
            }
            None => sm.osr = sm.x,
        }
        sm.osr_count = 0;
        false
    }

    fn op_mov(&mut self, n: usize, instr: u32, at: u64, jumped: &mut bool) -> bool {
        let base = (self.sm[n].pinctrl >> 15) & 0x1F;
        let inputs = self.inputs;
        let sm = &mut self.sm[n];
        let status_n = (sm.execctrl & 0xF) as usize;
        let source = match instr & 7 {
            0 => inputs.rotate_right(base),
            1 => sm.x,
            2 => sm.y,
            5 => {
                let level = if sm.execctrl & (1 << 4) != 0 {
                    sm.rx.len()
                } else {
                    sm.tx.len()
                };
                if level < status_n { u32::MAX } else { 0 }
            }
            6 => sm.isr,
            7 => sm.osr,
            _ => 0,
        };
        let value = match (instr >> 3) & 3 {
            1 => !source,
            2 => source.reverse_bits(),
            _ => source,
        };
        let pinctrl = sm.pinctrl;
        match (instr >> 5) & 7 {
            0 => {
                let out_base = pinctrl & 0x1F;
                let out_count = (pinctrl >> 20) & 0x3F;
                self.set_pins(
                    at,
                    pin_mask(out_base, out_count),
                    value.rotate_left(out_base),
                    false,
                );
            }
            1 => sm.x = value,
            2 => sm.y = value,
            4 => {
                sm.exec = Some(value as u16);
                *jumped = true;
            }
            5 => {
                sm.pc = value & 0x1F;
                *jumped = true;
            }
            6 => {
                sm.isr = value;
                sm.isr_count = 0;
            }
            7 => {
                sm.osr = value;
                sm.osr_count = 0;
            }
            _ => {}
        }
        false
    }

    fn fstat(&self) -> u32 {
        let mut f = 0;
        for (i, sm) in self.sm.iter().enumerate() {
            if sm.rx.len() >= sm.rx_depth() {
                f |= 1 << i;
            }
            if sm.rx.is_empty() {
                f |= 1 << (8 + i);
            }
            if sm.tx.len() >= sm.tx_depth() {
                f |= 1 << (16 + i);
            }
            if sm.tx.is_empty() {
                f |= 1 << (24 + i);
            }
        }
        f
    }

    pub fn peek(&self, offset: u32) -> u32 {
        match offset {
            0x000 => self.enabled,
            0x004 => self.fstat(),
            0x008 => self.fdebug,
            0x00C => self.sm.iter().enumerate().fold(0, |acc, (i, sm)| {
                acc | ((sm.tx.len() as u32) << (8 * i)) | ((sm.rx.len() as u32) << (8 * i + 4))
            }),
            0x020..=0x02C => self.sm[(offset - 0x020) as usize / 4]
                .rx
                .front()
                .copied()
                .unwrap_or(0),
            0x030 => self.irq_flags,
            0x038 => self.input_sync_bypass,
            0x03C => self.pins_out,
            0x040 => self.pins_oe,
            // DBG_CFGINFO: 32 instructions, 4 state machines, FIFOs of 4
            0x044 => 0x0020_0404,
            0x048..=0x0C4 => u32::from(self.instr[(offset - 0x048) as usize / 4]),
            0x0C8..=0x124 => {
                let sm = &self.sm[(offset - 0x0C8) as usize / 0x18];
                match (offset - 0x0C8) % 0x18 {
                    0x00 => sm.clkdiv,
                    0x04 => (sm.execctrl & !(1 << 31)) | (u32::from(sm.stalled) << 31),
                    0x08 => sm.shiftctrl,
                    0x0C => sm.pc,
                    0x10 => u32::from(sm.current),
                    _ => sm.pinctrl,
                }
            }
            0x128 => self.intr(),
            0x12C => self.inte[0],
            0x130 => self.intf[0],
            0x134 => (self.intr() & self.inte[0]) | self.intf[0],
            0x138 => self.inte[1],
            0x13C => self.intf[1],
            0x140 => (self.intr() & self.inte[1]) | self.intf[1],
            _ => 0,
        }
    }

    pub fn read(&mut self, offset: u32, now: u64, freqs: &Freqs) -> u32 {
        self.advance(now, freqs);
        let value = self.peek(offset);
        if (0x020..=0x02C).contains(&offset) {
            let n = (offset - 0x020) as usize / 4;
            if self.sm[n].rx.pop_front().is_none() {
                self.fdebug |= 1 << (8 + n);
            }
        }
        value
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64, freqs: &Freqs) {
        self.advance(now, freqs);
        match offset {
            0x000 => {
                let newly = value & 0xF & !self.enabled;
                for (n, sm) in self.sm.iter_mut().enumerate() {
                    if value & (1 << (4 + n)) != 0 {
                        sm.restart();
                    }
                    if newly & (1 << n) != 0 || value & (1 << (8 + n)) != 0 {
                        sm.next_cycle = now;
                    }
                }
                self.enabled = value & 0xF;
            }
            0x008 => self.fdebug &= !value,
            0x010..=0x01C => {
                let n = (offset - 0x010) as usize / 4;
                let sm = &mut self.sm[n];
                if sm.tx.len() < sm.tx_depth() {
                    sm.tx.push_back(value);
                } else {
                    self.fdebug |= 1 << (16 + n);
                }
            }
            0x030 => self.irq_flags &= !(value & 0xFF),
            0x034 => self.irq_flags |= value & 0xFF,
            0x038 => self.input_sync_bypass = value,
            0x048..=0x0C4 => self.instr[(offset - 0x048) as usize / 4] = value as u16,
            0x0C8..=0x124 => {
                let n = (offset - 0x0C8) as usize / 0x18;
                match (offset - 0x0C8) % 0x18 {
                    0x00 => self.sm[n].clkdiv = value & 0xFFFF_FF00,
                    0x04 => self.sm[n].execctrl = value & 0x7FFF_FF9F,
                    0x08 => {
                        let sm = &mut self.sm[n];
                        if (sm.shiftctrl ^ value) & (3 << 30) != 0 {
                            sm.tx.clear();
                            sm.rx.clear();
                        }
                        sm.shiftctrl = value & 0xFFFF_0000;
                    }
                    0x10 => {
                        // runs at once
                        self.sm[n].exec = Some(value as u16);
                        self.execute(n, value as u16, true, now);
                    }
                    0x14 => self.sm[n].pinctrl = value,
                    _ => {}
                }
            }
            0x12C => self.inte[0] = value & 0xFFF,
            0x130 => self.intf[0] = value & 0xFFF,
            0x138 => self.inte[1] = value & 0xFFF,
            0x13C => self.intf[1] = value & 0xFFF,
            _ => {}
        }
    }

    /// Advances to `now`; the time of the next cycle of a state machine that
    /// is not stalled.
    pub fn update(&mut self, now: u64, freqs: &Freqs) -> Option<u64> {
        self.advance(now, freqs);
        (0..SMS)
            .filter(|&n| self.enabled & (1 << n) != 0 && !self.sm[n].stalled)
            .map(|n| self.sm[n].next_cycle)
            .min()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The WS2812 program: `out x, 1 side 0 [2]; jmp !x 3 side 1 [1]; jmp 0
    /// side 1 [4]; nop side 0 [4]`, side-set 1 bit on pin 1, autopull at
    /// 24 bits, shifting left.
    #[test]
    fn a_ws2812_program_sends_its_bits_with_their_timing() {
        let freqs = Freqs {
            sys: 125_000_000,
            ..Freqs::default()
        };
        let mut pio = Pio::default();
        let program: [u16; 4] = [0x6221, 0x1123, 0x1400, 0xA442];
        for (i, &op) in program.iter().enumerate() {
            pio.write(0x048 + 4 * i as u32, u32::from(op), 0, &freqs);
        }
        // SM0: side-set 1 on pin 1, wrap 0..3, autopull 24 left, 8 MHz
        pio.write(
            0x0DC,
            (1 << 29) | (1 << 26) | (1 << 10) | (1 << 5),
            0,
            &freqs,
        );
        pio.write(0x0CC, 3 << 12, 0, &freqs);
        pio.write(0x0D0, (24 << 25) | (1 << 17), 0, &freqs);
        pio.write(0x0C8, (15 << 16) | (160 << 8), 0, &freqs);
        // pin 1 an output
        pio.write(0x0D8, 0xE081, 0, &freqs);
        pio.write(0x0D8, 0x0000, 0, &freqs);
        pio.write(0x000, 1, 0, &freqs);
        pio.write(0x010, 0xFF00_0000, 0, &freqs);
        pio.update(100_000_000, &freqs);
        let changes = pio.take_pin_changes();
        // 24 bits: a high and a low each
        let highs: Vec<u64> = changes
            .windows(2)
            .filter(|w| w[0].1 & 2 != 0 && w[1].1 & 2 == 0)
            .map(|w| w[1].0 - w[0].0)
            .collect();
        assert_eq!(highs.len(), 24, "{changes:?}");
        // a one is high for 7 cycles of 125 ns, a zero for 2
        assert!(
            highs[..8].iter().all(|&h| (870_000..880_000).contains(&h)),
            "{highs:?}"
        );
        assert!(
            highs[8..].iter().all(|&h| (245_000..255_000).contains(&h)),
            "{highs:?}"
        );
        assert!(pio.sm[0].stalled, "waits for more");
    }
}
