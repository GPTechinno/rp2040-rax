//! IO_BANK0 and IO_QSPI (the pins' functions, overrides and interrupts),
//! PADS_BANK0 and PADS_QSPI (datasheet 2.19).
//!
//! A pin's level: what its function drives when its output is enabled (the
//! SIO, a PIO, a UART's TX idling high), after the overrides and the pad's
//! output disable; otherwise what the board drives
//! ([`Io::set_input`]), or its pull. A level or edge on a pin's input raises
//! IO_IRQ_BANK0 as PROC0_INTE asks. The board sees the levels change in
//! [`Io::take_events`], for the pins of [`Io::watch`].
//!
//! The QSPI pins: SS is high while the XIP's SSI does not select the flash
//! (or held low by the board: BOOTSEL), or what its output override forces;
//! [`Io::flash_selected`] tells the flash.

use super::pio::Pio;
use super::sio::Sio;
use super::{IO_BANK0, IO_QSPI, PADS_BANK0};

pub const PINS: usize = 30;
const QSPI_PINS: usize = 6;
const QSPI_SS: usize = 1;
/// FUNCSEL values.
const F_UART: u32 = 2;
const F_SIO: u32 = 5;
const F_PIO0: u32 = 6;
const F_PIO1: u32 = 7;
const F_NULL: u32 = 0x1F;
/// Pad bits.
const PAD_PDE: u32 = 1 << 2;
const PAD_PUE: u32 = 1 << 3;
const PAD_IE: u32 = 1 << 6;
const PAD_OD: u32 = 1 << 7;
const PAD_RESET: u32 = 0x56;

/// The UART TX pins: UART0 on 0, 12, 16, 28, UART1 on 4, 8, 20, 24.
fn uart_tx(pin: usize) -> bool {
    matches!(pin, 0 | 12 | 16 | 28 | 4 | 8 | 20 | 24)
}

/// Applies a 2-bit override: 0 as is, 1 inverted, 2 low, 3 high.
fn over(value: bool, over: u32) -> bool {
    match over & 3 {
        0 => value,
        1 => !value,
        2 => false,
        _ => true,
    }
}

#[derive(Debug, Clone)]
pub struct Io {
    ctrl: [u32; PINS],
    qspi_ctrl: [u32; QSPI_PINS],
    pads: [u32; 33],
    pads_qspi: [u32; 7],
    /// Latched edges of bank 0 (bits 2, 3 of each pin's nibble).
    edges: [u32; 4],
    proc0_inte: [u32; 4],
    proc0_intf: [u32; 4],
    other: [u32; 32],
    qspi_regs: [u32; 10],
    /// What the board drives on each pin.
    external: [Option<bool>; PINS],
    /// Whether the board holds SS low (the BOOTSEL button).
    pub bootsel: bool,
    /// The PIOs' outputs and output enables, as last told.
    pio_pins: [(u32, u32); 2],
    /// The input levels at the last look, for the edges.
    last: u32,
    /// The pins whose changes the board sees.
    watch: u32,
    events: Vec<(u64, u32)>,
}

impl Default for Io {
    fn default() -> Self {
        let mut pads = [PAD_RESET; 33];
        pads[0] = 0;
        pads[31] = 0xDA;
        pads[32] = 0x5A;
        Self {
            ctrl: [F_NULL; PINS],
            qspi_ctrl: [0; QSPI_PINS],
            pads,
            pads_qspi: [0, 0x56, 0x52, 0x52, 0x52, 0x52, 0x5A],
            edges: [0; 4],
            proc0_inte: [0; 4],
            proc0_intf: [0; 4],
            other: [0; 32],
            qspi_regs: [0; 10],
            external: [None; PINS],
            bootsel: false,
            pio_pins: [(0, 0); 2],
            last: 0,
            watch: 0,
            events: Vec::new(),
        }
    }
}

impl Io {
    /// The registers back to their reset values; the board's side stays.
    pub fn reset(&mut self) {
        let (external, bootsel, watch) = (self.external, self.bootsel, self.watch);
        *self = Self::default();
        self.external = external;
        self.bootsel = bootsel;
        self.watch = watch;
    }

    pub fn reset_bank0(&mut self) {
        let fresh = Self::default();
        self.ctrl = fresh.ctrl;
        self.edges = fresh.edges;
        self.proc0_inte = fresh.proc0_inte;
        self.proc0_intf = fresh.proc0_intf;
        self.other = fresh.other;
    }

    pub fn reset_qspi(&mut self) {
        self.qspi_ctrl = [0; QSPI_PINS];
        self.qspi_regs = [0; 10];
    }

    pub fn reset_pads_bank0(&mut self) {
        self.pads = Self::default().pads;
    }

    pub fn reset_pads_qspi(&mut self) {
        self.pads_qspi = Self::default().pads_qspi;
    }

    /// The board drives `pin` to `level`, or lets it go (`None`).
    pub fn set_input(&mut self, pin: usize, level: Option<bool>) {
        if pin < PINS {
            self.external[pin] = level;
        }
    }

    /// The board sees the changes of the pins of `mask`.
    pub fn watch(&mut self, mask: u32) {
        self.watch |= mask;
    }

    /// The changes of the watched pins since the last call: the time and the
    /// levels of all the pins after it.
    pub fn take_events(&mut self) -> Vec<(u64, u32)> {
        std::mem::take(&mut self.events)
    }

    pub fn funcsel(&self, pin: usize) -> u32 {
        self.ctrl[pin] & 0x1F
    }

    /// What drives `pin`: its output and output enable.
    fn drive(&self, pin: usize, sio: &Sio) -> (bool, bool) {
        let bit = 1 << pin;
        let (out, oe) = match self.funcsel(pin) {
            F_SIO => (sio.gpio_out & bit != 0, sio.gpio_oe & bit != 0),
            F_PIO0 => (self.pio_pins[0].0 & bit != 0, self.pio_pins[0].1 & bit != 0),
            F_PIO1 => (self.pio_pins[1].0 & bit != 0, self.pio_pins[1].1 & bit != 0),
            F_UART if uart_tx(pin) => (true, true),
            _ => (false, false),
        };
        let ctrl = self.ctrl[pin];
        let out = over(out, ctrl >> 8);
        let oe = over(oe, ctrl >> 12) && self.pads[pin + 1] & PAD_OD == 0;
        (out, oe)
    }

    /// The level on `pin`.
    fn level(&self, pin: usize, sio: &Sio) -> bool {
        let (out, oe) = self.drive(pin, sio);
        if oe {
            return out;
        }
        if let Some(level) = self.external[pin] {
            return level;
        }
        let pad = self.pads[pin + 1];
        match (pad & PAD_PUE != 0, pad & PAD_PDE != 0) {
            (true, false) => true,
            // both: the bus keeper holds the last level
            (true, true) => self.last & (1 << pin) != 0,
            _ => false,
        }
    }

    /// The levels of GPIO0-29 as their inputs see them.
    pub fn levels(&self, sio: &Sio, _pio: &[Pio; 2]) -> u32 {
        (0..PINS).fold(0, |acc, pin| {
            let pad = self.pads[pin + 1];
            let level = pad & PAD_IE != 0 && self.level(pin, sio);
            let level = over(level, self.ctrl[pin] >> 16);
            acc | (u32::from(level) << pin)
        })
    }

    /// The levels of GPIO0-29 on the pins (for the board).
    pub fn pin_levels(&self, sio: &Sio) -> u32 {
        (0..PINS).fold(0, |acc, pin| acc | (u32::from(self.level(pin, sio)) << pin))
    }

    /// Whether the flash's chip select is asserted (SS low), the SSI
    /// selecting it or not.
    pub fn flash_selected(&self, ssi_selects: bool) -> bool {
        let ctrl = self.qspi_ctrl[QSPI_SS];
        let high = match (ctrl >> 8) & 3 {
            0 => !ssi_selects,
            1 => ssi_selects,
            2 => false,
            _ => true,
        };
        !high
    }

    /// The levels of the QSPI pins (SCLK, SS, SD0-3), as GPIO_HI_IN shows
    /// them.
    pub fn qspi_levels(&self) -> u32 {
        let ss_forced = (self.qspi_ctrl[QSPI_SS] >> 8) & 3;
        let ss = match ss_forced {
            2 => false,
            3 => true,
            _ => !self.bootsel,
        };
        // SD0-3 pulled up by the flash's idle outputs
        (u32::from(ss) << QSPI_SS) | 0x3C
    }

    /// Takes in the PIOs' pin changes and the SIO's outputs, at `now`: the
    /// edges they make, and the events of the watched pins.
    pub fn outputs_changed(&mut self, now: u64, sio: &Sio, pio: &mut [Pio; 2]) {
        let mut changes: Vec<(u64, usize, u32, u32)> = Vec::new();
        for (i, p) in pio.iter_mut().enumerate() {
            changes.extend(
                p.take_pin_changes()
                    .into_iter()
                    .map(|(t, o, e)| (t, i, o, e)),
            );
        }
        changes.sort_by_key(|c| c.0);
        for (t, i, out, oe) in changes {
            self.pio_pins[i] = (out, oe);
            self.look(t, sio);
        }
        for (i, p) in pio.iter().enumerate() {
            self.pio_pins[i] = p.pins();
        }
        self.look(now, sio);
    }

    /// Latches the edges since the last look, and notes the watched pins'
    /// changes.
    fn look(&mut self, now: u64, sio: &Sio) {
        let levels = self.pin_levels(sio);
        let changed = levels ^ self.last;
        if changed == 0 {
            return;
        }
        for pin in 0..PINS {
            let bit = 1 << pin;
            if changed & bit == 0 {
                continue;
            }
            let edge = if levels & bit != 0 { 8 } else { 4 };
            self.edges[pin / 8] |= edge << (4 * (pin % 8));
        }
        if changed & self.watch != 0 {
            self.events.push((now, levels));
        }
        self.last = levels;
    }

    /// INTR of bank 0: live levels and latched edges.
    fn intr(&self, n: usize) -> u32 {
        let mut value = self.edges[n];
        for k in 0..8 {
            let pin = n * 8 + k;
            if pin >= PINS {
                break;
            }
            let level = self.last & (1 << pin) != 0;
            value |= (if level { 2 } else { 1 }) << (4 * k);
        }
        value
    }

    /// IO_IRQ_BANK0 for core 0.
    pub fn irq_bank0(&self) -> bool {
        (0..4).any(|n| (self.intr(n) & self.proc0_inte[n]) | self.proc0_intf[n] != 0)
    }

    pub fn peek(&self, base: u32, offset: u32) -> u32 {
        match base {
            IO_BANK0 => match offset {
                0x000..=0x0EC if offset % 8 == 4 => self.ctrl[offset as usize / 8],
                0x000..=0x0EC => 0,
                0x0F0..=0x0FC => self.intr((offset - 0x0F0) as usize / 4),
                0x100..=0x10C => self.proc0_inte[(offset - 0x100) as usize / 4],
                0x110..=0x11C => self.proc0_intf[(offset - 0x110) as usize / 4],
                0x120..=0x12C => {
                    let n = (offset - 0x120) as usize / 4;
                    (self.intr(n) & self.proc0_inte[n]) | self.proc0_intf[n]
                }
                0x130..=0x1AC => self.other[(offset - 0x130) as usize / 4],
                _ => 0,
            },
            IO_QSPI => match offset {
                0x00..=0x2C if offset % 8 == 4 => self.qspi_ctrl[offset as usize / 8],
                // STATUS: the pin's level, from its pad (INFROMPAD) and to the peripherals
                // (INTOPERI): SS low while the board holds it (BOOTSEL) and nothing drives it
                0x00..=0x2C => {
                    let level = (self.qspi_levels() >> (offset / 8)) & 1;
                    (level << 17) | (level << 19)
                }
                0x30..=0x54 => self.qspi_regs[(offset - 0x30) as usize / 4],
                _ => 0,
            },
            PADS_BANK0 => self.pads.get(offset as usize / 4).copied().unwrap_or(0),
            _ => self
                .pads_qspi
                .get(offset as usize / 4)
                .copied()
                .unwrap_or(0),
        }
    }

    pub fn read(&mut self, base: u32, offset: u32, sio: &Sio, _pio: &[Pio; 2]) -> u32 {
        if base == IO_BANK0 && offset < 0xF0 && offset.is_multiple_of(8) {
            let pin = offset as usize / 8;
            let (out, oe) = self.drive(pin, sio);
            let level = self.level(pin, sio);
            return (u32::from(out) << 9)
                | (u32::from(oe) << 13)
                | (u32::from(level) << 17)
                | (u32::from(level) << 19);
        }
        self.peek(base, offset)
    }

    pub fn write(
        &mut self,
        base: u32,
        offset: u32,
        value: u32,
        now: u64,
        sio: &Sio,
        _pio: &[Pio; 2],
    ) {
        match base {
            IO_BANK0 => match offset {
                0x000..=0x0EC if offset % 8 == 4 => self.ctrl[offset as usize / 8] = value,
                // INTR: write 1 to clear an edge
                0x0F0..=0x0FC => self.edges[(offset - 0x0F0) as usize / 4] &= !value,
                0x100..=0x10C => self.proc0_inte[(offset - 0x100) as usize / 4] = value,
                0x110..=0x11C => self.proc0_intf[(offset - 0x110) as usize / 4] = value,
                0x130..=0x1AC => self.other[(offset - 0x130) as usize / 4] = value,
                _ => {}
            },
            IO_QSPI => match offset {
                0x00..=0x2C if offset % 8 == 4 => self.qspi_ctrl[offset as usize / 8] = value,
                0x30..=0x54 => self.qspi_regs[(offset - 0x30) as usize / 4] = value,
                _ => {}
            },
            PADS_BANK0 => {
                if let Some(pad) = self.pads.get_mut(offset as usize / 4) {
                    *pad = value & 0xFF;
                }
            }
            _ => {
                if let Some(pad) = self.pads_qspi.get_mut(offset as usize / 4) {
                    *pad = value & 0xFF;
                }
            }
        }
        self.look(now, sio);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// GPIO_QSPI_SS_STATUS's INFROMPAD.
    fn ss_from_pad(io: &Io) -> bool {
        io.peek(IO_QSPI, 0x08) & (1 << 17) != 0
    }

    #[test]
    fn the_flash_select_reads_low_from_its_pad_while_bootsel_holds_it() {
        let mut io = Io::default();
        assert!(ss_from_pad(&io));
        io.bootsel = true;
        assert!(!ss_from_pad(&io));
        // its output forced high, the pad reads high
        io.qspi_ctrl[QSPI_SS] = 3 << 8;
        assert!(ss_from_pad(&io));
    }
}
