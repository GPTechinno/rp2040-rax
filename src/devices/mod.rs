//! The peripherals and their place in the memory map (datasheet 2.2,
//! "Address map"): the APB peripherals from 0x4000_0000 every 16 KB, the AHB
//! ones from 0x5000_0000 (DMA, the USB controller and its DPRAM, the PIOs),
//! the XIP controller and its SSI at 0x1400_0000 and 0x1800_0000, and the
//! SIO at 0xD000_0000.
//!
//! Each register of a peripheral other than the SIO and the DPRAM has three
//! more addresses (datasheet 2.1.2): +0x1000 XORs the written bits into it,
//! +0x2000 sets them, +0x3000 clears them; the peripheral sees one write of
//! the result. A byte or halfword written to a peripheral reaches the whole
//! register, replicated across its bytes, as on the chip's buses.
//!
//! The peripherals not modelled are registers that keep what is written; the
//! first access to each is reported in [`Peripherals::log`], with the PC
//! that made it.

pub mod adc;
pub mod clocks;
pub mod dma;
pub mod gpio;
pub mod i2c;
pub mod pio;
pub mod regfile;
pub mod sio;
pub mod spi;
pub mod timer;
pub mod uart;
pub mod usb;
pub mod xip;

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

use adc::Adc;
use clocks::{Clocks, Freqs, Resets, Watchdog};
use dma::Dma;
use gpio::Io;
use i2c::I2c;
use pio::Pio;
use regfile::RegFile;
use sio::Sio;
use spi::Spi;
use timer::Timer;
use uart::Uart;
use usb::Usb;
use xip::Xip;

/// The virtual time in picoseconds and the PC of the instruction running,
/// shared by the machine with the peripherals; `kick` asks the machine to
/// service the peripherals after the instruction (a register was written).
#[derive(Default)]
pub struct Clock {
    pub now: AtomicU64,
    pub pc: AtomicU32,
    pub kick: AtomicBool,
}

impl Clock {
    pub fn now(&self) -> u64 {
        self.now.load(Ordering::Relaxed)
    }

    pub fn pc(&self) -> u32 {
        self.pc.load(Ordering::Relaxed)
    }
}

/// Memory as the DMA sees it, apart from the peripherals: the ROM, the
/// flash through the XIP, the SRAM.
pub trait Memory {
    /// Reads `buf.len()` bytes at `address`; `false` if nothing is there.
    fn read(&mut self, address: u32, buf: &mut [u8]) -> bool;
    /// Writes `data` at `address`; `false` if nothing writable is there.
    fn write(&mut self, address: u32, data: &[u8]) -> bool;
}

/// What an access to a peripheral may need of the machine.
pub struct Ctx<'a> {
    /// Virtual time, picoseconds.
    pub now: u64,
    /// The flash behind the SSI, which its commands read; `None` where the
    /// access cannot reach it (the DMA.s). Its programs and erases wait
    /// for [`xip::Xip::commit`].
    pub flash: Option<&'a [u8]>,
}

impl Ctx<'_> {
    pub fn at(now: u64) -> Ctx<'static> {
        Ctx { now, flash: None }
    }
}

/// Interrupt numbers (datasheet 2.3.2).
pub mod irq {
    pub const TIMER_0: u32 = 0;
    pub const USBCTRL: u32 = 5;
    pub const XIP: u32 = 6;
    pub const PIO0_0: u32 = 7;
    pub const PIO1_0: u32 = 9;
    pub const DMA_0: u32 = 11;
    pub const DMA_1: u32 = 12;
    pub const IO_BANK0: u32 = 13;
    pub const IO_QSPI: u32 = 14;
    pub const SIO_PROC0: u32 = 15;
    pub const CLOCKS: u32 = 17;
    pub const SPI0: u32 = 18;
    pub const UART0: u32 = 20;
    pub const ADC_FIFO: u32 = 22;
    pub const I2C0: u32 = 23;
}

pub const SYSINFO: u32 = 0x4000_0000;
pub const SYSCFG: u32 = 0x4000_4000;
pub const CLOCKS: u32 = 0x4000_8000;
pub const RESETS: u32 = 0x4000_C000;
pub const PSM: u32 = 0x4001_0000;
pub const IO_BANK0: u32 = 0x4001_4000;
pub const IO_QSPI: u32 = 0x4001_8000;
pub const PADS_BANK0: u32 = 0x4001_C000;
pub const PADS_QSPI: u32 = 0x4002_0000;
pub const XOSC: u32 = 0x4002_4000;
pub const PLL_SYS: u32 = 0x4002_8000;
pub const PLL_USB: u32 = 0x4002_C000;
pub const BUSCTRL: u32 = 0x4003_0000;
pub const UART0: u32 = 0x4003_4000;
pub const UART1: u32 = 0x4003_8000;
pub const SPI0: u32 = 0x4003_C000;
pub const SPI1: u32 = 0x4004_0000;
pub const I2C0: u32 = 0x4004_4000;
pub const I2C1: u32 = 0x4004_8000;
pub const ADC: u32 = 0x4004_C000;
pub const PWM: u32 = 0x4005_0000;
pub const TIMER: u32 = 0x4005_4000;
pub const WATCHDOG: u32 = 0x4005_8000;
pub const RTC: u32 = 0x4005_C000;
pub const ROSC: u32 = 0x4006_0000;
pub const VREG_AND_CHIP_RESET: u32 = 0x4006_4000;
pub const TBMAN: u32 = 0x4006_C000;
pub const DMA: u32 = 0x5000_0000;
pub const USBCTRL_DPRAM: u32 = 0x5010_0000;
pub const USBCTRL_REGS: u32 = 0x5011_0000;
pub const PIO0: u32 = 0x5020_0000;
pub const PIO1: u32 = 0x5030_0000;
pub const XIP_AUX: u32 = 0x5040_0000;
pub const XIP_CTRL: u32 = 0x1400_0000;
pub const XIP_SSI: u32 = 0x1800_0000;
pub const SIO: u32 = 0xD000_0000;

/// The blocks of 16 KB with the atomic aliases, by base.
const ALIASED: [u32; 33] = [
    SYSINFO,
    SYSCFG,
    CLOCKS,
    RESETS,
    PSM,
    IO_BANK0,
    IO_QSPI,
    PADS_BANK0,
    PADS_QSPI,
    XOSC,
    PLL_SYS,
    PLL_USB,
    BUSCTRL,
    UART0,
    UART1,
    SPI0,
    SPI1,
    I2C0,
    I2C1,
    ADC,
    PWM,
    TIMER,
    WATCHDOG,
    RTC,
    ROSC,
    VREG_AND_CHIP_RESET,
    TBMAN,
    DMA,
    USBCTRL_REGS,
    PIO0,
    PIO1,
    XIP_CTRL,
    XIP_SSI,
];

/// RESETS bits (datasheet 2.14.3).
pub mod reset_bit {
    pub const ADC: u32 = 1 << 0;
    pub const BUSCTRL: u32 = 1 << 1;
    pub const DMA: u32 = 1 << 2;
    pub const I2C0: u32 = 1 << 3;
    pub const I2C1: u32 = 1 << 4;
    pub const IO_BANK0: u32 = 1 << 5;
    pub const IO_QSPI: u32 = 1 << 6;
    pub const PADS_BANK0: u32 = 1 << 8;
    pub const PADS_QSPI: u32 = 1 << 9;
    pub const PIO0: u32 = 1 << 10;
    pub const PIO1: u32 = 1 << 11;
    pub const PLL_SYS: u32 = 1 << 12;
    pub const PLL_USB: u32 = 1 << 13;
    pub const PWM: u32 = 1 << 14;
    pub const RTC: u32 = 1 << 15;
    pub const SPI0: u32 = 1 << 16;
    pub const SPI1: u32 = 1 << 17;
    pub const SYSCFG: u32 = 1 << 18;
    pub const SYSINFO: u32 = 1 << 19;
    pub const TBMAN: u32 = 1 << 20;
    pub const TIMER: u32 = 1 << 21;
    pub const UART0: u32 = 1 << 22;
    pub const UART1: u32 = 1 << 23;
    pub const USBCTRL: u32 = 1 << 24;
    pub const ALL: u32 = 0x01FF_FFFF;
}

/// SYSINFO.CHIP_ID of an RP2040 B2: revision 2, part 2, manufacturer 0x927.
const CHIP_ID: u32 = 0x2000_2927;
/// SYSINFO.PLATFORM and TBMAN.PLATFORM: ASIC.
const PLATFORM_ASIC: u32 = 1 << 1;

/// Why the chip was reset, for the machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResetCause {
    /// The watchdog's timer ran out, or its CTRL.TRIGGER was written.
    Watchdog,
}

pub struct Peripherals {
    pub clock: Arc<Clock>,
    pub resets: Resets,
    pub clocks: Clocks,
    pub watchdog: Watchdog,
    pub timer: Timer,
    pub sio: Sio,
    pub io: Io,
    pub xip: Xip,
    pub uart: [Uart; 2],
    pub i2c: [I2c; 2],
    pub spi: [Spi; 2],
    pub adc: Adc,
    pub dma: Dma,
    pub pio: [Pio; 2],
    pub usb: Usb,
    /// VREG_AND_CHIP_RESET.CHIP_RESET: what reset the chip last.
    chip_reset: u32,
    /// The blocks not modelled, by base.
    other: BTreeMap<u32, RegFile>,
    /// Reported once each: accesses to registers not modelled, and the
    /// peripherals' notes.
    pub log: Vec<String>,
    reset_request: Option<ResetCause>,
}

/// VREG_AND_CHIP_RESET.CHIP_RESET.HAD_POR.
const HAD_POR: u32 = 1 << 8;

fn other_blocks() -> BTreeMap<u32, RegFile> {
    [
        (
            SYSINFO,
            RegFile::with(&[(0x00, CHIP_ID), (0x04, PLATFORM_ASIC), (0x40, 0xE0C5_6EEE)]),
        ),
        (SYSCFG, RegFile::with(&[(0x18, 0)])),
        (PSM, RegFile::with(&[(0x0C, 0x0001_FFFF)])),
        (BUSCTRL, RegFile::default()),
        (PWM, RegFile::default()),
        (RTC, RegFile::default()),
        (
            VREG_AND_CHIP_RESET,
            RegFile::with(&[(0x00, 0xB1), (0x04, 0x91)]),
        ),
        (TBMAN, RegFile::with(&[(0x00, 0x5)])),
        (XIP_AUX, RegFile::default()),
    ]
    .into_iter()
    .collect()
}

impl Peripherals {
    pub fn new(clock: Arc<Clock>, flash_size: usize, seed: u64) -> Self {
        Self {
            clock,
            resets: Resets::default(),
            clocks: Clocks::new(seed),
            watchdog: Watchdog::default(),
            timer: Timer::default(),
            sio: Sio::default(),
            io: Io::default(),
            xip: Xip::new(flash_size),
            uart: [Uart::default(), Uart::default()],
            i2c: [I2c::default(), I2c::default()],
            spi: [Spi::default(), Spi::default()],
            adc: Adc::default(),
            dma: Dma::default(),
            pio: [Pio::default(), Pio::default()],
            usb: Usb::default(),
            chip_reset: HAD_POR,
            other: other_blocks(),
            log: Vec::new(),
            reset_request: None,
        }
    }

    /// The frequencies of the clocks, Hz.
    pub fn freqs(&self) -> Freqs {
        self.clocks.freqs()
    }

    /// A chip reset that keeps the watchdog's scratch registers and reason,
    /// and the board's side (pins driven, devices on the buses, the flash).
    pub fn reset(&mut self, cause: ResetCause) {
        let now = self.clock.now();
        self.resets = Resets::default();
        self.clocks.reset();
        self.watchdog.chip_reset(cause);
        self.timer = Timer::default();
        self.sio.reset();
        self.io.reset();
        self.xip.reset();
        for uart in &mut self.uart {
            uart.reset();
        }
        for i2c in &mut self.i2c {
            i2c.reset();
        }
        self.adc.reset();
        self.dma = Dma::default();
        for pio in &mut self.pio {
            pio.reset();
        }
        self.usb.reset(now);
        self.chip_reset = 0;
        self.other = other_blocks();
        self.reset_request = None;
    }

    /// A power-on reset: also the watchdog's scratch registers.
    pub fn power_on_reset(&mut self) {
        self.reset(ResetCause::Watchdog);
        self.watchdog = Watchdog::default();
        self.chip_reset = HAD_POR;
    }

    /// The reset a peripheral asked for, taken.
    pub fn take_reset(&mut self) -> Option<ResetCause> {
        self.reset_request.take()
    }

    /// Puts the blocks of `bits` into reset, which returns their registers
    /// to their reset values.
    fn reset_blocks(&mut self, bits: u32) {
        let now = self.clock.now();
        if bits & reset_bit::ADC != 0 {
            self.adc.reset();
        }
        if bits & reset_bit::DMA != 0 {
            self.dma = Dma::default();
        }
        if bits & reset_bit::I2C0 != 0 {
            self.i2c[0].reset();
        }
        if bits & reset_bit::I2C1 != 0 {
            self.i2c[1].reset();
        }
        if bits & reset_bit::SPI0 != 0 {
            self.spi[0].reset();
        }
        if bits & reset_bit::SPI1 != 0 {
            self.spi[1].reset();
        }
        if bits & reset_bit::IO_BANK0 != 0 {
            self.io.reset_bank0();
        }
        if bits & reset_bit::IO_QSPI != 0 {
            self.io.reset_qspi();
        }
        if bits & reset_bit::PADS_BANK0 != 0 {
            self.io.reset_pads_bank0();
        }
        if bits & reset_bit::PADS_QSPI != 0 {
            self.io.reset_pads_qspi();
        }
        if bits & reset_bit::PIO0 != 0 {
            self.pio[0].reset();
        }
        if bits & reset_bit::PIO1 != 0 {
            self.pio[1].reset();
        }
        if bits & reset_bit::PLL_SYS != 0 {
            self.clocks.pll_sys.reset();
        }
        if bits & reset_bit::PLL_USB != 0 {
            self.clocks.pll_usb.reset();
        }
        if bits & reset_bit::TIMER != 0 {
            self.timer = Timer::default();
        }
        if bits & reset_bit::UART0 != 0 {
            self.uart[0].reset();
        }
        if bits & reset_bit::UART1 != 0 {
            self.uart[1].reset();
        }
        if bits & reset_bit::USBCTRL != 0 {
            self.usb.reset(now);
        }
        for (bit, base) in [
            (reset_bit::BUSCTRL, BUSCTRL),
            (reset_bit::PWM, PWM),
            (reset_bit::RTC, RTC),
        ] {
            if bits & bit != 0 {
                self.other.insert(base, RegFile::default());
            }
        }
    }

    /// The base of the peripheral `address` falls in, its alias (0 plain,
    /// 1 XOR, 2 set, 3 clear) and the offset of the register.
    fn decode(address: u32) -> Option<(u32, u32, u32)> {
        if (SIO..SIO + 0x180).contains(&address) {
            return Some((SIO, 0, address - SIO));
        }
        if (USBCTRL_DPRAM..USBCTRL_DPRAM + 0x1000).contains(&address) {
            return Some((USBCTRL_DPRAM, 0, address - USBCTRL_DPRAM));
        }
        let base = address & !0x3FFF;
        if ALIASED.contains(&base) {
            return Some((base, (address >> 12) & 3, address & 0xFFF));
        }
        None
    }

    /// A read of `size` bytes at `address`; `None` where nothing is mapped.
    pub fn read(&mut self, address: u32, size: u32, ctx: &mut Ctx) -> Option<u32> {
        let (base, _, offset) = Self::decode(address)?;
        let word = self.read_reg(base, offset & !3, ctx);
        let shift = 8 * (offset & 3);
        Some(match size {
            4 => word,
            _ => (word >> shift) & ((1u64 << (8 * size)) - 1) as u32,
        })
    }

    /// A write of `size` bytes at `address`; `false` where nothing is mapped.
    pub fn write(&mut self, address: u32, size: u32, value: u32, ctx: &mut Ctx) -> bool {
        let Some((base, alias, offset)) = Self::decode(address) else {
            return false;
        };
        if base == USBCTRL_DPRAM {
            // memory: only the bytes written
            self.usb.dpram_write(offset, size, value, ctx.now);
            self.clock.kick.store(true, Ordering::Relaxed);
            return true;
        }
        // narrow writes reach the whole register, replicated
        let value = match size {
            1 => (value & 0xFF) * 0x0101_0101,
            2 => (value & 0xFFFF) * 0x0001_0001,
            _ => value,
        };
        let offset = offset & !3;
        let value = match alias {
            0 => value,
            alias => {
                let old = self.peek_reg(base, offset);
                match alias {
                    1 => old ^ value,
                    2 => old | value,
                    _ => old & !value,
                }
            }
        };
        self.write_reg(base, offset, value, ctx);
        self.clock.kick.store(true, Ordering::Relaxed);
        true
    }

    /// The register at `offset` of the block at `base`, without side effects
    /// (for the atomic aliases).
    fn peek_reg(&self, base: u32, offset: u32) -> u32 {
        match base {
            RESETS => self.resets.read(offset),
            CLOCKS | XOSC | ROSC | PLL_SYS | PLL_USB => self.clocks.peek(base, offset),
            WATCHDOG => self.watchdog.peek(offset, self.clock.now()),
            TIMER => self.timer.peek(offset),
            IO_BANK0 | IO_QSPI | PADS_BANK0 | PADS_QSPI => self.io.peek(base, offset),
            XIP_CTRL | XIP_SSI => self.xip.peek(base, offset),
            UART0 => self.uart[0].peek(offset),
            UART1 => self.uart[1].peek(offset),
            I2C0 => self.i2c[0].peek(offset),
            I2C1 => self.i2c[1].peek(offset),
            SPI0 => self.spi[0].peek(offset),
            SPI1 => self.spi[1].peek(offset),
            ADC => self.adc.peek(offset),
            DMA => self.dma.peek(offset),
            PIO0 => self.pio[0].peek(offset),
            PIO1 => self.pio[1].peek(offset),
            USBCTRL_REGS => self.usb.peek(offset),
            VREG_AND_CHIP_RESET if offset == 0x08 => self.chip_reset,
            _ => self.other.get(&base).map_or(0, |r| r.get(offset)),
        }
    }

    fn read_reg(&mut self, base: u32, offset: u32, ctx: &mut Ctx) -> u32 {
        let freqs = self.freqs();
        match base {
            SIO => {
                let pins = self.io.levels(&self.sio, &self.pio);
                let hi = self.io.qspi_levels();
                self.sio.read(offset, pins, hi)
            }
            USBCTRL_DPRAM => self.usb.dpram_read(offset),
            UART0 => self.uart[0].read(offset, ctx.now, &freqs),
            UART1 => self.uart[1].read(offset, ctx.now, &freqs),
            I2C0 => self.i2c[0].read(offset, ctx.now, &freqs),
            I2C1 => self.i2c[1].read(offset, ctx.now, &freqs),
            SPI0 | SPI1 => {
                let pins = self.io.levels(&self.sio, &self.pio);
                self.spi[usize::from(base == SPI1)].read(offset, ctx.now, &freqs, pins)
            }
            XIP_CTRL | XIP_SSI => self.xip.read(base, offset, ctx, &freqs, &self.io),
            ADC => self.adc.read(offset, ctx.now, &freqs),
            PIO0 | PIO1 => {
                let i = usize::from(base == PIO1);
                self.pio[i].inputs = self.io.levels(&self.sio, &self.pio);
                let value = self.pio[i].read(offset, ctx.now, &freqs);
                self.io.outputs_changed(ctx.now, &self.sio, &mut self.pio);
                value
            }
            TIMER => self.timer.read(offset, ctx.now, &self.watchdog, &freqs),
            CLOCKS | XOSC | ROSC | PLL_SYS | PLL_USB => self.clocks.read(base, offset),
            IO_BANK0 | IO_QSPI | PADS_BANK0 | PADS_QSPI => {
                self.io.read(base, offset, &self.sio, &self.pio)
            }
            _ => {
                let value = self.peek_reg(base, offset);
                self.note_other(base, offset);
                value
            }
        }
    }

    fn write_reg(&mut self, base: u32, offset: u32, value: u32, ctx: &mut Ctx) {
        let freqs = self.freqs();
        match base {
            SIO => self.sio.write(offset, value),
            RESETS => {
                let asserted = self.resets.write(offset, value);
                if asserted != 0 {
                    self.reset_blocks(asserted);
                }
            }
            CLOCKS | XOSC | ROSC | PLL_SYS | PLL_USB => {
                // the timer's ticks and the peripherals' clocks change with them
                self.timer.sync(ctx.now, &self.watchdog, &freqs);
                self.clocks.write(base, offset, value);
            }
            WATCHDOG => {
                self.timer.sync(ctx.now, &self.watchdog, &freqs);
                if self.watchdog.write(offset, value, ctx.now, &freqs) {
                    self.reset_request = Some(ResetCause::Watchdog);
                }
            }
            TIMER => self
                .timer
                .write(offset, value, ctx.now, &self.watchdog, &freqs),
            IO_BANK0 | IO_QSPI | PADS_BANK0 | PADS_QSPI => {
                self.io
                    .write(base, offset, value, ctx.now, &self.sio, &self.pio);
                // SS forced or released: the flash sees its chip select change
                self.xip.sync_cs(&self.io);
            }
            XIP_CTRL | XIP_SSI => self.xip.write(base, offset, value, ctx, &freqs, &self.io),
            UART0 => self.uart[0].write(offset, value, ctx.now, &freqs),
            UART1 => self.uart[1].write(offset, value, ctx.now, &freqs),
            I2C0 => self.i2c[0].write(offset, value, ctx.now, &freqs),
            I2C1 => self.i2c[1].write(offset, value, ctx.now, &freqs),
            SPI0 | SPI1 => {
                let pins = self.io.levels(&self.sio, &self.pio);
                self.spi[usize::from(base == SPI1)].write(offset, value, ctx.now, &freqs, pins);
            }
            ADC => self.adc.write(offset, value, ctx.now, &freqs),
            DMA => self.dma.write(offset, value),
            PIO0 | PIO1 => {
                let i = usize::from(base == PIO1);
                self.pio[i].inputs = self.io.levels(&self.sio, &self.pio);
                self.pio[i].write(offset, value, ctx.now, &freqs);
                self.io.outputs_changed(ctx.now, &self.sio, &mut self.pio);
            }
            USBCTRL_REGS => self.usb.write(offset, value, ctx.now),
            VREG_AND_CHIP_RESET if offset == 0x08 => {}
            _ => {
                self.note_other(base, offset);
                if let Some(regs) = self.other.get_mut(&base) {
                    regs.set(offset, value);
                }
            }
        }
        if base == SIO {
            // the outputs of the SIO's GPIO may have changed
            self.io.outputs_changed(ctx.now, &self.sio, &mut self.pio);
        }
    }

    fn note_other(&mut self, base: u32, offset: u32) {
        if let Some(regs) = self.other.get_mut(&base)
            && regs.first(offset)
            && !matches!(base, SYSINFO | SYSCFG | PSM | TBMAN | VREG_AND_CHIP_RESET)
        {
            let pc = self.clock.pc();
            self.log.push(format!(
                "first access to {:#010x} (not modelled) at {pc:#010x}",
                base + offset
            ));
        }
    }

    /// Advances the peripherals to `now`: their transfers, the DMA (through
    /// `mem`), the USB host; returns the time of the next thing to happen.
    pub fn update(&mut self, now: u64, mem: &mut dyn Memory) -> Option<u64> {
        let freqs = self.freqs();
        let mut next: Option<u64> = None;
        let mut at = |t: Option<u64>| {
            if let Some(t) = t {
                next = Some(next.map_or(t, |n| n.min(t)));
            }
        };
        at(self.timer.update(now, &self.watchdog, &freqs));
        let (wd, reset) = self.watchdog.update(now, &freqs);
        at(wd);
        if reset {
            self.reset_request = Some(ResetCause::Watchdog);
        }
        for uart in &mut self.uart {
            at(uart.update(now, &freqs));
        }
        for i2c in &mut self.i2c {
            at(i2c.update(now, &freqs));
        }
        at(self.adc.update(now, &freqs));
        let levels = self.io.levels(&self.sio, &self.pio);
        for spi in &mut self.spi {
            at(spi.update(now, &freqs, levels));
        }
        for pio in &mut self.pio {
            pio.inputs = levels;
            at(pio.update(now, &freqs));
        }
        at(self.usb.update(now));
        // the DMA moves what the peripherals ask for; then they move on
        if self.dma.busy() {
            self.run_dma(now, mem);
            for pio in &mut self.pio {
                at(pio.update(now, &freqs));
            }
            if self.dma.busy() {
                // paced by a peripheral, or the timers: look again soon
                at(Some(now + 1_000_000));
            }
        }
        self.io.outputs_changed(now, &self.sio, &mut self.pio);
        for i in 0..2 {
            let notes = self.pio[i].take_notes();
            self.log
                .extend(notes.into_iter().map(|n| format!("PIO{i}: {n}")));
        }
        let notes = self.usb.take_notes();
        self.log.extend(notes);
        next
    }

    /// Runs the DMA's channels as far as their data requests allow.
    fn run_dma(&mut self, now: u64, mem: &mut dyn Memory) {
        // the transfers of a channel, word by word, so that a paced one
        // stops when its peripheral does
        for _ in 0..4096 {
            let dreqs: Vec<bool> = (0..64).map(|t| self.dreq(t)).collect();
            let Some((ch, read, write, size)) = self.dma.next_transfer(|treq| dreqs[treq as usize])
            else {
                break;
            };
            let mut ctx = Ctx::at(now);
            let value = self.dma_read(read, size, mem, &mut ctx);
            let value = self.dma.through(ch, value);
            let ok = self.dma_write(write, size, value, mem, &mut ctx);
            self.dma.transferred(ch, ok);
        }
    }

    fn dma_read(&mut self, address: u32, size: u32, mem: &mut dyn Memory, ctx: &mut Ctx) -> u32 {
        if Self::decode(address).is_some() {
            return self.read(address, size, ctx).unwrap_or(0);
        }
        let mut buf = [0u8; 4];
        if !mem.read(address, &mut buf[..size as usize]) {
            self.log
                .push(format!("DMA read from {address:#010x}: nothing there"));
        }
        u32::from_le_bytes(buf)
    }

    fn dma_write(
        &mut self,
        address: u32,
        size: u32,
        value: u32,
        mem: &mut dyn Memory,
        ctx: &mut Ctx,
    ) -> bool {
        if Self::decode(address).is_some() {
            return self.write(address, size, value, ctx);
        }
        let ok = mem.write(address, &value.to_le_bytes()[..size as usize]);
        if !ok {
            self.log
                .push(format!("DMA write to {address:#010x}: nothing there"));
        }
        ok
    }

    /// Whether the data request `treq` is asserted.
    fn dreq(&self, treq: u32) -> bool {
        match treq {
            0..=3 => self.pio[0].tx_dreq(treq as usize),
            4..=7 => self.pio[0].rx_dreq(treq as usize - 4),
            8..=11 => self.pio[1].tx_dreq(treq as usize - 8),
            12..=15 => self.pio[1].rx_dreq(treq as usize - 12),
            20 => self.uart[0].tx_dreq(),
            21 => self.uart[0].rx_dreq(),
            22 => self.uart[1].tx_dreq(),
            23 => self.uart[1].rx_dreq(),
            16 => self.spi[0].tx_dreq(),
            17 => self.spi[0].rx_dreq(),
            18 => self.spi[1].tx_dreq(),
            19 => self.spi[1].rx_dreq(),
            36 => self.adc.dreq(),
            0x3F => true,
            _ => false,
        }
    }

    /// The interrupt lines that are high, as a mask by IRQ number.
    pub fn irq_lines(&self) -> u32 {
        let mut lines = self.timer.irq_lines();
        if self.usb.irq() {
            lines |= 1 << irq::USBCTRL;
        }
        for (i, pio) in self.pio.iter().enumerate() {
            let [l0, l1] = pio.irq();
            lines |= u32::from(l0) << (irq::PIO0_0 + 2 * i as u32);
            lines |= u32::from(l1) << (irq::PIO0_0 + 1 + 2 * i as u32);
        }
        let [d0, d1] = self.dma.irq();
        lines |= u32::from(d0) << irq::DMA_0;
        lines |= u32::from(d1) << irq::DMA_1;
        if self.io.irq_bank0() {
            lines |= 1 << irq::IO_BANK0;
        }
        if self.sio.irq() {
            lines |= 1 << irq::SIO_PROC0;
        }
        for i in 0..2 {
            if self.uart[i].irq() {
                lines |= 1 << (irq::UART0 + i as u32);
            }
            if self.i2c[i].irq() {
                lines |= 1 << (irq::I2C0 + i as u32);
            }
            if self.spi[i].irq() {
                lines |= 1 << (irq::SPI0 + i as u32);
            }
        }
        if self.adc.irq() {
            lines |= 1 << irq::ADC_FIFO;
        }
        lines
    }
}
