//! The chip: core 0, a Cortex-M0+, on the bus, booted by the boot ROM from
//! the flash, run in virtual time.
//!
//! Time advances by one cycle of clk_sys per instruction (6.5 MHz from the
//! ring oscillator at power-on, what the firmware sets after). While the
//! core sleeps (WFI, WFE), time jumps to the next peripheral event or
//! SysTick interrupt, or to the end of the run, and SysTick counts the
//! cycles skipped. The peripherals are serviced between slices of
//! instructions, and after any instruction that wrote one of their
//! registers: they advance, the DMA moves its data, the USB host does its
//! transactions, and their interrupt lines are raised (as levels: an
//! interrupt is pended while its line is high and it is neither pending nor
//! active).
//!
//! The watchdog resets the chip (the core and the peripherals; the SRAM,
//! the flash, the watchdog's scratch registers stay); the core's
//! SYSRESETREQ resets the core alone, which runs the boot ROM again.
//!
//! Core 1 is not run (see [`crate::devices::sio`]).
//!
//! With [`Rp2040::set_fast`], the instructions run in rax's fast loop where
//! it can: the same instructions in the same virtual time. The memory
//! changed behind the core's stores (the DMA, the flash's programs and
//! erases, the board) is reported to the core's cache of decoded code.

mod bus;

use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex, MutexGuard};

use goblin::elf::{Elf, program_header::PT_LOAD};
use rax::isa::arm::common::cpu::{ArmCpu, CpuExit};
use rax::isa::arm::common::memory::ArmMemory;
use rax::isa::arm::cortex_m::{CortexMCpu, CortexMVariant};

use bus::{Bus, Written};
pub use bus::{ROM_SIZE, SRAM_BASE, SRAM_SIZE, XIP_BASE, XIP_SRAM};

use crate::devices::clocks::Freqs;
use crate::devices::{Clock, Memory, Peripherals, ResetCause};

/// Instructions between two looks at the peripherals.
const SLICE: u32 = 256;

pub struct Config {
    /// The boot ROM, 16 KB ([`crate::rom_image`]).
    pub rom: Vec<u8>,
    /// The flash's size, bytes.
    pub flash_size: usize,
    /// Seed of the ring oscillator's random bits.
    pub seed: u64,
    /// Images loaded before the ELF: (address, bytes) in the flash (through
    /// its XIP address) or the SRAM.
    pub images: Vec<(u32, Vec<u8>)>,
}

impl Config {
    pub fn new(rom: Vec<u8>) -> Self {
        Self {
            rom,
            flash_size: 2 << 20,
            seed: 1,
            images: Vec::new(),
        }
    }
}

/// Why a run stopped early.
#[derive(Debug, Clone)]
pub enum Event {
    /// A BKPT instruction, with its immediate.
    Breakpoint { pc: u32, imm: u32 },
    /// An instruction the core reports instead of taking a fault: undefined
    /// or unimplemented, a bus error, a lockup.
    Fault { pc: u32, message: String },
}

pub struct Rp2040 {
    cpu: CortexMCpu,
    periph: Arc<Mutex<Peripherals>>,
    clock: Arc<Clock>,
    /// Picoseconds.
    now: u64,
    next_event: Option<u64>,
    /// One cycle of clk_sys, picoseconds.
    cycle: u64,
    pub instructions: u64,
    /// Time spent asleep, picoseconds.
    pub asleep: u64,
    /// The resets since power-on.
    pub resets: Vec<&'static str>,
    /// Run in rax's fast loop.
    fast: bool,
    /// The bus's reports of the memory it changed behind the core's stores.
    written: Written,
    flash_size: usize,
}

impl Rp2040 {
    /// The chip with the images of `cfg` and `elf` loaded (its loadable
    /// segments, at their physical addresses), powered on.
    pub fn new(cfg: Config, elf: &[u8]) -> Result<Self, String> {
        if cfg.rom.len() > ROM_SIZE {
            return Err(format!(
                "a boot ROM of {} bytes: 16 KB at most",
                cfg.rom.len()
            ));
        }
        let clock = Arc::new(Clock::default());
        let periph = Arc::new(Mutex::new(Peripherals::new(
            clock.clone(),
            cfg.flash_size,
            cfg.seed,
        )));
        let mut bus = Bus::new(periph.clone(), clock.clone(), cfg.rom, cfg.flash_size);
        for (address, bytes) in &cfg.images {
            if !bus.load(*address, bytes) {
                return Err(format!(
                    "image of {} bytes at {address:#010x} outside the memories",
                    bytes.len()
                ));
            }
        }
        let image = Elf::parse(elf).map_err(|e| format!("ELF: {e}"))?;
        for ph in image
            .program_headers
            .iter()
            .filter(|ph| ph.p_type == PT_LOAD)
        {
            if ph.p_filesz == 0 {
                continue;
            }
            let start = ph.p_offset as usize;
            let bytes = elf
                .get(start..start + ph.p_filesz as usize)
                .ok_or("ELF: segment beyond the file")?;
            if !bus.load(ph.p_paddr as u32, bytes) {
                return Err(format!(
                    "ELF: segment of {} bytes at {:#010x} outside the memories",
                    bytes.len(),
                    ph.p_paddr
                ));
            }
        }
        let written = bus.written.clone();
        let mut cpu = CortexMCpu::new(CortexMVariant::CortexM0Plus, Box::new(bus));
        cpu.map_private_peripheral_bus(true);
        cpu.set_initial_vtor(0);
        let mut machine = Self {
            cpu,
            periph,
            clock,
            now: 0,
            next_event: None,
            cycle: 0,
            instructions: 0,
            asleep: 0,
            resets: Vec::new(),
            fast: false,
            written,
            flash_size: cfg.flash_size,
        };
        machine.cpu.reset();
        machine.service();
        Ok(machine)
    }

    /// A chip reset by the watchdog.
    fn reset_chip(&mut self, cause: ResetCause) {
        self.periph().reset(cause);
        self.cpu.reset();
        self.resets.push("watchdog");
        self.service();
    }

    /// The supply comes back after going away: a power-on reset. The SRAM is
    /// lost (it reads zero), so are the watchdog's scratch registers; the
    /// flash stays, and so does the board's side (pins driven, devices on
    /// the buses).
    pub fn power_on(&mut self) {
        let sram = vec![0u8; SRAM_SIZE];
        let _ = self.cpu.memory_mut().write(u64::from(SRAM_BASE), &sram);
        self.cpu.note_write(SRAM_BASE, SRAM_SIZE as u32);
        self.periph().power_on_reset();
        self.cpu.reset();
        self.resets.push("power on");
        self.service();
    }

    pub fn periph(&self) -> MutexGuard<'_, Peripherals> {
        self.periph.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// The peripherals, shared: for a board part that reaches them while
    /// the chip does not run (another host's bus driving the USB device).
    pub fn periph_handle(&self) -> Arc<Mutex<Peripherals>> {
        self.periph.clone()
    }

    pub fn cpu(&self) -> &CortexMCpu {
        &self.cpu
    }

    /// Virtual time, picoseconds.
    pub fn now(&self) -> u64 {
        self.now
    }

    pub fn pc(&self) -> u32 {
        self.cpu.get_pc() as u32
    }

    /// R0-R12, SP, LR, PC.
    pub fn registers(&self) -> [u32; 16] {
        let mut regs = [0; 16];
        for (i, r) in regs.iter_mut().enumerate().take(13) {
            *r = self.cpu.get_gpr(i as u8) as u32;
        }
        regs[13] = self.cpu.get_sp() as u32;
        regs[14] = self.cpu.get_lr() as u32;
        regs[15] = self.pc();
        regs
    }

    /// `len` bytes of memory at `address` (the memories, not the
    /// peripherals).
    pub fn read_bytes(&self, address: u32, len: usize) -> Option<Vec<u8>> {
        let mut buf = vec![0; len];
        self.cpu
            .memory()
            .read_plain(u64::from(address), &mut buf)
            .then_some(buf)
    }

    pub fn read_u32(&self, address: u32) -> Option<u32> {
        let bytes = self.read_bytes(address, 4)?;
        Some(u32::from_le_bytes(bytes.try_into().ok()?))
    }

    /// Writes a word of SRAM.
    pub fn write_u32(&mut self, address: u32, value: u32) -> bool {
        let ok = self
            .cpu
            .memory_mut()
            .write_plain(u64::from(address), &value.to_le_bytes());
        if ok {
            self.cpu.note_write(address, 4);
        }
        ok
    }

    /// Runs the core's instructions in rax's fast loop where it can (off by
    /// default): the same instructions in the same virtual time, faster.
    pub fn set_fast(&mut self, on: bool) {
        self.fast = on;
    }

    /// The flash, as the firmware left it.
    pub fn flash(&self) -> Vec<u8> {
        self.read_bytes(XIP_BASE, self.flash_size)
            .unwrap_or_default()
    }

    /// Runs for `duration` picoseconds of virtual time, or until an event.
    pub fn run_for(&mut self, duration: u64) -> Option<Event> {
        let end = self.now.saturating_add(duration);
        // the board may have given the peripherals work between two runs (a
        // character arriving on a UART, a pin's level): their next event
        // first
        self.service();
        while self.now < end {
            let target = self.next_event.map_or(end, |t| t.clamp(self.now + 1, end));
            let mut slice = 0;
            while self.now < target && slice < SLICE {
                if self.fast {
                    let ran = self.run_fast(target, SLICE - slice);
                    if ran > 0 {
                        slice += ran as u32;
                        continue;
                    }
                }
                let pc = self.pc();
                self.clock.pc.store(pc, Ordering::Relaxed);
                match self.cpu.step() {
                    Ok(CpuExit::Wfi | CpuExit::Wfe) => {
                        self.sleep(target);
                        break;
                    }
                    Ok(CpuExit::Breakpoint(imm)) => return Some(Event::Breakpoint { pc, imm }),
                    Ok(_) => {}
                    Err(e) => {
                        return Some(Event::Fault {
                            pc,
                            message: e.to_string(),
                        });
                    }
                }
                self.now += self.cycle;
                self.instructions += 1;
                slice += 1;
                self.clock.now.store(self.now, Ordering::Relaxed);
                if self.clock.kick.load(Ordering::Relaxed) {
                    break;
                }
            }
            self.clock.kick.store(false, Ordering::Relaxed);
            self.clock.now.store(self.now, Ordering::Relaxed);
            if self.cpu.scb_mut().take_reset_request() {
                // SYSRESETREQ: the core alone
                self.cpu.reset();
                self.resets.push("SYSRESETREQ");
                continue;
            }
            self.service();
            let reset = self.periph().take_reset();
            if let Some(cause) = reset {
                self.reset_chip(cause);
                continue;
            }
        }
        None
    }

    /// Runs in the core's fast loop up to `target`, at most `room`
    /// instructions (one cycle each); how many ran.
    fn run_fast(&mut self, target: u64, room: u32) -> u64 {
        self.take_bus_writes();
        let budget = (target - self.now)
            .div_ceil(self.cycle)
            .min(u64::from(room));
        let ran = self.cpu.run_fast(budget);
        self.now += ran * self.cycle;
        self.instructions += ran;
        self.clock.now.store(self.now, Ordering::Relaxed);
        ran
    }

    /// Passes the bus's reports of the memory it changed to the core.
    fn take_bus_writes(&mut self) {
        let written = std::mem::take(&mut *self.written.lock().unwrap_or_else(|e| e.into_inner()));
        for (address, len) in written {
            self.cpu.note_write(address, len);
        }
    }

    /// Sleeps until `target`, or SysTick's next interrupt before it.
    fn sleep(&mut self, target: u64) {
        let systick = self.cpu.systick();
        let mut wake = target.max(self.now + self.cycle);
        if systick.is_enabled()
            && systick.is_interrupt_enabled()
            && let Some(cycles) = systick.cycles_until_tick()
        {
            wake = wake.min(self.now + cycles.max(1) * self.cycle);
        }
        let cycles = (wake - self.now) / self.cycle;
        if cycles > 0 {
            self.cpu.systick_mut().tick(cycles);
        }
        self.asleep += wake - self.now;
        self.now = wake;
    }

    /// Advances the peripherals, runs the DMA and the USB host, raises the
    /// interrupts.
    fn service(&mut self) {
        let periph = self.periph.clone();
        let (lines, written, freqs) = {
            let mut p = periph.lock().unwrap_or_else(|e| e.into_inner());
            let mut dma = DmaMemory {
                memory: self.cpu.memory_mut(),
                written: Vec::new(),
            };
            self.next_event = p.update(self.now, &mut dma);
            (p.irq_lines(), dma.written, p.freqs())
        };
        for (address, len) in written {
            self.cpu.note_write(address, len);
        }
        self.take_bus_writes();
        self.cycle = Freqs::period(freqs.sys).max(1);
        let nvic = self.cpu.nvic_mut();
        for irq in 0..32 {
            if lines & (1 << irq) != 0 && !nvic.is_pending(irq) && !nvic.is_active(irq) {
                nvic.set_pending(irq);
            }
        }
    }

    /// The bytes waiting in RTT up buffer `channel` of the control block at
    /// `control_block`, which are then consumed.
    pub fn rtt_read(&mut self, control_block: u32, channel: u32) -> Vec<u8> {
        // Control block: id[16], max_up, max_down, then up buffers of 24
        // bytes: name, buffer, size, write offset, read offset, flags.
        let Some(max_up) = self.read_u32(control_block + 16) else {
            return Vec::new();
        };
        if channel >= max_up {
            return Vec::new();
        }
        let desc = control_block + 24 + 24 * channel;
        let field = |m: &Self, i: u32| m.read_u32(desc + 4 * i).unwrap_or(0);
        let (buf, size, wr, rd) = (
            field(self, 1),
            field(self, 2),
            field(self, 3),
            field(self, 4),
        );
        if size == 0 || wr >= size || rd >= size || wr == rd {
            return Vec::new();
        }
        let out = if wr > rd {
            self.read_bytes(buf + rd, (wr - rd) as usize)
                .unwrap_or_default()
        } else {
            let mut out = self
                .read_bytes(buf + rd, (size - rd) as usize)
                .unwrap_or_default();
            out.extend(self.read_bytes(buf, wr as usize).unwrap_or_default());
            out
        };
        self.write_u32(desc + 16, wr);
        out
    }
}

/// The DMA's view of the memories: plain accesses only (the peripherals are
/// reached by [`Peripherals`] itself).
struct DmaMemory<'a> {
    memory: &'a mut dyn ArmMemory,
    /// What it wrote: address, length.
    written: Vec<(u32, u32)>,
}

impl Memory for DmaMemory<'_> {
    fn read(&mut self, address: u32, buf: &mut [u8]) -> bool {
        self.memory.read_plain(u64::from(address), buf)
    }

    fn write(&mut self, address: u32, data: &[u8]) -> bool {
        let ok = self.memory.write_plain(u64::from(address), data);
        if ok {
            self.written.push((address, data.len() as u32));
        }
        ok
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An ELF with no segment: the program comes as the boot ROM.
    fn empty_elf() -> Vec<u8> {
        let mut elf = vec![0u8; 52];
        elf[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
        elf[16..18].copy_from_slice(&2u16.to_le_bytes()); // ET_EXEC
        elf[18..20].copy_from_slice(&40u16.to_le_bytes()); // EM_ARM
        elf[20..24].copy_from_slice(&1u32.to_le_bytes());
        elf[40..42].copy_from_slice(&52u16.to_le_bytes());
        elf[42..44].copy_from_slice(&32u16.to_le_bytes());
        elf[46..48].copy_from_slice(&40u16.to_le_bytes());
        elf
    }

    /// Code in SRAM: `movs r0, #imm; bx lr`.
    fn returns(imm: u32) -> u32 {
        0x4770_2000 | imm
    }

    const FUNCTION: u32 = SRAM_BASE + 0x1000;

    /// In the ROM: SysTick every 1000 cycles, its interrupts counted in r7;
    /// then, over and over, a call to a function in SRAM, which the program
    /// rewrites after each call to return 5 or 9 in turn, summed in r5.
    fn chip() -> Rp2040 {
        let main: [u16; 18] = [
            0x4808, // ldr r0, =0xE000E010
            0x4909, // ldr r1, =999
            0x6041, // str r1, [r0, #4]
            0x2107, // movs r1, #7
            0x6001, // str r1, [r0]
            0x4A08, // ldr r2, =FUNCTION
            0x4B08, // ldr r3, =returns(5)
            0x6013, // str r3, [r2]
            0x4C08, // top: ldr r4, =FUNCTION + 1
            0x47A0, // blx r4
            0x182D, // adds r5, r5, r0
            0x260C, // movs r6, #12
            0x4073, // eors r3, r6: returns 5 <-> 9
            0x6013, // str r3, [r2]
            0x6816, // ldr r6, [r2]
            0x1976, // adds r6, r6, r5
            0xE7F6, // b top
            0x0000,
        ];
        let literals = [0xE000_E010, 999, FUNCTION, returns(5), FUNCTION + 1];
        let mut rom = vec![0u8; 0x200];
        rom[..4].copy_from_slice(&(SRAM_BASE + 0x4_0000).to_le_bytes());
        rom[4..8].copy_from_slice(&0x101u32.to_le_bytes());
        rom[0x3C..0x40].copy_from_slice(&0x81u32.to_le_bytes());
        // the handler: adds r7, #1; bx lr
        rom[0x80..0x84].copy_from_slice(&[0x01, 0x37, 0x70, 0x47]);
        for (i, h) in main.iter().enumerate() {
            rom[0x100 + 2 * i..0x102 + 2 * i].copy_from_slice(&h.to_le_bytes());
        }
        for (i, w) in literals.iter().enumerate() {
            rom[0x124 + 4 * i..0x128 + 4 * i].copy_from_slice(&w.to_le_bytes());
        }
        Rp2040::new(Config::new(rom), &empty_elf()).unwrap()
    }

    /// The core's registers, its counts, the time and the SRAM.
    fn state(chip: &Rp2040) -> ([u32; 16], u64, u64, Vec<u8>) {
        let sram = chip.read_bytes(SRAM_BASE, SRAM_SIZE).unwrap();
        (chip.registers(), chip.instructions, chip.now, sram)
    }

    #[test]
    fn the_fast_loop_gives_the_same_runs() {
        let run = |fast: bool| {
            let mut chip = chip();
            chip.set_fast(fast);
            let mut states = Vec::new();
            // the board rewrites the function between runs too
            for (i, value) in [returns(11), returns(17), returns(23)]
                .into_iter()
                .enumerate()
            {
                assert!(
                    chip.run_for(3_000_000_000 + 77_777_777 * i as u64)
                        .is_none()
                );
                states.push(state(&chip));
                chip.write_u32(FUNCTION, value);
            }
            assert!(chip.run_for(1_000_000_000).is_none());
            states.push(state(&chip));
            states
        };
        let reference = run(false);
        let last = &reference.last().unwrap().0;
        assert!(last[7] > 10, "SysTick's interrupts: {}", last[7]);
        assert!(last[5] > 1_000, "the calls: {}", last[5]);
        assert_eq!(run(true), reference);
    }
}
