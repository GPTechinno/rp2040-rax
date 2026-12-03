//! The memory map (datasheet 2.2): the boot ROM at 0, the flash through
//! the XIP at 0x1000_0000 and its three other aliases (0x1100_0000 to
//! 0x1300_0000, the flash repeating every `size` bytes in each 16 MB),
//! the XIP cache as SRAM at 0x1500_0000, the SRAM at 0x2000_0000 (striped
//! banks 0-3 and banks 4 and 5) and its non-striped view at 0x2100_0000,
//! and the peripherals ([`Peripherals`]).
//!
//! The memories answer the core's plain accesses (rax's fast loop); the
//! ROM and the flash take no store. The bus reports the memory it changes
//! behind the core's stores, for the core's cache of decoded code: the
//! flash the SSI programs or erases, at its four addresses.

use std::fmt;
use std::sync::{Arc, Mutex};

use rax::isa::arm::common::cpu::AccessType;
use rax::isa::arm::common::memory::{ArmMemory, MemResult, MemoryError, MmioHandler};

use crate::devices::{Clock, Ctx, Peripherals};

pub const ROM_SIZE: usize = 0x4000;
pub const XIP_BASE: u32 = 0x1000_0000;
pub const XIP_SRAM: u32 = 0x1500_0000;
const XIP_SRAM_SIZE: usize = 0x4000;
pub const SRAM_BASE: u32 = 0x2000_0000;
pub const SRAM_SIZE: usize = 0x4_2000;
/// The non-striped view of banks 0-3.
const SRAM_BANKS: u32 = 0x2100_0000;
const BANK_SIZE: u32 = 0x1_0000;

/// Memory changed behind the core's stores: address and length.
pub type Written = Arc<Mutex<Vec<(u32, u32)>>>;

pub struct Bus {
    pub rom: Vec<u8>,
    pub flash: Vec<u8>,
    pub sram: Vec<u8>,
    pub xip_sram: Vec<u8>,
    periph: Arc<Mutex<Peripherals>>,
    clock: Arc<Clock>,
    exclusive: Option<(u64, u8)>,
    pub written: Written,
}

impl fmt::Debug for Bus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Bus")
            .field("flash", &self.flash.len())
            .finish_non_exhaustive()
    }
}

fn unmapped(address: u64, size: usize, access: AccessType) -> MemoryError {
    MemoryError::Unmapped {
        addr: address,
        size,
        access,
    }
}

/// Where an access lands among the memories.
#[derive(Debug, Clone, Copy)]
enum Area {
    Rom(usize),
    Flash(usize),
    XipSram(usize),
    Sram(usize),
}

impl Bus {
    pub fn new(
        periph: Arc<Mutex<Peripherals>>,
        clock: Arc<Clock>,
        rom: Vec<u8>,
        flash_size: usize,
    ) -> Self {
        let mut rom = rom;
        rom.resize(ROM_SIZE, 0);
        Self {
            rom,
            flash: vec![0xFF; flash_size],
            sram: vec![0; SRAM_SIZE],
            xip_sram: vec![0; XIP_SRAM_SIZE],
            periph,
            clock,
            exclusive: None,
            written: Arc::default(),
        }
    }

    /// The memory `address..address + len` falls in, if all of it does.
    fn area(&self, address: u64, len: usize) -> Option<Area> {
        let a = u32::try_from(address).ok()?;
        let end = u64::from(a) + len as u64;
        let within = |base: u32, size: usize| -> Option<usize> {
            (a >= base && end <= u64::from(base) + size as u64).then(|| (a - base) as usize)
        };
        if let Some(o) = within(0, ROM_SIZE) {
            return Some(Area::Rom(o));
        }
        if (XIP_BASE..0x1400_0000).contains(&a) {
            let o = (a & 0x00FF_FFFF) as usize % self.flash.len().max(1);
            return (o + len <= self.flash.len()).then_some(Area::Flash(o));
        }
        if let Some(o) = within(XIP_SRAM, XIP_SRAM_SIZE) {
            return Some(Area::XipSram(o));
        }
        if let Some(o) = within(SRAM_BASE, SRAM_SIZE) {
            return Some(Area::Sram(o));
        }
        if (SRAM_BANKS..SRAM_BANKS + 4 * BANK_SIZE).contains(&a) && a % 4 + len as u32 <= 4 {
            // bank b, word w: word 4w + b of the striped view
            let bank = (a - SRAM_BANKS) / BANK_SIZE;
            let o = (a - SRAM_BANKS) % BANK_SIZE;
            let striped = ((o / 4) * 4 + bank) * 4 + o % 4;
            return Some(Area::Sram(striped as usize));
        }
        None
    }

    fn bytes(&self, area: Area, len: usize) -> &[u8] {
        match area {
            Area::Rom(o) => &self.rom[o..o + len],
            Area::Flash(o) => &self.flash[o..o + len],
            Area::XipSram(o) => &self.xip_sram[o..o + len],
            Area::Sram(o) => &self.sram[o..o + len],
        }
    }

    /// Writes `bytes` at `address` whatever the memory (loading an image):
    /// the ROM, the flash or the SRAM.
    pub fn load(&mut self, address: u32, bytes: &[u8]) -> bool {
        let Some(area) = self.area(u64::from(address), bytes.len()) else {
            return false;
        };
        let target = match area {
            Area::Rom(o) => &mut self.rom[o..],
            Area::Flash(o) => &mut self.flash[o..],
            Area::XipSram(o) => &mut self.xip_sram[o..],
            Area::Sram(o) => &mut self.sram[o..],
        };
        target[..bytes.len()].copy_from_slice(bytes);
        true
    }

    /// A store to the SRAM or the XIP SRAM, `false` elsewhere.
    fn store(&mut self, area: Area, data: &[u8]) -> bool {
        let target = match area {
            Area::Sram(o) => &mut self.sram[o..o + data.len()],
            Area::XipSram(o) => &mut self.xip_sram[o..o + data.len()],
            Area::Rom(_) | Area::Flash(_) => return false,
        };
        target.copy_from_slice(data);
        true
    }

    fn note_flash(&self, changes: &[(u32, u32)]) {
        if changes.is_empty() {
            return;
        }
        let mut written = self.written.lock().unwrap_or_else(|e| e.into_inner());
        for &(offset, len) in changes {
            for alias in 0..4 {
                written.push((XIP_BASE + alias * 0x0100_0000 + offset, len));
            }
        }
    }

    fn mmio(
        &self,
        address: u64,
        len: usize,
        access: AccessType,
    ) -> MemResult<(u32, Arc<Mutex<Peripherals>>)> {
        let a = u32::try_from(address).map_err(|_| unmapped(address, len, access))?;
        Ok((a, self.periph.clone()))
    }

    fn mmio_read(&self, address: u64, buf: &mut [u8]) -> MemResult<()> {
        let len = buf.len();
        let (a, periph) = self.mmio(address, len, AccessType::Read)?;
        let mut p = periph.lock().unwrap_or_else(|e| e.into_inner());
        let mut ctx = Ctx {
            now: self.clock.now(),
            flash: Some(&self.flash),
        };
        let mut done = 0;
        while done < len {
            let at = a + done as u32;
            let size = access_size(at, len - done);
            let value = p
                .read(at, size, &mut ctx)
                .ok_or_else(|| unmapped(address, len, AccessType::Read))?;
            buf[done..done + size as usize].copy_from_slice(&value.to_le_bytes()[..size as usize]);
            done += size as usize;
        }
        // a program or erase waits for the next write (this read has the
        // flash only to read)
        drop(p);
        Ok(())
    }

    fn mmio_write(&mut self, address: u64, data: &[u8]) -> MemResult<()> {
        let len = data.len();
        let (a, periph) = self.mmio(address, len, AccessType::Write)?;
        let mut p = periph.lock().unwrap_or_else(|e| e.into_inner());
        let mut ctx = Ctx {
            now: self.clock.now(),
            flash: Some(&self.flash),
        };
        let mut done = 0;
        while done < len {
            let at = a + done as u32;
            let size = access_size(at, len - done);
            let mut word = [0u8; 4];
            word[..size as usize].copy_from_slice(&data[done..done + size as usize]);
            if !p.write(at, size, u32::from_le_bytes(word), &mut ctx) {
                return Err(unmapped(address, len, AccessType::Write));
            }
            done += size as usize;
        }
        let changes = p.xip.commit(&mut self.flash);
        drop(p);
        self.note_flash(&changes);
        Ok(())
    }
}

/// The widest aligned access at `address` for `remaining` bytes.
fn access_size(address: u32, remaining: usize) -> u32 {
    match remaining {
        n if n >= 4 && address.is_multiple_of(4) => 4,
        n if n >= 2 && address.is_multiple_of(2) => 2,
        _ => 1,
    }
}

impl ArmMemory for Bus {
    fn read(&self, address: u64, buf: &mut [u8]) -> MemResult<()> {
        match self.area(address, buf.len()) {
            Some(area) => {
                buf.copy_from_slice(self.bytes(area, buf.len()));
                Ok(())
            }
            None => self.mmio_read(address, buf),
        }
    }

    fn read_plain(&self, address: u64, buf: &mut [u8]) -> bool {
        match self.area(address, buf.len()) {
            Some(area) => {
                buf.copy_from_slice(self.bytes(area, buf.len()));
                true
            }
            None => false,
        }
    }

    fn write_plain(&mut self, address: u64, data: &[u8]) -> bool {
        match self.area(address, data.len()) {
            Some(area) => self.store(area, data),
            None => false,
        }
    }

    fn write(&mut self, address: u64, data: &[u8]) -> MemResult<()> {
        match self.area(address, data.len()) {
            // the ROM and the flash ignore stores
            Some(area) => {
                self.store(area, data);
                Ok(())
            }
            None => self.mmio_write(address, data),
        }
    }

    fn mark_exclusive(&mut self, address: u64, size: u8) {
        self.exclusive = Some((address, size));
    }

    fn check_exclusive(&mut self, address: u64, size: u8) -> bool {
        self.exclusive.take() == Some((address, size))
    }

    fn clear_exclusive(&mut self) {
        self.exclusive = None;
    }

    fn register_mmio(&mut self, _base: u64, _size: u64, _handler: Box<dyn MmioHandler>) {}

    fn unregister_mmio(&mut self, _base: u64) {}
}
