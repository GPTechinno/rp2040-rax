//! RP2040 SoC emulator: core 0 is rax's Cortex-M core as a Cortex-M0+ with
//! its Private Peripheral Bus mapped; around it the memory map (the boot
//! ROM, the flash through the XIP and its SSI, the SRAM) and the peripheral
//! models. [`machine::Rp2040`] loads an ELF image into the flash and boots
//! it as the chip does, through the boot ROM and the image's boot stage 2;
//! the board around the chip talks to it through the peripherals (pin
//! levels and a watcher of their changes, the UART lines, the devices on
//! the I2C and SPI buses, the ADC's inputs), and a USB host ([`host::Host`])
//! enumerates the device the firmware presents on its USB port and drives
//! its CDC-ACM serial ports.
//!
//! The boot ROM is not part of this crate: Raspberry Pi's RP2040 B2 image
//! (`b2.elf` of the `b2` release of raspberrypi/pico-bootrom-rp2040), whose
//! floating-point library may only be used on an RP2040; [`rom_image`] reads
//! it.

pub mod devices;
pub mod host;
pub mod machine;

pub use machine::{Config, Event, Rp2040};

use goblin::elf::{Elf, program_header::PT_LOAD};

/// The boot ROM's 16 KB from `bytes`: an ELF (its loadable segments below
/// 16 KB) or the raw image.
pub fn rom_image(bytes: &[u8]) -> Result<Vec<u8>, String> {
    if !bytes.starts_with(b"\x7fELF") {
        if bytes.len() > machine::ROM_SIZE {
            return Err(format!("{} bytes: a boot ROM is 16 KB", bytes.len()));
        }
        return Ok(bytes.to_vec());
    }
    let elf = Elf::parse(bytes).map_err(|e| format!("ELF: {e}"))?;
    let mut rom = vec![0u8; machine::ROM_SIZE];
    for ph in elf.program_headers.iter().filter(|ph| ph.p_type == PT_LOAD) {
        let (addr, size) = (ph.p_paddr as usize, ph.p_filesz as usize);
        if size == 0 || addr + size > machine::ROM_SIZE {
            continue;
        }
        let data = bytes
            .get(ph.p_offset as usize..ph.p_offset as usize + size)
            .ok_or("ELF: segment beyond the file")?;
        rom[addr..addr + size].copy_from_slice(data);
    }
    Ok(rom)
}
