# rp2040-rax

An emulator of the Raspberry Pi RP2040 on [rax](https://github.com/HexRaysSA/rax)'s Cortex-M core,
as a library: core 0, a Cortex-M0+, with the chip's memory map and peripheral models, booted as the
chip boots, through its boot ROM, which loads the image's boot stage 2 from the flash. A USB host on
the chip's USB port enumerates the device the firmware presents and drives its CDC-ACM serial ports.

It was made to run the [emberOne/00](https://github.com/256-Foundation/emberone00-pcb)'s RP2040
firmware, [emberone-usbserial-fw](https://github.com/256-Foundation/emberone-usbserial-fw)
(embassy-rp), unmodified.

## The boot ROM

The boot ROM is not part of this crate. It is Raspberry Pi's RP2040 B2 image, `b2.elf` of the `b2`
release of [pico-bootrom-rp2040](https://github.com/raspberrypi/pico-bootrom-rp2040), BSD-3-Clause
except its floating-point library (`mufplib.S`, `mufplib-double.S`), which may only be used on an
RP2040. Fetch it with:

```sh
gh release download b2 -R raspberrypi/pico-bootrom-rp2040 -p b2.elf
```

`rp2040_rax::rom_image` reads it, as an ELF or a raw 16 KB image.

## Running a firmware

```sh
cargo run --release --example run -- --rom b2.elf --ms 3000 --fast FIRMWARE.elf
```

prints the firmware's defmt log (RTT), what the UARTs send, the USB device the host found and what
its serial ports answer, the first access to each register not modelled, and the speed.
`--send PORT:HEX` writes to a serial port of the device once it is configured, one every 10 ms of
virtual time; `--pty` opens a pseudo-terminal for each port and runs in real time, so that a
program opens them as it would `/dev/ttyACM*`, the baud rate it sets reaching the device as a
SET_LINE_CODING. Without `--rom`, the runner takes `b2.elf` from
`../../upstream/pico-bootrom-rp2040/release`.

emberone-usbserial-fw: the boot ROM loads its boot stage 2, which sets the flash up for quad XIP and
jumps to the firmware; embassy-rp brings the clocks to 125 MHz from the crystal and the PLLs; the
host enumerates `1209:256f "256F" "EmberOne00"`, serial number from the flash's unique ID (read
through the SSI in EEPROM mode), two serial ports; on the first, the control protocol's LED (PIO0
and the DMA), GPIO, ADC and I2C commands answer (an I2C read with no device on the bus answers "I2C
Read Error"); what is written to the second goes out on UART1 at the baud rate of its line coding.
Three seconds of virtual time take 0.05 s (the core asleep 99 % of the time, 27 MIPS in rax's fast
loop, 18 without), the same run either way.

## What is modelled

- **Core 0**: rax's Cortex-M0+ (ARMv6-M), its NVIC with 32 interrupts and 2 priority bits, SysTick,
  the SCB; one cycle of clk_sys per instruction; WFI and WFE sleep to the next event. rax's fast loop
  (`Rp2040::set_fast`) runs the instructions that need nothing else from a cache of decoded code; the
  memory changed behind the core (the DMA, the flash's programs and erases, the board) is reported
  to that cache.
- **Core 1** is not run: it stays in the boot ROM, waiting on its FIFO, where it echoes what core 0
  sends, as the ROM does during the launch sequence; a complete sequence is noted.
- **Memory**: the boot ROM, the flash through the XIP at 0x1000_0000 and its three other aliases
  (served directly, whatever the SSI is set to), the XIP cache as SRAM, the 264 KB of SRAM and the
  non-striped view of its banks 0-3.
- **XIP's SSI and the flash**: frames shifted at clk_sys × BAUDR per bit, the chip select driven by
  the SSI or forced through IO_QSPI; TX-and-RX, TX-only, RX-only and EEPROM-read modes in standard
  SPI (the dual and quad frames reach the flash as nothing); a W25Q-like flash with read, fast read,
  status, write enable, page program, sector, block and chip erase, unique ID, JEDEC ID and SFDP.
  Programs and erases happen at once, when the chip select goes high, and reach the flash's bytes at
  the next peripheral write.
- **Resets, clocks, oscillators, PLLs**: RESETS (a block put in reset returns to its reset values),
  the ring oscillator at 6.5 MHz, the crystal at 12 MHz, the PLLs from REFDIV, FBDIV and the post
  dividers, the clock slices and their glitchless muxes, the frequency counter.
- **Watchdog and timer**: the tick from clk_ref, the 64-bit microsecond timer and its four alarms,
  the watchdog's counter (two per tick, erratum RP2040-E1), its reset and scratch registers.
- **SIO**: CPUID, the GPIO's outputs, output enables and inputs, the FIFOs, the hardware divider,
  the spinlocks. Not the interpolators.
- **GPIO**: function select (SIO, PIO, UART TX idling high), output, output-enable and input
  overrides, pads (pulls, input enable, output disable), level and edge interrupts on IO_IRQ_BANK0;
  the board drives inputs and watches levels. The QSPI pins' SS (BOOTSEL).
- **UART0/1** (PL011): baud rate from clk_peri, FIFOs, the RX, RX timeout, TX and overrun
  interrupts, DMA requests; the line a character at a time, with a framing error when the two ends'
  baud rates differ by more than 3 %.
- **I2C0/1** (DW_apb_i2c master): commands at the bus's pace, START, RESTART, STOP, NACKed address
  or data aborting with TX_ABRT and its source; devices of the board on the bus
  (`devices::i2c::I2cDevice`).
- **SPI0/1** (PL022 master, Motorola format): frames of 4 to 16 bits shifted one after the other at
  clk_peri / (CPSDVSR × (1 + SCR)), the eight-frame FIFOs, loopback, the receive overrun, FIFO
  level interrupts, DMA requests; the device of the board on the bus (`devices::spi::SpiDevice`)
  takes each frame with the GPIO levels then (its chip select, data/command) and answers one.
- **ADC**: 96 cycles of clk_adc a conversion, START_ONCE, START_MANY, round robin, the FIFO and its
  interrupt, the temperature sensor; the board sets the input voltages.
- **DMA**: twelve channels, triggers and their null writes, chaining, IRQ_QUIET, the two interrupt
  lines, ring wrapping, byte swap, the sniffer (CRC-32 and sum); paced by the PIOs', UARTs',
  SPIs' and ADC's requests. The pacing timers are not modelled (always ready).
- **PIO0/1**: the nine instructions, side-set, delays, wrap, autopush and autopull, joined FIFOs,
  IRQ flags, the clock dividers, SMn_INSTR run at once; pin changes kept with their times.
- **USB**: the controller in device mode and its DPRAM (endpoint 0 and the endpoint buffers, buffer
  control, BUFF_STATUS, SETUP_REC, BUS_RESET, stalls), and the host (`host::Host`): connection,
  reset, enumeration (descriptors, address, strings, configuration), CDC-ACM ports (line coding,
  DTR and RTS, bulk OUT and IN), vendor interfaces' bulk endpoints carrying frames, each a
  transfer ended by a short packet (postcard-rpc's USB transport); a transaction takes the time of
  its bytes at 12 Mbit/s. With `Usb::external_host`, the host stays idle and another emulator's
  host drives the device's transactions (`usb::Device`, through `Rp2040::periph_handle`).
- Registers that keep what is written, the first access to each reported: PWM, RTC, BUSCTRL,
  SYSCFG, PSM, TBMAN, VREG and the interpolators.

## Building

rax comes by git from a commit of the fork's `feat/cortex-m-blocks` branch (rax's fast loop), named
by its `rev` in `Cargo.toml`, so that a crate taking this one builds the rax it was tested with. A
devenv (Rust with the `thumbv6m-none-eabi` target, to build firmware for it), kept out of git.

## License

MIT or Apache-2.0, at your option.
