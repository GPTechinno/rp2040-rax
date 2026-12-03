//! The ADC (datasheet 4.9): 12 bits against a 3.3 V reference, inputs 0-3
//! on GPIO26-29 and 4 the temperature sensor.
//!
//! A conversion takes 96 cycles of clk_adc. START_ONCE converts AINSEL
//! once; START_MANY converts again every DIV + 1 cycles (at least 96),
//! through the inputs of RROBIN in turn. Results go to RESULT and, with
//! FCS.EN, to the FIFO (FCS.SHIFT keeps 8 bits); the FIFO interrupt is its
//! level at or above FCS.THRESH. The board sets the voltages
//! ([`Adc::set_voltage`]) and the die temperature.

use std::collections::VecDeque;

use super::clocks::Freqs;

const CS_EN: u32 = 1 << 0;
const CS_TS_EN: u32 = 1 << 1;
const CS_START_ONCE: u32 = 1 << 2;
const CS_START_MANY: u32 = 1 << 3;
const CS_READY: u32 = 1 << 8;
const CS_ERR: u32 = 1 << 9;
const CS_ERR_STICKY: u32 = 1 << 10;
const FCS_EN: u32 = 1 << 0;
const FCS_SHIFT: u32 = 1 << 1;
const FCS_DREQ_EN: u32 = 1 << 3;
const FCS_UNDER: u32 = 1 << 10;
const FCS_OVER: u32 = 1 << 11;
const FIFO_DEPTH: usize = 4;
const CYCLES: u64 = 96;
const VREF: f64 = 3.3;

#[derive(Debug, Clone)]
pub struct Adc {
    cs: u32,
    result: u32,
    fcs: u32,
    div: u32,
    inte: u32,
    intf: u32,
    fifo: VecDeque<u32>,
    /// The conversion under way: when it ends, on which input.
    converting: Option<(u64, u32)>,
    /// Volts on inputs 0-3.
    pub voltages: [f64; 4],
    /// The die's temperature, °C.
    pub temperature: f64,
}

impl Default for Adc {
    fn default() -> Self {
        Self {
            cs: 0,
            result: 0,
            fcs: 0,
            div: 0,
            inte: 0,
            intf: 0,
            fifo: VecDeque::new(),
            converting: None,
            voltages: [0.0; 4],
            temperature: 27.0,
        }
    }
}

impl Adc {
    /// The registers back to their reset values; the board's voltages stay.
    pub fn reset(&mut self) {
        let (voltages, temperature) = (self.voltages, self.temperature);
        *self = Self::default();
        self.voltages = voltages;
        self.temperature = temperature;
    }

    pub fn set_voltage(&mut self, input: usize, volts: f64) {
        if let Some(v) = self.voltages.get_mut(input) {
            *v = volts;
        }
    }

    fn sample(&self, input: u32) -> u32 {
        let volts = match input {
            0..=3 => self.voltages[input as usize],
            // the sensor: 0.706 V at 27 °C, -1.721 mV/°C, when enabled
            4 if self.cs & CS_TS_EN != 0 => 0.706 - (self.temperature - 27.0) * 0.001_721,
            _ => 0.0,
        };
        ((volts / VREF * 4096.0).round() as i64).clamp(0, 4095) as u32
    }

    fn conversion_time(&self, freqs: &Freqs) -> Option<u64> {
        (freqs.adc > 0).then(|| CYCLES * Freqs::period(freqs.adc))
    }

    /// The time between conversions of START_MANY.
    fn interval(&self, freqs: &Freqs) -> Option<u64> {
        let cycles = u64::from(self.div >> 8) + 1;
        (freqs.adc > 0).then(|| cycles.max(CYCLES) * Freqs::period(freqs.adc))
    }

    fn start(&mut self, at: u64, freqs: &Freqs) {
        if let Some(t) = self.conversion_time(freqs) {
            self.converting = Some((at + t, (self.cs >> 12) & 7));
        }
    }

    fn advance(&mut self, now: u64, freqs: &Freqs) {
        while let Some((end, input)) = self.converting {
            if end > now {
                return;
            }
            self.converting = None;
            let value = self.sample(input);
            self.result = value;
            if self.fcs & FCS_EN != 0 {
                let entry = if self.fcs & FCS_SHIFT != 0 {
                    value >> 4
                } else {
                    value
                };
                if self.fifo.len() < FIFO_DEPTH {
                    self.fifo.push_back(entry);
                } else {
                    self.fcs |= FCS_OVER;
                }
            }
            // round robin: the next input of RROBIN after this one
            let rrobin = (self.cs >> 16) & 0x1F;
            if rrobin != 0 {
                let next = (1..=5)
                    .map(|k| (input + k) % 5)
                    .find(|i| rrobin & (1 << i) != 0)
                    .unwrap_or(input);
                self.cs = (self.cs & !(7 << 12)) | (next << 12);
            }
            if self.cs & CS_START_MANY != 0 && self.cs & CS_EN != 0 {
                let Some(gap) = self.interval(freqs) else {
                    return;
                };
                let start = end + gap - self.conversion_time(freqs).unwrap_or(0);
                self.converting = Some((
                    start + self.conversion_time(freqs).unwrap_or(0),
                    (self.cs >> 12) & 7,
                ));
            }
        }
    }

    fn fcs(&self) -> u32 {
        let level = self.fifo.len() as u32;
        let mut fcs = self.fcs & !(0xF << 16) & !(3 << 8);
        if self.fifo.is_empty() {
            fcs |= 1 << 8;
        }
        if self.fifo.len() >= FIFO_DEPTH {
            fcs |= 1 << 9;
        }
        fcs | (level << 16)
    }

    fn intr(&self) -> u32 {
        let thresh = (self.fcs >> 24) & 0xF;
        u32::from(self.fifo.len() as u32 >= thresh)
    }

    pub fn peek(&self, offset: u32) -> u32 {
        match offset {
            0x00 => {
                let ready = self.cs & CS_EN != 0 && self.converting.is_none();
                (self.cs & !(CS_READY | CS_START_ONCE)) | if ready { CS_READY } else { 0 }
            }
            0x04 => self.result,
            0x08 => self.fcs(),
            0x0C => self.fifo.front().copied().unwrap_or(0),
            0x10 => self.div,
            0x14 => self.intr(),
            0x18 => self.inte,
            0x1C => self.intf,
            0x20 => (self.intr() & self.inte) | self.intf,
            _ => 0,
        }
    }

    pub fn read(&mut self, offset: u32, now: u64, freqs: &Freqs) -> u32 {
        self.advance(now, freqs);
        let value = self.peek(offset);
        if offset == 0x0C && self.fifo.pop_front().is_none() {
            self.fcs |= FCS_UNDER;
        }
        value
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64, freqs: &Freqs) {
        self.advance(now, freqs);
        match offset {
            0x00 => {
                if value & CS_ERR_STICKY != 0 {
                    self.cs &= !CS_ERR_STICKY;
                }
                let many_before = self.cs & CS_START_MANY != 0;
                self.cs = (value & !(CS_START_ONCE | CS_READY | CS_ERR | CS_ERR_STICKY))
                    | (self.cs & CS_ERR_STICKY);
                if self.cs & CS_EN == 0 {
                    self.converting = None;
                } else if self.converting.is_none()
                    && (value & CS_START_ONCE != 0
                        || (!many_before && self.cs & CS_START_MANY != 0))
                {
                    self.start(now, freqs);
                }
            }
            0x08 => {
                self.fcs = (self.fcs & (FCS_UNDER | FCS_OVER) & !(value & (FCS_UNDER | FCS_OVER)))
                    | (value & 0x0F00_000F);
            }
            0x10 => self.div = value & 0x00FF_FFFF,
            0x18 => self.inte = value & 1,
            0x1C => self.intf = value & 1,
            _ => {}
        }
    }

    pub fn update(&mut self, now: u64, freqs: &Freqs) -> Option<u64> {
        self.advance(now, freqs);
        self.converting.map(|(end, _)| end)
    }

    pub fn irq(&self) -> bool {
        (self.intr() & self.inte) | self.intf != 0
    }

    pub fn dreq(&self) -> bool {
        self.fcs & FCS_DREQ_EN != 0 && !self.fifo.is_empty()
    }
}
