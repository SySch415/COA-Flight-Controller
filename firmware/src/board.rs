//! Every pin and peripheral assignment for the NUCLEO-F722ZE lives here.
//! Moving to the perfboard or the F722RET6 PCB should only change this file.

use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllPDiv, PllPreDiv, PllQDiv, PllSource,
    Sysclk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::{Config, Peri, peripherals};

/// Expected core clock. `main` checks the real value against this at boot.
pub const SYSCLK_HZ: u32 = 216_000_000;

/// Clock tree for the NUCLEO-F722ZE.
///
/// Source: 8 MHz from the ST-LINK's MCO into PH0 (HSE bypass mode, no crystal).
/// The custom PCB will likely use a crystal (`HseMode::Oscillator`) instead.
///
/// ```text
/// HSE 8 MHz ─/M=4─► 2 MHz ─×N=216─► VCO 432 MHz ─┬─/P=2─► SYSCLK 216 MHz
///                                                └─/Q=9─► 48 MHz (USB/SDMMC later)
/// SYSCLK ─/1─► HCLK 216 ─┬─/4─► APB1 54 MHz  (timers ×2 = 108 MHz)
///                        └─/2─► APB2 108 MHz (timers ×2 = 216 MHz; SPI1 lives here)
/// ```
pub fn clock_config() -> Config {
    let mut config = Config::default();
    let rcc = &mut config.rcc;

    rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Bypass,
    });
    rcc.pll_src = PllSource::HSE;
    rcc.pll = Some(Pll {
        prediv: PllPreDiv::DIV4, // VCO input must be 1–2.1 MHz
        mul: PllMul::MUL216,     // VCO must be 100–432 MHz
        divp: Some(PllPDiv::DIV2),
        divq: Some(PllQDiv::DIV9),
        divr: None,
    });
    rcc.sys = Sysclk::PLL1_P;
    rcc.ahb_pre = AHBPrescaler::DIV1;
    rcc.apb1_pre = APBPrescaler::DIV4; // APB1 max 54 MHz
    rcc.apb2_pre = APBPrescaler::DIV2; // APB2 max 108 MHz

    config
}

/// Board resources, already configured, handed to tasks by `main`.
pub struct Board {
    /// LD1 (green). Status heartbeat.
    pub led_status: Output<'static>,
}

impl Board {
    /// Consumes the peripherals it needs and configures them into a safe
    /// power-up state (LED off).
    pub fn new(led_pin: Peri<'static, peripherals::PB0>) -> Self {
        Self {
            led_status: Output::new(led_pin, Level::Low, Speed::Low),
        }
    }
}
