//! Every pin and peripheral assignment for the NUCLEO-F722ZE lives here.
//! Moving to the perfboard or the F722RET6 PCB should only change this file.

use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::mode::Async;
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllPDiv, PllPreDiv, PllQDiv, PllSource,
    Sysclk,
};
use embassy_stm32::spi::{self, Spi, mode::Master};
use embassy_stm32::time::Hertz;
use embassy_stm32::{Config, Peripherals, bind_interrupts, dma, peripherals};
use embassy_time::Delay;
use embedded_hal_bus::spi::ExclusiveDevice;

/// Expected core clock.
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
        prediv: PllPreDiv::DIV4,
        mul: PllMul::MUL216,
        divp: Some(PllPDiv::DIV2),
        divq: Some(PllQDiv::DIV9),
        divr: None,
    });
    rcc.sys = Sysclk::PLL1_P;
    rcc.ahb_pre = AHBPrescaler::DIV1;
    rcc.apb1_pre = APBPrescaler::DIV4;
    rcc.apb2_pre = APBPrescaler::DIV2;

    config
}

// DMA interrupts used by SPI1 (RM0431 DMA2 request map: SPI1_TX = stream 3,
// SPI1_RX = stream 2, both channel 3). Embassy calls streams "CHn".
bind_interrupts!(struct Irqs {
    DMA2_STREAM2 => dma::InterruptHandler<peripherals::DMA2_CH2>;
    DMA2_STREAM3 => dma::InterruptHandler<peripherals::DMA2_CH3>;
});

/// IMU SPI clock. APB2 108 MHz / 64. Request an exact divider result:
/// embassy rounds some ratios up
pub const IMU_SPI_HZ: u32 = 1_687_500;

/// The IMU's SPI device: SPI1 bus + its own chip-select pin.
pub type ImuSpi = ExclusiveDevice<Spi<'static, Async, Master>, Output<'static>, Delay>;

/// Board resources
pub struct Board {
    /// LD1 status heartbeat.
    pub led_status: Output<'static>,
    /// LSM6DSV320X on SPI1
    pub imu_spi: ImuSpi,
}

impl Board {
    /// NUCLEO-F722ZE wiring (UM1974 Rev 11, Table 18):
    ///
    /// | Signal   | MCU  | Header       |
    /// |----------|------|--------------|
    /// | LD1      | PB0  | on-board     |
    /// | SPI1 SCK | PA5  | CN7-10 (D13) |
    /// | SPI1 MISO| PA6  | CN7-12 (D12) |
    /// | SPI1 MOSI| PA7  | CN7-14 (D11) |
    /// | IMU CS   | PD14 | CN7-16 (D10) |
    pub fn new(p: Peripherals) -> Self {
        let led_status = Output::new(p.PB0, Level::Low, Speed::Low);

        // CS high = IMU deselected. Driven high before SPI1 starts clocking.
        let imu_cs = Output::new(p.PD14, Level::High, Speed::VeryHigh);

        let mut spi_cfg = spi::Config::default();
        spi_cfg.mode = spi::MODE_3; // CPOL=1, CPHA=1
        spi_cfg.frequency = Hertz(IMU_SPI_HZ);
        spi_cfg.miso_pull = Pull::Up; // pull up miso

        let spi1 = Spi::new(
            p.SPI1,     // peripheral
            p.PA5,      // SCK
            p.PA7,      // MOSI
            p.PA6,      // MISO
            p.DMA2_CH3, // TX DMA
            p.DMA2_CH2, // RX DMA
            Irqs,       // DMA interrupt bindings
            spi_cfg,    // mode, clock, pulls
        );

        // Bundle bus + CS pin + delay into one SpiDevice. `new` sets CS high
        // (deselected) and returns the bundle. Every transfer through it then
        // does CS low -> clock bytes -> CS high, so the driver never touches CS.
        //
        // `new` returns Result<_, CS::Error>. For embassy's Output that error
        // is `Infallible` (an enum with no values), so Err can't exist and
        // `let Ok(..) =` needs no `else`. If CS ever becomes a pin that can
        // fail (e.g. an I/O expander), this line stops compiling instead of
        // panicking at boot like `.unwrap()` would.
        let Ok(imu_spi) = ExclusiveDevice::new(spi1, imu_cs, Delay);

        Self {
            led_status,
            imu_spi,
        }
    }
}
