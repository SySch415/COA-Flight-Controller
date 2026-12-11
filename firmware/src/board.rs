//! All pin and peripheral assignments. A board change should only touch this file.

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

/// Clock tree. HSE = 8 MHz from the ST-LINK MCO (bypass mode).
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

// SPI1 DMA: TX = DMA2 stream 3, RX = DMA2 stream 2 (embassy names them CHn).
bind_interrupts!(struct Irqs {
    DMA2_STREAM2 => dma::InterruptHandler<peripherals::DMA2_CH2>;
    DMA2_STREAM3 => dma::InterruptHandler<peripherals::DMA2_CH3>;
});

/// IMU SPI clock: 108 MHz / 64. Use an exact divider value; embassy can round up.
pub const IMU_SPI_HZ: u32 = 1_687_500;

/// SPI1 bus + IMU chip select.
pub type ImuSpi = ExclusiveDevice<Spi<'static, Async, Master>, Output<'static>, Delay>;

/// Configured board resources.
pub struct Board {
    /// LD1 status heartbeat.
    pub led_status: Output<'static>,
    /// LSM6DSV320X on SPI1.
    pub imu_spi: ImuSpi,
}

impl Board {
    /// NUCLEO-F722ZE wiring (UM1974 Table 18):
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

        // CS starts high (deselected) before the bus clocks.
        let imu_cs = Output::new(p.PD14, Level::High, Speed::VeryHigh);

        let mut spi_cfg = spi::Config::default();
        spi_cfg.mode = spi::MODE_3; // CPOL=1, CPHA=1
        spi_cfg.frequency = Hertz(IMU_SPI_HZ);
        spi_cfg.miso_pull = Pull::Up; // no device reads 0xFF, not noise

        let spi1 = Spi::new(
            p.SPI1,     // peripheral
            p.PA5,      // SCK
            p.PA7,      // MOSI
            p.PA6,      // MISO
            p.DMA2_CH3, // TX DMA
            p.DMA2_CH2, // RX DMA
            Irqs,       // DMA IRQ bindings
            spi_cfg,    // config
        );

        // Bus + CS -> SpiDevice that toggles CS around each transfer.
        // Output's error type is Infallible, so `let Ok` needs no `else`;
        // a fallible CS pin would make this a compile error, not a panic.
        let Ok(imu_spi) = ExclusiveDevice::new(spi1, imu_cs, Delay);

        Self {
            led_status,
            imu_spi,
        }
    }
}
