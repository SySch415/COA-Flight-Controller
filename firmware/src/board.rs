//! All pin and peripheral assignments. A board change should only touch this file.

use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::mode::Async;
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllPDiv, PllPreDiv, PllQDiv, PllSource,
    Sysclk,
};
use embassy_stm32::spi::{self, Spi, mode::Master};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{self, RingBufferedUartRx, Uart, UartTx};
use embassy_stm32::{Config, Peripherals, bind_interrupts, dma, interrupt, peripherals};
use embassy_time::Delay;
use embedded_hal_bus::spi::ExclusiveDevice;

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

// SPI1 DMA: TX = DMA2 stream 3, RX = DMA2 stream 2
// SPI3 DMA: TX = DMA1 stream 5, RX = DMA1 stream 0
// SPI4 DMA: TX = DMA2 stream 1, RX = DMA2 stream 0
// USART3 TX DMA: DMA1 stream 3, request 4.
// EXTI lines 10-15 share one interrupt; PF12 (IMU INT1) is line 12.
bind_interrupts!(struct Irqs {
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
    DMA1_STREAM1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_STREAM3 => dma::InterruptHandler<peripherals::DMA1_CH3>;
    DMA1_STREAM5 => dma::InterruptHandler<peripherals::DMA1_CH5>;
    DMA2_STREAM0 => dma::InterruptHandler<peripherals::DMA2_CH0>;
    DMA2_STREAM1 => dma::InterruptHandler<peripherals::DMA2_CH1>;
    DMA2_STREAM2 => dma::InterruptHandler<peripherals::DMA2_CH2>;
    DMA2_STREAM3 => dma::InterruptHandler<peripherals::DMA2_CH3>;
    EXTI4 => exti::InterruptHandler<interrupt::typelevel::EXTI4>;
    EXTI15_10 => exti::InterruptHandler<interrupt::typelevel::EXTI15_10>;
    USART3 => usart::InterruptHandler<peripherals::USART3>;
});

/// Command RX ring buffer. Commands are 5 bytes; this covers bursts of junk between reads.
const CMD_RX_BUF_LEN: usize = 64;

pub const STREAM_BAUD: u32 = 921_600;

/// IMU SPI clock: 108 MHz / 16. The burst read must end before the
/// 65 µs DRDY pulse falls; INT1 falling mid-read shifts the later bits.
pub const IMU_SPI_HZ: u32 = 6_750_000;

/// NOR SPI clock: 54 MHz / 8.
pub const NOR_SPI_HZ: u32 = 6_750_000;

/// Baro SPI clock: 108 MHz / 16.
pub const BARO_SPI_HZ: u32 = 6_750_000;

/// SPI1 bus + IMU chip select
pub type ImuSpi = ExclusiveDevice<Spi<'static, Async, Master>, Output<'static>, Delay>;
/// SPI3 bus + NOR chip select
pub type NorSpi = ExclusiveDevice<Spi<'static, Async, Master>, Output<'static>, Delay>;
/// SPI4 bus + baro chip select
pub type BaroSpi = ExclusiveDevice<Spi<'static, Async, Master>, Output<'static>, Delay>;

/// Configured board resources.
pub struct Board {
    /// LD1 status heartbeat.
    pub led_status: Output<'static>,
    /// LSM6DSV320X on SPI1.
    pub imu_spi: ImuSpi,
    /// W25Q128JV NOR flash on SPI3.
    pub nor_spi: NorSpi,
    /// BMP581 on SPI4.
    pub baro_spi: BaroSpi,
    /// IMU data-ready (INT1), rising edge per sample.
    pub imu_int1: ExtiInput<'static, Async>,
    /// Baro data-ready, rising edge per sample.
    pub baro_int: ExtiInput<'static, Async>,
    /// Analyzer marker: high while a sample read is in progress.
    pub t_read_start: Output<'static>,
    /// Analyzer marker: toggles each time a sample read finishes.
    pub t_read_end: Output<'static>,
    /// Analyzer marker: toggles on each `timer-load` alarm.
    #[cfg(feature = "timer-load")]
    pub t_alarm: Output<'static>,
    /// Sample stream to the PC: USART3 TX -> ST-LINK virtual COM port.
    pub stream_tx: UartTx<'static, Async>,
    /// Commands from the PC: ST-LINK virtual COM port -> USART3 RX, DMA ring buffer.
    pub cmd_rx: RingBufferedUartRx<'static>,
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
    /// | IMU INT1 | PF12 | CN7-20 (D8)  |
    /// | SPI3 SCK | PC10 | CN8-6 (D45)  |
    /// | SPI3 MISO| PC11 | CN8-8 (D46)  |
    /// | SPI3 MOSI| PC12 | CN8-10 (D47) |
    /// | NOR CS   | PD2  | CN8-12 (D48) |
    /// | SPI4 SCK | PE12 | CN10-26(D39) |
    /// | SPI4 MISO| PE13 | CN10-10 (D3) |
    /// | SPI4 MOSI| PE14 | CN10-28 (D38)|
    /// | Baro CS  | PE11 | CN10-6 (D5)  |
    /// | Baro INT | PE4  | CN9-16 (D57) |
    /// | T start  | PF13 | CN10-2 (D7)  |
    /// | T end    | PF14 | CN10-8 (D4)  |
    /// | T alarm  | PF15 | CN10-12 (D2) |
    /// | VCP TX   | PD8  | ST-LINK (UM1974 Table 9, SB5 ON) |
    /// | VCP RX   | PD9  | ST-LINK (UM1974 Table 9, SB6 ON) |
    pub fn new(p: Peripherals) -> Self {
        let led_status = Output::new(p.PB0, Level::Low, Speed::Low);

        // CS starts high (deselected) before the bus clocks.
        let imu_cs = Output::new(p.PD14, Level::High, Speed::VeryHigh);

        let mut spi_cfg = spi::Config::default();
        spi_cfg.mode = spi::MODE_3; // CPOL=1, CPHA=1
        spi_cfg.frequency = Hertz(IMU_SPI_HZ);
        spi_cfg.miso_pull = Pull::Up; // no device reads 0xFF, not noise
        spi_cfg.gpio_speed = Speed::Medium;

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
        let Ok(imu_spi) = ExclusiveDevice::new(spi1, imu_cs, Delay);

        let nor_cs = Output::new(p.PD2, Level::High, Speed::VeryHigh);

        let mut nor_cfg = spi::Config::default();
        nor_cfg.mode = spi::MODE_0;
        nor_cfg.frequency = Hertz(NOR_SPI_HZ);
        nor_cfg.miso_pull = Pull::Up;
        nor_cfg.gpio_speed = Speed::Medium;

        let spi3 = Spi::new(
            p.SPI3,     // peripheral
            p.PC10,     // SCK
            p.PC12,     // MOSI
            p.PC11,     // MISO
            p.DMA1_CH5, // TX DMA
            p.DMA1_CH0, // RX DMA
            Irqs,       // DMA IRQ bindings
            nor_cfg,    // config
        );
        let Ok(nor_spi) = ExclusiveDevice::new(spi3, nor_cs, Delay);

        let baro_cs = Output::new(p.PE11, Level::High, Speed::VeryHigh);

        let mut baro_cfg = spi::Config::default();
        baro_cfg.mode = spi::MODE_3;
        baro_cfg.frequency = Hertz(BARO_SPI_HZ);
        baro_cfg.miso_pull = Pull::Up;
        baro_cfg.gpio_speed = Speed::Medium;

        let spi4 = Spi::new(
            p.SPI4,     // peripheral
            p.PE12,     // SCK
            p.PE14,     // MOSI
            p.PE13,     // MISO
            p.DMA2_CH1, // TX DMA
            p.DMA2_CH0, // RX DMA
            Irqs,       // DMA IRQ bindings
            baro_cfg,   // config
        );
        let Ok(baro_spi) = ExclusiveDevice::new(spi4, baro_cs, Delay);

        // INT1 is push-pull from the IMU; pull-down keeps it low if unwired.
        let imu_int1 = ExtiInput::new(p.PF12, p.EXTI12, Pull::Down, Irqs);
        let baro_int = ExtiInput::new(p.PE4, p.EXTI4, Pull::Down, Irqs);

        let t_read_start = Output::new(p.PF13, Level::Low, Speed::VeryHigh);
        let t_read_end = Output::new(p.PF14, Level::Low, Speed::VeryHigh);
        #[cfg(feature = "timer-load")]
        let t_alarm = Output::new(p.PF15, Level::Low, Speed::VeryHigh);

        let mut uart_cfg = usart::Config::default(); // 8N1
        uart_cfg.baudrate = STREAM_BAUD;
        let uart = defmt::unwrap!(Uart::new(
            p.USART3,   // peripheral
            p.PD9,      // RX
            p.PD8,      // TX
            p.DMA1_CH3, // TX DMA
            p.DMA1_CH1, // RX DMA
            Irqs,       // USART + DMA IRQ bindings
            uart_cfg,   // config
        ));
        let (stream_tx, rx) = uart.split();
        let rx_buf =
            defmt::unwrap!(cortex_m::singleton!(: [u8; CMD_RX_BUF_LEN] = [0; CMD_RX_BUF_LEN]));
        let cmd_rx = rx.into_ring_buffered(rx_buf);

        Self {
            led_status,
            imu_spi,
            nor_spi,
            baro_spi,
            imu_int1,
            baro_int,
            t_read_start,
            t_read_end,
            #[cfg(feature = "timer-load")]
            t_alarm,
            stream_tx,
            cmd_rx,
        }
    }
}
