#![no_std]
#![no_main]

mod baro;
mod board;
mod cmd;
mod imu;
#[cfg(feature = "load-test")]
mod load;
mod logger;
#[cfg(feature = "nor-test")]
mod nor_test;
mod stream;
#[cfg(feature = "timer-load")]
mod timer_load;

use common::bmp581::{Bmp581, Config};
use common::log;
use common::w25q::W25q;
use defmt::{Debug2Format, error, info, unwrap, warn};
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_time::{Delay, Duration, Timer, with_timeout};
use {defmt_rtt as _, panic_probe as _};

use board::Board;

static EXECUTOR_HIGH: InterruptExecutor = InterruptExecutor::new();
static EXECUTOR_MED: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
unsafe fn UART4() {
    // SAFETY: only called from this interrupt, after EXECUTOR_HIGH.start().
    unsafe { EXECUTOR_HIGH.on_interrupt() }
}

#[interrupt]
unsafe fn UART5() {
    // SAFETY: only called from this interrupt, after EXECUTOR_MED.start().
    unsafe { EXECUTOR_MED.on_interrupt() }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(board::clock_config());

    // move baro's extternal interrupt and dma streams to P2, lower than IMU P0
    interrupt::EXTI4.set_priority(Priority::P2);
    interrupt::DMA2_STREAM0.set_priority(Priority::P2);
    interrupt::DMA2_STREAM1.set_priority(Priority::P2);

    // nor dma stream to p3
    interrupt::DMA1_STREAM0.set_priority(Priority::P3);
    interrupt::DMA1_STREAM5.set_priority(Priority::P3);

    // stream tx to p3
    interrupt::DMA1_STREAM3.set_priority(Priority::P3);

    // cmd rx (USART3 + DMA) to p3
    interrupt::USART3.set_priority(Priority::P3);
    interrupt::DMA1_STREAM1.set_priority(Priority::P3);

    let mut cp = cortex_m::Peripherals::take().unwrap();
    // I-cache only for now
    cp.SCB.enable_icache();

    let clocks = embassy_stm32::rcc::clocks(&p.RCC);
    info!("clocks: {}", clocks);

    let mut board = Board::new(p);
    info!("COA firmware up, {}", env!("FW_VERSION"));

    // Bits 25..31: BOR, PIN, POR, SFT, IWDG, WWDG, LPWR. Sticky until RMVF; embassy never clears them.
    let reset_flags = embassy_stm32::pac::RCC.csr().read().0 & 0xFE00_0000;
    embassy_stm32::pac::RCC.csr().modify(|w| w.set_rmvf(true));
    info!("reset flags {=u32:#010x}", reset_flags);

    let freq_fine = match imu::configure(&mut board.imu_spi).await {
        Ok(freq_fine) => {
            info!("IMU: configured (2000 dps, 16 g, 960 Hz, DRDY->INT1)");
            freq_fine
        }
        Err(e) => {
            error!("IMU: configure failed: {}", e);
            0 // nominal
        }
    };
    let imu_config = match imu::config_regs(&mut board.imu_spi).await {
        Ok(imu_config) => {
            info!("IMU: CTRL1/2/6/8 {=[u8]:02x}", imu_config);
            Some(imu_config)
        }
        Err(e) => {
            error!("IMU: config read-back failed: {}", e);
            None
        }
    };
    let period_us = common::period_us(freq_fine);
    info!(
        "IMU: FREQ_FINE {} -> ODR {} Hz, period {} us",
        freq_fine,
        common::odr_hz(freq_fine),
        period_us,
    );

    let mut nor = W25q::new(board.nor_spi);
    let nor_ok = match nor.init(&mut Delay).await {
        Ok(()) => {
            info!("NOR: JEDEC ID EF 40 18");
            true
        }
        Err(e) => {
            error!("NOR: init failed: {}", Debug2Format(&e));
            false
        }
    };
    match nor.status().await {
        Ok(s) => info!(
            "NOR: SR1 {=u8:#04x} SR2 {=u8:#04x} SR3 {=u8:#04x} busy {} unprotected {}",
            s.sr1,
            s.sr2,
            s.sr3,
            s.busy(),
            s.unprotected(),
        ),
        Err(e) => error!("NOR: status read failed: {}", Debug2Format(&e)),
    }

    let mut baro = Bmp581::new(board.baro_spi);
    let baro_ok = match baro.init(&mut Delay, &Config::M2).await {
        Ok(()) => {
            info!("BARO: init success");
            true
        }
        Err(e) => {
            error!("BARO: init failed: {}", Debug2Format(&e));
            false
        }
    };
    let baro_config = if baro_ok {
        match baro.config_regs().await {
            Ok(r) => {
                info!("BARO: OSR/ODR/DSP/IIR {=[u8]:02x}", r);
                Some(r)
            }
            Err(e) => {
                error!("BARO: config read-back failed: {}", Debug2Format(&e));
                None
            }
        }
    } else {
        None
    };

    let src = env!("FW_VERSION").as_bytes();
    let n = src.len().min(8);
    let mut buf = [0u8; 8];
    buf[..n].copy_from_slice(&src[..n]);

    let header = match (imu_config, baro_config) {
        (Some(i), Some(b)) => Some(log::Header {
            fw_version: buf,
            imu_freq_fine: freq_fine,
            imu_config: i,
            baro_config: b,
        }),
        _ => {
            error!("NOR: log unavailable, config read_bavk failed");
            None
        }
    };

    let boot = if nor_ok && let Some(h) = &header {
        match logger::boot_state(&mut nor, h).await {
            Ok(s @ log::LogState::Ready { end }) => {
                info!("NOR: log ready, page end {}", end);
                Some(s)
            }
            Ok(s @ log::LogState::Full) => {
                info!("NOR: log full");
                Some(s)
            }
            Ok(s @ log::LogState::NeedsErase(r)) => {
                warn!("NOR: log needs erase -- {}", Debug2Format(&r));
                Some(s)
            }
            Err(e) => {
                error!("NOR: Read Failed: {}", Debug2Format(&e));
                None
            }
        }
    } else {
        None
    };

    match with_timeout(
        Duration::from_millis(60),
        board.baro_int.wait_for_rising_edge(),
    )
    .await
    {
        Ok(()) => info!(""),
        Err(e) => error!("BARO: interrupt timout {}", Debug2Format(&e)),
    }

    match baro.read().await {
        Ok(r) => info!(
            "BARO: Pressure {} Pa, Temp {} C",
            r.pressure_pa(),
            r.temp_c()
        ),
        Err(e) => error!("BARO: pressure and temp read failed: {}", Debug2Format(&e)),
    }

    #[cfg(feature = "nor-test")]
    nor_test::run(&mut nor).await;

    // Consumer first, so the channel is drained from the first sample.
    // Thread mode, same executor as main.
    spawner.spawn(unwrap!(stream::stream_task(board.stream_tx, freq_fine)));
    spawner.spawn(unwrap!(logger::logger_task(nor, header, boot, reset_flags)));
    spawner.spawn(unwrap!(cmd::cmd_task(board.cmd_rx)));

    // dummy cpu load
    #[cfg(feature = "load-test")]
    spawner.spawn(unwrap!(load::load_task()));

    #[cfg(feature = "timer-load")]
    spawner.spawn(unwrap!(timer_load::timer_load_task(
        board.t_alarm,
        period_us
    )));

    interrupt::UART4.set_priority(Priority::P1);
    let high_spawner = EXECUTOR_HIGH.start(interrupt::UART4);

    high_spawner.spawn(unwrap!(imu::imu_task(
        board.imu_spi,
        board.imu_int1,
        board.t_read_start,
        board.t_read_end,
        period_us,
    )));

    // P2
    interrupt::UART5.set_priority(Priority::P2);
    let med_spawner = EXECUTOR_MED.start(interrupt::UART5);

    if baro_ok {
        med_spawner.spawn(unwrap!(baro::baro_task(baro, board.baro_int)));
    }

    loop {
        Timer::after_millis(500).await;
        board.led_status.toggle();
    }
}
