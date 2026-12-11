#![no_std]
#![no_main]

mod board;
mod imu;
mod stream;

use core::sync::atomic::Ordering;

use defmt::{error, info, unwrap};
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

use board::Board;

/// High-priority executor, driven by the otherwise unused UART4 interrupt.
static EXECUTOR_HIGH: InterruptExecutor = InterruptExecutor::new();

/// software triggered interrupt, since we prolly aren't using uart4 for COA.
#[interrupt]
unsafe fn UART4() {
    // SAFETY: only called from this interrupt, after EXECUTOR_HIGH.start().
    unsafe { EXECUTOR_HIGH.on_interrupt() }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(board::clock_config());

    // Cortex-M core peripherals. take() succeeds only once.
    let mut cp = cortex_m::Peripherals::take().unwrap();
    // I-cache only. D-cache stays off until DMA buffers are cache-safe.
    cp.SCB.enable_icache();

    let clocks = embassy_stm32::rcc::clocks(&p.RCC);
    info!("clocks: {}", clocks);

    // Board takes ownership of all peripherals.
    let mut board = Board::new(p);
    info!("COA firmware up");

    // match is an expression: each arm's last value becomes freq_fine.
    let freq_fine = match imu::configure(&mut board.imu_spi).await {
        Ok(freq_fine) => {
            info!("IMU: configured (2000 dps, 16 g, 960 Hz, DRDY->INT1)");
            freq_fine
        }
        Err(e) => {
            error!("IMU: configure failed: {}", e);
            0 // nominal; nothing useful will run anyway
        }
    };
    let period_us = common::period_us(freq_fine);
    info!(
        "IMU: FREQ_FINE {} -> ODR {} Hz, period {} us",
        freq_fine,
        common::odr_hz(freq_fine),
        period_us,
    );

    // Consumer first, so the channel is drained from the first sample.
    // Thread mode, same executor as main.
    spawner.spawn(unwrap!(stream::stream_task(board.stream_tx)));

    // P1: below the EXTI/DMA IRQs (P0) it waits on, above thread mode.
    interrupt::UART4.set_priority(Priority::P1);
    let high = EXECUTOR_HIGH.start(interrupt::UART4);
    // SPI moves into the task: from here on only imu_task touches the IMU.
    high.spawn(unwrap!(imu::imu_task(
        board.imu_spi,
        board.imu_int1,
        board.t_read_start,
        board.t_read_end,
        period_us,
    )));

    let mut last_edges = imu::INT1_EDGES.load(Ordering::Relaxed);

    loop {
        Timer::after_millis(500).await;
        board.led_status.toggle();

        let edges = imu::INT1_EDGES.load(Ordering::Relaxed);
        let int1_hz = edges.wrapping_sub(last_edges) * 2;
        last_edges = edges;

        info!(
            "INT1 {} Hz, timeouts {}, read errors {}, gaps {}, max read {} us, max dt {} us, drops {}, tx errors {}",
            int1_hz,
            imu::INT1_TIMEOUTS.load(Ordering::Relaxed),
            imu::READ_ERRORS.load(Ordering::Relaxed),
            imu::GAPS.load(Ordering::Relaxed),
            imu::READ_US_MAX.swap(0, Ordering::Relaxed),
            imu::DT_US_MAX.swap(0, Ordering::Relaxed),
            stream::DROPS.load(Ordering::Relaxed),
            stream::TX_ERRORS.load(Ordering::Relaxed),
        );
    }
}
