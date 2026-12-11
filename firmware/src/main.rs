#![no_std]
#![no_main]

mod board;
mod imu;

use core::sync::atomic::Ordering;

use defmt::{error, info, unwrap, warn};
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_time::{Instant, Timer};
use lsm6dsv320x_rs::asynchronous::{from_fs16_to_mg, from_fs2000_to_mdps};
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
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(board::clock_config());

    // Cortex-M core peripherals. take() succeeds only once.
    let mut cp = cortex_m::Peripherals::take().unwrap();
    // I-cache only. D-cache stays off until DMA buffers are cache-safe.
    cp.SCB.enable_icache();
    // Cycle counter, for the SYSCLK check.
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();

    let clocks = embassy_stm32::rcc::clocks(&p.RCC);
    info!("clocks: {}", clocks);

    // Board takes ownership of all peripherals.
    let mut board = Board::new(p);
    info!("COA firmware up");

    match imu::configure(&mut board.imu_spi).await {
        Ok(()) => info!("IMU: configured (2000 dps, 16 g, 960 Hz, DRDY->INT1)"),
        Err(e) => error!("IMU: configure failed: {}", e),
    }

    // P1: below the EXTI/DMA IRQs (P0) it waits on, above thread mode.
    interrupt::UART4.set_priority(Priority::P1);
    let high = EXECUTOR_HIGH.start(interrupt::UART4);
    high.spawn(unwrap!(imu::imu_task(
        board.imu_int1,
        board.t_read_start,
        board.t_read_end,
    )));

    // Temporary: print polled samples. Flat and still: accel ~(0, 0, 1000) mg, gyro ~0.
    for _ in 0..100 {
        match imu::read_raw(&mut board.imu_spi).await {
            Ok((g, a)) => info!(
                "gyro mdps [{}, {}, {}]  accel mg [{}, {}, {}]",
                from_fs2000_to_mdps(g[0]),
                from_fs2000_to_mdps(g[1]),
                from_fs2000_to_mdps(g[2]),
                from_fs16_to_mg(a[0]),
                from_fs16_to_mg(a[1]),
                from_fs16_to_mg(a[2]),
            ),
            Err(e) => error!("IMU: read failed: {}", e),
        }
        Timer::after_millis(100).await;
    }

    let mut last_edges = imu::INT1_EDGES.load(Ordering::Relaxed);
    loop {
        let c0 = cortex_m::peripheral::DWT::cycle_count();
        Timer::after_millis(500).await;
        let c1 = cortex_m::peripheral::DWT::cycle_count();
        board.led_status.toggle();

        let edges = imu::INT1_EDGES.load(Ordering::Relaxed);
        let int1_hz = edges.wrapping_sub(last_edges) * 2;
        last_edges = edges;

        // Cycles per 500 ms. CYCCNT is 32-bit and wraps (~20 s), hence wrapping_sub.
        let measured_hz = c1.wrapping_sub(c0) * 2;
        let err_ppm =
            (measured_hz as i64 - board::SYSCLK_HZ as i64) * 1_000_000 / board::SYSCLK_HZ as i64;
        if err_ppm.abs() > 1000 {
            warn!("SYSCLK check: {} Hz ({} ppm)", measured_hz, err_ppm);
        } else {
            info!(
                "uptime {} us, SYSCLK {} Hz ({} ppm), INT1 {} Hz, INT1 timeouts {}",
                Instant::now().as_micros(),
                measured_hz,
                err_ppm,
                int1_hz,
                imu::INT1_TIMEOUTS.load(Ordering::Relaxed)
            );
        }
    }
}
