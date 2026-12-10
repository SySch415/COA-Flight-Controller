#![no_std]
#![no_main]

mod board;
mod imu;

use defmt::{error, info, warn};
use embassy_executor::Spawner;
use embassy_time::{Instant, Timer};
use {defmt_rtt as _, panic_probe as _};

use board::Board;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(board::clock_config());

    // Core peripherals (SCB, DWT, ...) belong to cortex-m, not embassy.
    // `take()` returns Some only the first time, so this can't be done twice.
    let mut cp = cortex_m::Peripherals::take().unwrap();
    // Instruction cache only. The data cache stays OFF until DMA buffers are
    // placed so cache coherency can't corrupt SPI transfers.
    cp.SCB.enable_icache();
    // DWT cycle counter: counts CPU clock cycles, used to verify SYSCLK.
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();

    let clocks = embassy_stm32::rcc::clocks(&p.RCC);
    info!("clocks: {}", clocks);

    // board owns every peripheral now; p is used up.
    let mut board = Board::new(p);
    info!("COA firmware up");

    match imu::check_whoami(&mut board.imu_spi).await {
        Ok(()) => info!("IMU: WHO_AM_I ok (0x73)"),
        Err(e) => error!("IMU: WHO_AM_I failed: {}", e),
    }

    loop {
        let c0 = cortex_m::peripheral::DWT::cycle_count();
        Timer::after_millis(500).await;
        let c1 = cortex_m::peripheral::DWT::cycle_count();
        board.led_status.toggle();

        // CPU cycles in 500 ms of embassy-time. wrapping_sub: CYCCNT is
        // 32-bit and wraps every ~19.9 s at 216 MHz.
        let measured_hz = c1.wrapping_sub(c0) * 2;
        let err_ppm =
            (measured_hz as i64 - board::SYSCLK_HZ as i64) * 1_000_000 / board::SYSCLK_HZ as i64;
        if err_ppm.abs() > 1000 {
            warn!("SYSCLK check: {} Hz ({} ppm)", measured_hz, err_ppm);
        } else {
            info!(
                "uptime {} us, SYSCLK {} Hz ({} ppm)",
                Instant::now().as_micros(),
                measured_hz,
                err_ppm
            );
        }
    }
}
