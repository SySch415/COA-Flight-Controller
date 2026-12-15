//! Baro sampling on the P2 executor.

use core::sync::atomic::{AtomicU32, Ordering};

use common::WakeStats;
use common::bmp581::Bmp581;
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::mode::Async;
use embassy_time::{Duration, Instant, with_timeout};

use crate::board::BaroSpi;

/// ODR 50.056 Hz (`bmp581::ODR_50HZ`).
const PERIOD_US: u32 = 19_978;
/// 3 periods; ODR is only ±10 %.
const INT_TIMEOUT: Duration = Duration::from_millis(60);
/// 7-byte read is ~10 µs at 6.75 MHz.
const READ_TIMEOUT: Duration = Duration::from_millis(2);

pub static INT_TIMEOUTS: AtomicU32 = AtomicU32::new(0);
/// Failed or timed-out reads.
pub static READ_ERRORS: AtomicU32 = AtomicU32::new(0);

pub static WAKE: WakeStats = WakeStats::new();

#[embassy_executor::task]
pub async fn baro_task(mut baro: Bmp581<BaroSpi>, mut int: ExtiInput<'static, Async>) {
    let mut prev_wake: Option<u64> = None;

    loop {
        if with_timeout(INT_TIMEOUT, int.wait_for_rising_edge())
            .await
            .is_err()
        {
            INT_TIMEOUTS.fetch_add(1, Ordering::Relaxed);
            continue;
        }
        let t_wake = Instant::now();

        WAKE.record(&mut prev_wake, t_wake.as_micros(), PERIOD_US);

        match with_timeout(READ_TIMEOUT, baro.read()).await {
            Ok(Ok(_raw)) => {} // logger channel in step 5
            _ => {
                READ_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}
