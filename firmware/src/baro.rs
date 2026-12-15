//! Baro sampling on the P2 executor.

use core::sync::atomic::{AtomicU32, Ordering};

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
/// Wakes more than 1.5 periods apart.
pub static GAPS: AtomicU32 = AtomicU32::new(0);
/// µs between wakes.
pub static DT_US_MAX: AtomicU32 = AtomicU32::new(0);
pub static DT_US_MIN: AtomicU32 = AtomicU32::new(u32::MAX);

#[embassy_executor::task]
pub async fn baro_task(mut baro: Bmp581<BaroSpi>, mut int: ExtiInput<'static, Async>) {
    let mut prev_wake: Option<Instant> = None;

    loop {
        if with_timeout(INT_TIMEOUT, int.wait_for_rising_edge())
            .await
            .is_err()
        {
            INT_TIMEOUTS.fetch_add(1, Ordering::Relaxed);
            continue;
        }
        let t_wake = Instant::now();

        if let Some(prev) = prev_wake {
            let dt_us = (t_wake - prev).as_micros() as u32;
            DT_US_MAX.fetch_max(dt_us, Ordering::Relaxed);
            DT_US_MIN.fetch_min(dt_us, Ordering::Relaxed);
            if common::is_gap(dt_us, PERIOD_US) {
                GAPS.fetch_add(1, Ordering::Relaxed);
            }
        }
        prev_wake = Some(t_wake);

        match with_timeout(READ_TIMEOUT, baro.read()).await {
            Ok(Ok(_raw)) => {} // logger channel in step 5
            _ => {
                READ_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}
