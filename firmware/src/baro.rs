//! Baro sampling on the P2 executor.

use core::sync::atomic::{AtomicU32, Ordering};

use common::bmp581::Bmp581;
use common::{BaroSample, WakeStats};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::mode::Async;
use embassy_time::{Duration, Instant, with_deadline};

use crate::{board::BaroSpi, logger};

/// ODR 50.056 Hz (`bmp581::ODR_50HZ`).
const PERIOD_US: u32 = 19_978;
/// 3 periods; ODR is only ±10 %.
const INT_TIMEOUT: Duration = Duration::from_millis(60);

pub static INT_TIMEOUTS: AtomicU32 = AtomicU32::new(0);
/// Failed or timed-out reads.
pub static READ_ERRORS: AtomicU32 = AtomicU32::new(0);

pub static WAKE: WakeStats = WakeStats::new();

#[embassy_executor::task]
pub async fn baro_task(mut baro: Bmp581<BaroSpi>, mut int: ExtiInput<'static, Async>) {
    let mut prev_wake: Option<u64> = None;
    let mut deadline = Instant::now() + INT_TIMEOUT;
    let mut seq: u32 = 0;

    loop {
        if with_deadline(deadline, int.wait_for_rising_edge())
            .await
            .is_err()
        {
            INT_TIMEOUTS.fetch_add(1, Ordering::Relaxed);
            deadline += INT_TIMEOUT;
            continue;
        }
        let t_wake = Instant::now();

        deadline = t_wake + INT_TIMEOUT;

        WAKE.record(&mut prev_wake, t_wake.as_micros(), PERIOD_US);

        seq = seq.wrapping_add(1);

        match with_deadline(deadline, baro.read()).await {
            Ok(Ok(raw)) => {
                let sample = BaroSample {
                    seq,
                    t_us: t_wake.as_micros(),
                    raw,
                };

                logger::try_push(&logger::BARO, &logger::BARO_STATS, sample);
            }
            _ => {
                READ_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}
