//! Timer-alarm load, to measure what embassy-time alarms cost the IMU wake.

use core::sync::atomic::Ordering;

use embassy_stm32::gpio::Output;
use embassy_time::{Instant, Timer};

use crate::imu;

/// false: alarms drift against INT1. true: alarms locked to the INT1 phase.
const PHASE_LOCKED: bool = false;
const STEP_US: u64 = 200;
/// Phase-locked: no alarm within this of an INT1 edge.
const GUARD_US: u64 = 100;

#[embassy_executor::task]
pub async fn timer_load_task(mut pin: Output<'static>, period_us: u32) {
    if PHASE_LOCKED {
        locked(&mut pin, u64::from(period_us)).await
    } else {
        free(&mut pin).await
    }
}

async fn free(pin: &mut Output<'static>) -> ! {
    loop {
        Timer::after_micros(STEP_US).await;
        pin.toggle();
    }
}

/// Last IMU wake as a full µs timestamp, rebuilt from its low 32 bits.
fn last_wake_us() -> u64 {
    let now = Instant::now().as_micros();
    let low = imu::LAST_WAKE_US.load(Ordering::Relaxed);
    now - u64::from((now as u32).wrapping_sub(low))
}

async fn locked(pin: &mut Output<'static>, period_us: u64) -> ! {
    let mut base = last_wake_us();
    loop {
        let mut t = base + GUARD_US;
        while t < base + period_us - GUARD_US {
            Timer::at(Instant::from_micros(t)).await;
            pin.toggle();
            t += STEP_US;
        }
        // Resync after the next INT1; keep the prediction if the IMU stopped.
        base += period_us;
        Timer::at(Instant::from_micros(base + GUARD_US)).await;
        let wake = last_wake_us();
        if wake + period_us / 2 > base {
            base = wake;
        }
    }
}
