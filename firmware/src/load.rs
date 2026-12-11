//! Dummy CPU load for preemption testing

use core::hint::black_box;

use embassy_futures::yield_now;
use embassy_time::{Duration, Instant};

/// Busy time between yields; bounds how long stream_task waits for the CPU.
const CHUNK: Duration = Duration::from_micros(200);

#[embassy_executor::task]
pub async fn load_task() {
    let mut x: u32 = 1;
    loop {
        let end = Instant::now() + CHUNK;
        while Instant::now() < end {
            x = black_box(x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223));
        }
        yield_now().await;
    }
}
