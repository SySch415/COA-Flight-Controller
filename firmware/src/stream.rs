//! Sample stream: imu_task -> Channel -> stream_task -> USART3 (ST-LINK VCP).

use core::sync::atomic::{AtomicU32, Ordering};

use common::ImuSample;
use common::packet::{SAMPLE_FRAME_LEN, encode_sample};
use embassy_stm32::mode::Async;
use embassy_stm32::usart::UartTx;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, with_timeout};

/// 64 samples ≈ 68 ms of slack at 945 Hz for the low-priority consumer.
const DEPTH: usize = 64;

/// One frame takes ~0.3 ms at 921600 baud.
const TX_TIMEOUT: Duration = Duration::from_millis(5);

/// imu_task -> stream_task. try_send only: the producer never waits.
pub static SAMPLES: Channel<CriticalSectionRawMutex, ImuSample, DEPTH> = Channel::new();

/// Samples dropped because the channel was full.
pub static DROPS: AtomicU32 = AtomicU32::new(0);
/// UART writes that failed or timed out.
pub static TX_ERRORS: AtomicU32 = AtomicU32::new(0);

/// Low-priority consumer: one framed packet per sample.
#[embassy_executor::task]
pub async fn stream_task(mut tx: UartTx<'static, Async>) {
    let mut frame = [0u8; SAMPLE_FRAME_LEN];
    loop {
        // No timeout: no samples means imu_task is stalled, and it counts that itself.
        let sample = SAMPLES.receive().await;
        let n = encode_sample(&sample, &mut frame);

        match with_timeout(TX_TIMEOUT, tx.write(&frame[..n])).await {
            Ok(Ok(())) => {}
            _ => {
                TX_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}
