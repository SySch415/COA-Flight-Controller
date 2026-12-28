//! Sample and status stream on USART3.

use core::sync::atomic::{AtomicU32, Ordering};

use common::ImuSample;
use common::packet::{SAMPLE_FRAME_LEN, STATUS_FRAME_LEN, Status, encode_sample, encode_status};
use embassy_stm32::mode::Async;
use embassy_stm32::usart::UartTx;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, with_deadline, with_timeout};

use crate::imu;
use crate::logger;

/// ≈ 68 ms at 945 Hz.
const DEPTH: usize = 64;

/// Frame airtime 0.3–0.5 ms.
const TX_TIMEOUT: Duration = Duration::from_millis(5);

const STATUS_PERIOD: Duration = Duration::from_secs(1);

/// Producer uses try_send only.
pub static SAMPLES: Channel<CriticalSectionRawMutex, ImuSample, DEPTH> = Channel::new();

/// Channel full.
pub static DROPS: AtomicU32 = AtomicU32::new(0);
/// Failed or timed-out writes.
pub static TX_ERRORS: AtomicU32 = AtomicU32::new(0);

async fn send(tx: &mut UartTx<'static, Async>, frame: &[u8]) {
    match with_timeout(TX_TIMEOUT, tx.write(frame)).await {
        Ok(Ok(())) => {}
        _ => {
            TX_ERRORS.fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// Resets the maxima.
fn status(freq_fine: i8) -> Status {
    Status {
        t_us: Instant::now().as_micros() as u32,
        int1_edges: imu::INT1_EDGES.load(Ordering::Relaxed),
        int1_timeouts: imu::INT1_TIMEOUTS.load(Ordering::Relaxed),
        read_errors: imu::READ_ERRORS.load(Ordering::Relaxed),
        gaps: imu::WAKE.gaps.load(Ordering::Relaxed),
        drops: DROPS.load(Ordering::Relaxed),
        tx_errors: TX_ERRORS.load(Ordering::Relaxed),
        read_us_max: imu::READ_US_MAX.swap(0, Ordering::Relaxed),
        dt_us_max: imu::WAKE.dt_us_max.swap(0, Ordering::Relaxed),
        log_imu_drops: logger::IMU.stats.drops.load(Ordering::Relaxed),
        log_imu_hwm: logger::IMU.stats.hwm.swap(0, Ordering::Relaxed),
        log_imu_gaps: logger::IMU.stats.gaps.load(Ordering::Relaxed),
        log_baro_drops: logger::BARO.stats.drops.load(Ordering::Relaxed),
        log_baro_hwm: logger::BARO.stats.hwm.swap(0, Ordering::Relaxed),
        log_baro_gaps: logger::BARO.stats.gaps.load(Ordering::Relaxed),
        freq_fine,
        log_state: logger::LOG_STATE.load(Ordering::Relaxed),
        log_page: logger::LOG_PAGE.load(Ordering::Relaxed),
        cmd_count: logger::CMD_CNT.load(Ordering::Relaxed),
        last_cmd: logger::LAST_CMD.load(Ordering::Relaxed),
        last_result: logger::LAST_RESULT.load(Ordering::Relaxed),
    }
}

#[embassy_executor::task]
pub async fn stream_task(mut tx: UartTx<'static, Async>, freq_fine: i8) {
    let mut sample_frame = [0u8; SAMPLE_FRAME_LEN];
    let mut status_frame = [0u8; STATUS_FRAME_LEN];
    let mut next_status = Instant::now() + STATUS_PERIOD;

    loop {
        // Bounded so status still goes out if the IMU stops.
        if let Ok(sample) = with_deadline(next_status, SAMPLES.receive()).await {
            let n = encode_sample(&sample, &mut sample_frame);
            send(&mut tx, &sample_frame[..n]).await;
        }

        if Instant::now() >= next_status {
            // Skip missed slots instead of bursting.
            next_status += STATUS_PERIOD;
            if next_status < Instant::now() {
                next_status = Instant::now() + STATUS_PERIOD;
            }
            let n = encode_status(&status(freq_fine), &mut status_frame);
            send(&mut tx, &status_frame[..n]).await;
        }
    }
}
