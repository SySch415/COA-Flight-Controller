//! Sample and status stream on USART3.

use core::sync::atomic::{AtomicU32, Ordering};

use common::ImuSample;
use common::packet::{
    DUMP_END_FRAME_LEN, LOG_STATE_DUMPING, PAGE_FRAME_LEN, SAMPLE_FRAME_LEN, STATUS_FRAME_LEN,
    Status, encode_dump_end, encode_page, encode_sample, encode_status,
};
use embassy_futures::select::{Either, select};
use embassy_stm32::mode::Async;
use embassy_stm32::usart::UartTx;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, with_deadline, with_timeout};

use crate::imu;
use crate::logger::{self, DumpItem};

/// ≈ 68 ms at 945 Hz.
const DEPTH: usize = 64;

/// Frame airtime 0.3–0.5 ms.
const TX_TIMEOUT: Duration = Duration::from_millis(5);
/// Page frame airtime 2.9 ms.
const PAGE_TX_TIMEOUT: Duration = Duration::from_millis(10);

const STATUS_PERIOD: Duration = Duration::from_secs(1);

/// Producer uses try_send only.
pub static SAMPLES: Channel<CriticalSectionRawMutex, ImuSample, DEPTH> = Channel::new();

/// Channel full.
pub static DROPS: AtomicU32 = AtomicU32::new(0);
/// Failed or timed-out writes.
pub static TX_ERRORS: AtomicU32 = AtomicU32::new(0);

async fn send(tx: &mut UartTx<'static, Async>, frame: &[u8], timeout: Duration) {
    match with_timeout(timeout, tx.write(frame)).await {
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
        log_imu_hwm: logger::LOG_IMU_HWM.load(Ordering::Relaxed),
        log_imu_gaps: logger::IMU.stats.gaps.load(Ordering::Relaxed),
        log_baro_drops: logger::BARO.stats.drops.load(Ordering::Relaxed),
        log_baro_hwm: logger::LOG_BARO_HWM.load(Ordering::Relaxed),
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
    let mut page_frame = [0u8; PAGE_FRAME_LEN];
    let mut end_frame = [0u8; DUMP_END_FRAME_LEN];
    let mut next_status = Instant::now() + STATUS_PERIOD;

    loop {
        // Bounded so status still goes out if the IMU stops. Dump items win a tie.
        match with_deadline(
            next_status,
            select(logger::DUMP.receive(), SAMPLES.receive()),
        )
        .await
        {
            Ok(Either::First(DumpItem::Page(page, data))) => {
                let n = encode_page(page, &data, &mut page_frame);
                send(&mut tx, &page_frame[..n], PAGE_TX_TIMEOUT).await;
                // Samples are not streamed during a dump; don't let them count as drops.
                while SAMPLES.try_receive().is_ok() {}
            }
            Ok(Either::First(DumpItem::End(pages))) => {
                let n = encode_dump_end(pages, &mut end_frame);
                send(&mut tx, &end_frame[..n], TX_TIMEOUT).await;
            }
            Ok(Either::Second(sample)) => {
                if logger::LOG_STATE.load(Ordering::Relaxed) != LOG_STATE_DUMPING {
                    let n = encode_sample(&sample, &mut sample_frame);
                    send(&mut tx, &sample_frame[..n], TX_TIMEOUT).await;
                }
            }
            Err(_) => {}
        }

        if Instant::now() >= next_status {
            // Skip missed slots instead of bursting.
            next_status += STATUS_PERIOD;
            if next_status < Instant::now() {
                next_status = Instant::now() + STATUS_PERIOD;
            }
            let n = encode_status(&status(freq_fine), &mut status_frame);
            send(&mut tx, &status_frame[..n], TX_TIMEOUT).await;
        }
    }
}
