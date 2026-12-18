//! Sample channels into the logger. Producers: imu_task (P1), baro_task (P2). Consumer: logger_task (thread mode).

use common::{BaroSample, ImuSample, QueueStats};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, with_timeout};

/// ≈ 68 ms at 945 Hz.
const IMU_DEPTH: usize = 64;
/// 160 ms at 50 Hz.
const BARO_DEPTH: usize = 8;

/// ~5 IMU periods. Armed right after an IMU sample, so its alarm stays phase-locked to INT1.
const IMU_TIMEOUT: Duration = Duration::from_millis(5);

pub static IMU: Channel<CriticalSectionRawMutex, ImuSample, IMU_DEPTH> = Channel::new();
pub static IMU_STATS: QueueStats = QueueStats::new();

pub static BARO: Channel<CriticalSectionRawMutex, BaroSample, BARO_DEPTH> = Channel::new();
pub static BARO_STATS: QueueStats = QueueStats::new();

/// Never blocks: a full channel counts a drop.
pub fn try_push<T, const N: usize>(
    ch: &Channel<CriticalSectionRawMutex, T, N>,
    stats: &QueueStats,
    sample: T,
) {
    let sent = ch.try_send(sample).is_ok();
    stats.record_send(sent, ch.len());
}

/// Drains both channels and counts seq gaps. Becomes the NOR logger in step 5b.
#[embassy_executor::task]
pub async fn logger_task() {
    let mut prev_imu = None;
    let mut prev_baro = None;

    loop {
        // IMU paces the loop; baro is drained alongside.
        if let Ok(s) = with_timeout(IMU_TIMEOUT, IMU.receive()).await {
            IMU_STATS.record_recv(&mut prev_imu, &s);
        }
        while let Ok(s) = BARO.try_receive() {
            BARO_STATS.record_recv(&mut prev_baro, &s);
        }
    }
}
