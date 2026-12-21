//! Sample channels into the logger. Producers: imu_task (P1), baro_task (P2). Consumer: logger_task (thread mode).

use common::packet::Command;
use common::w25q::{Error, PAGE_CNT, PAGE_LEN, W25q};
use common::{BaroSample, ImuSample, QueueStats};
use defmt::{Debug2Format, info};
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, PanicRawMutex};
use embassy_sync::channel::Channel;
use embassy_time::{Duration, with_timeout};
use embedded_hal_async::spi::SpiDevice;

use common::log;

use crate::board::NorSpi;

/// ≈ 68 ms at 945 Hz.
const IMU_DEPTH: usize = 64;
/// 160 ms at 50 Hz.
const BARO_DEPTH: usize = 8;

/// ~5 IMU periods. Armed right after an IMU sample, so its alarm stays phase-locked to INT1.
const IMU_TIMEOUT: Duration = Duration::from_millis(5);

pub static IMU: Queue<ImuSample, IMU_DEPTH> = Queue::new();

pub static BARO: Queue<BaroSample, BARO_DEPTH> = Queue::new();

pub static COMMANDS: Channel<PanicRawMutex, Command, 4> = Channel::new();

pub struct Queue<T, const N: usize> {
    ch: Channel<CriticalSectionRawMutex, T, N>,
    pub stats: QueueStats,
}

impl<T, const N: usize> Queue<T, N> {
    pub const fn new() -> Self {
        Self {
            ch: Channel::new(),
            stats: QueueStats::new(),
        }
    }

    /// No block; a full channel counts a drop.
    pub fn try_push(&self, sample: T) {
        let sent = self.ch.try_send(sample).is_ok();
        self.stats.record_send(sent, self.ch.len());
    }

    pub async fn receive(&self) -> T {
        self.ch.receive().await
    }

    pub fn try_receive(&self) -> Option<T> {
        self.ch.try_receive().ok()
    }
}

pub async fn find_end<SPI: SpiDevice>(nor: &mut W25q<SPI>) -> Result<u32, Error<SPI::Error>> {
    let mut s = log::Search::new(PAGE_CNT);
    let mut buf = [0u8; PAGE_LEN];

    while let Some(p) = s.probe() {
        nor.read(p * PAGE_LEN as u32, &mut buf).await?;
        s.record(!log::is_erased(&buf));
    }
    Ok(s.end())
}

pub async fn boot_state<SPI: SpiDevice>(
    nor: &mut W25q<SPI>,
    current: &log::Header,
) -> Result<log::LogState, Error<SPI::Error>> {
    let mut page = [0u8; PAGE_LEN];
    nor.read(0, &mut page).await?;
    let end = find_end(nor).await?;

    Ok(log::classify(&page, end, PAGE_CNT, current))
}

/// Drains both channels and counts seq gaps;
/// `header`: None if a config read-back failed. `boot`: None if the NOR is unusable.
#[embassy_executor::task]
pub async fn logger_task(
    _nor: W25q<NorSpi>,
    _header: Option<log::Header>,
    _boot: Option<log::LogState>,
) {
    let mut prev_imu = None;
    let mut prev_baro = None;

    loop {
        // IMU paces the loop; baro is drained alongside.
        if let Ok(s) = with_timeout(IMU_TIMEOUT, IMU.receive()).await {
            IMU.stats.record_recv(&mut prev_imu, &s);
        }
        while let Some(s) = BARO.try_receive() {
            BARO.stats.record_recv(&mut prev_baro, &s);
        }

        if let Ok(cmd) = COMMANDS.try_receive() {
            info!("LOG: cmd {}", Debug2Format(&cmd));
        }
    }
}
