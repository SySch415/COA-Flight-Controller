//! Sample channels into the logger. Producers: imu_task (P1), baro_task (P2). Consumer: logger_task (thread mode).

use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

use common::packet::{self, Command, RESULT_OK, RESULT_PENDING};
use common::w25q::{Error, PAGE_CNT, PAGE_LEN, W25q};
use common::{BaroSample, ImuSample, QueueStats};
use defmt::{Debug2Format, error, info, warn};
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, PanicRawMutex};
use embassy_sync::channel::Channel;
use embassy_time::{Delay, Duration, Instant, with_timeout};
use embedded_hal_async::spi::SpiDevice;

use common::log::{self, LogState, Reason, Record};

use crate::board::NorSpi;
use crate::{baro, imu};

/// ≈ 68 ms at 945 Hz.
const IMU_DEPTH: usize = 64;
/// 160 ms at 50 Hz.
const BARO_DEPTH: usize = 8;

/// ~5 IMU periods. Armed right after an IMU sample, so its alarm stays phase-locked to INT1.
const IMU_TIMEOUT: Duration = Duration::from_millis(5);

pub static IMU: Queue<ImuSample, IMU_DEPTH> = Queue::new();

pub static BARO: Queue<BaroSample, BARO_DEPTH> = Queue::new();

pub static COMMANDS: Channel<PanicRawMutex, Command, 4> = Channel::new();

#[allow(clippy::large_enum_variant)] // no heap
pub enum DumpItem {
    Page(u32, [u8; PAGE_LEN]),
    /// Pages 0..n were sent.
    End(u32),
}

pub static DUMP: Channel<PanicRawMutex, DumpItem, 2> = Channel::new();

pub static LOG_STATE: AtomicU8 = AtomicU8::new(0);
pub static CMD_CNT: AtomicU8 = AtomicU8::new(0);
pub static LAST_CMD: AtomicU8 = AtomicU8::new(0);
pub static LAST_RESULT: AtomicU8 = AtomicU8::new(0);
pub static LOG_PAGE: AtomicU32 = AtomicU32::new(0);
/// Queue high-water marks over the last second. `logger_task` is the only one that resets `stats.hwm`.
pub static LOG_IMU_HWM: AtomicU32 = AtomicU32::new(0);
pub static LOG_BARO_HWM: AtomicU32 = AtomicU32::new(0);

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

#[derive(Clone, Copy, defmt::Format)]
enum State {
    Unavailable,
    NeedsErase {
        dump_end: Option<u32>,
    },
    Ready {
        end: u32,
    },
    Full,
    Erasing {
        deadline: Instant,
        next_poll: Instant,
    },
    Logging {
        page: u32,
    },
    Dumping {
        next: u32,
        end: u32,
    },
}

struct Logger {
    nor: W25q<NorSpi>,
    header: Option<log::Header>,
    state: State,
    last_cmd: u8,
    cmd_count: u8,
    last_result: u8,
    buf: log::Page,
    next_status: Instant,
    reset_flags: u32,
    resume: State,
}

impl Logger {
    async fn handle(&mut self, cmd: Command, last_imu: Option<ImuSample>) {
        self.last_cmd = match cmd {
            Command::Erase => packet::CMD_ERASE,
            Command::Start => packet::CMD_START,
            Command::Stop => packet::CMD_STOP,
            Command::Dump => packet::CMD_DUMP,
        };
        match (cmd, self.state) {
            (Command::Erase, State::Ready { .. } | State::NeedsErase { .. } | State::Full) => {
                match self.nor.chip_erase().await {
                    Ok(()) => {
                        self.last_result = packet::RESULT_PENDING;
                        self.state = State::Erasing {
                            deadline: Instant::now() + Duration::from_secs(250),
                            next_poll: Instant::now() + Duration::from_millis(100),
                        };
                        info!("LOG: Erasing")
                    }
                    Err(e) => {
                        self.last_result = packet::RESULT_ERROR;
                        error!("LOG: Erase error -- {}", Debug2Format(&e))
                    }
                }
            }
            (Command::Start, State::Ready { end }) => {
                self.last_result = packet::RESULT_OK;
                self.buf.clear();
                self.state = State::Logging { page: end };
                info!("LOG: Logging");
                self.log(Record::Event {
                    seq: last_imu.map_or(0, |s| s.seq),
                    t_us: last_imu.map_or(0, |s| s.t_us as u32),
                    code: log::EVENT_START,
                    arg: self.reset_flags,
                })
                .await;
            }
            (Command::Stop, State::Logging { .. }) => {
                info!("LOG: Stopping");
                self.log(Record::Event {
                    seq: last_imu.map_or(0, |s| s.seq),
                    t_us: last_imu.map_or(0, |s| s.t_us as u32),
                    code: log::EVENT_STOP,
                    arg: 0,
                })
                .await;
                if !self.buf.is_empty()
                    && let State::Logging { page } = self.state
                {
                    self.flush(page).await;
                }
                if let State::Logging { page } = self.state {
                    self.state = State::Ready { end: page };
                }
                match self.state {
                    State::Ready { .. } | State::Full => self.last_result = packet::RESULT_OK,
                    _ => self.last_result = packet::RESULT_ERROR,
                }
            }
            (
                Command::Dump,
                State::Ready { end }
                | State::NeedsErase {
                    dump_end: Some(end),
                },
            ) => {
                info!("LOG: Dumping");
                self.resume = self.state;
                self.state = State::Dumping { next: 0, end };
                self.last_result = RESULT_PENDING;
            }
            (Command::Dump, State::Full) => {
                info!("LOG: Dumping");
                self.resume = self.state;
                self.state = State::Dumping {
                    next: 0,
                    end: PAGE_CNT,
                };
                self.last_result = RESULT_PENDING;
            }
            (Command::Stop, State::Dumping { .. }) => {
                self.state = self.resume;
                self.last_result = RESULT_OK;
            }
            (c, s) => {
                self.last_result = packet::RESULT_REJECTED;
                warn!("LOG: {} rejected in state {} ", Debug2Format(&c), s)
            }
        };
        self.cmd_count = self.cmd_count.wrapping_add(1);
    }

    async fn erase_step(&mut self) {
        let State::Erasing {
            deadline,
            next_poll,
        } = self.state
        else {
            return;
        };

        if Instant::now() < next_poll {
            return;
        }

        match self.nor.busy().await {
            Ok(true) => {
                if Instant::now() > deadline {
                    self.last_result = packet::RESULT_ERROR;
                    self.state = State::NeedsErase { dump_end: None };
                    error!("LOG: error -- past deadline");
                } else {
                    self.state = State::Erasing {
                        deadline,
                        next_poll: next_poll + Duration::from_millis(100),
                    };
                }
            }
            Ok(false) => {
                let Some(h) = self.header else {
                    self.state = State::NeedsErase { dump_end: None };
                    self.last_result = packet::RESULT_ERROR;
                    error!("LOG: no header to write");
                    return;
                };
                match write_header(&mut self.nor, &h).await {
                    Ok(log::LogState::Ready { end: 1 }) => {
                        self.last_result = packet::RESULT_OK;
                        self.state = State::Ready { end: 1 };
                        info!("LOG: Erased");
                    }
                    Ok(s) => {
                        self.state = State::NeedsErase { dump_end: None };
                        self.last_result = packet::RESULT_ERROR;
                        error!("LOG: header check failed -- {}", Debug2Format(&s));
                    }
                    Err(e) => {
                        self.state = State::NeedsErase { dump_end: None };
                        self.last_result = packet::RESULT_ERROR;
                        error!("LOG: header write error -- {}", Debug2Format(&e));
                    }
                }
            }
            Err(e) => {
                self.state = State::NeedsErase { dump_end: None };
                self.last_result = packet::RESULT_ERROR;
                error!("LOG: error -- {}", Debug2Format(&e));
            }
        }
    }

    /// One page per pass, only when the consumer has room, so the loop never waits on it.
    async fn dump_step(&mut self) {
        let State::Dumping { next, end } = self.state else {
            return;
        };

        if next == end {
            if DUMP.try_send(DumpItem::End(end)).is_ok() {
                self.state = self.resume;
                self.last_result = packet::RESULT_OK;
                info!("LOG: Dumped {} pages", end);
            }
            return;
        }

        if DUMP.is_full() {
            return;
        }

        let mut page = [0u8; PAGE_LEN];
        match self.nor.read(next * PAGE_LEN as u32, &mut page).await {
            Ok(()) => {
                // Only this task sends, so the room checked above is still there.
                let _ = DUMP.try_send(DumpItem::Page(next, page));
                self.state = State::Dumping {
                    next: next + 1,
                    end,
                };
            }
            Err(e) => {
                self.state = State::Unavailable;
                self.last_result = packet::RESULT_ERROR;
                error!(
                    "LOG: dump read error at page {} -- {}",
                    next,
                    Debug2Format(&e)
                );
            }
        }
    }

    /// Writes `buf` to `page`. The previous program normally finished ~7 ms ago,
    /// so the bounded wait only waits if the chip is failing.
    async fn flush(&mut self, page: u32) {
        let res = async {
            self.nor.wait_ready(&mut Delay, 100, 50).await?;
            self.nor
                .page_program(page * PAGE_LEN as u32, self.buf.bytes())
                .await
        }
        .await;
        self.buf.clear();
        match res {
            Ok(()) if page + 1 == PAGE_CNT => {
                self.state = State::Full;
                info!("LOG: Full");
            }
            Ok(()) => self.state = State::Logging { page: page + 1 },
            Err(e) => {
                self.state = State::Unavailable;
                error!("LOG: page {} program error -- {}", page, Debug2Format(&e));
            }
        }
    }

    fn publish(&self) {
        let (code, page) = match self.state {
            State::Ready { end } => (packet::LOG_STATE_READY, end),
            State::Full => (packet::LOG_STATE_FULL, PAGE_CNT),
            State::Unavailable => (packet::LOG_STATE_UNAVAILABLE, 0),
            State::NeedsErase { .. } => (packet::LOG_STATE_NEEDS_ERASE, 0),
            State::Erasing { .. } => (packet::LOG_STATE_ERASING, 0),
            State::Logging { page } => (packet::LOG_STATE_LOGGING, page),
            State::Dumping { next, .. } => (packet::LOG_STATE_DUMPING, next),
        };

        LOG_STATE.store(code, Ordering::Relaxed);
        LOG_PAGE.store(page, Ordering::Relaxed);
        CMD_CNT.store(self.cmd_count, Ordering::Relaxed);
        LAST_CMD.store(self.last_cmd, Ordering::Relaxed);
        LAST_RESULT.store(self.last_result, Ordering::Relaxed);
    }

    async fn log(&mut self, rec: Record) {
        let State::Logging { page } = self.state else {
            return;
        };

        if !self.buf.push(&rec) {
            self.flush(page).await;
            self.buf.push(&rec);
        }
    }

    async fn status_step(&mut self, last: Option<ImuSample>) {
        if Instant::now() < self.next_status {
            return;
        }

        self.next_status += Duration::from_secs(1);
        let imu_hwm = IMU.stats.hwm.swap(0, Ordering::Relaxed);
        LOG_IMU_HWM.store(imu_hwm, Ordering::Relaxed);
        let baro_hwm = BARO.stats.hwm.swap(0, Ordering::Relaxed);
        LOG_BARO_HWM.store(baro_hwm, Ordering::Relaxed);

        let State::Logging { .. } = self.state else {
            return;
        };

        let status = log::Status {
            seq: last.map_or(0, |s| s.seq),
            t_us: Instant::now().as_micros() as u32,
            imu_temp: last.map_or(0, |s| s.temp),
            int1_timeouts: imu::INT1_TIMEOUTS.load(Ordering::Relaxed),
            imu_read_errors: imu::READ_ERRORS.load(Ordering::Relaxed),
            imu_drops: IMU.stats.drops.load(Ordering::Relaxed),
            baro_errors: baro::READ_ERRORS
                .load(Ordering::Relaxed)
                .wrapping_add(baro::INT_TIMEOUTS.load(Ordering::Relaxed)),
            baro_drops: BARO.stats.drops.load(Ordering::Relaxed),
            flash_errors: 0,
            imu_hwm: imu_hwm as u16,
            baro_hwm: baro_hwm as u16,
        };

        self.log(Record::Status(status)).await;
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

async fn write_header<SPI: SpiDevice>(
    nor: &mut W25q<SPI>,
    h: &log::Header,
) -> Result<log::LogState, Error<SPI::Error>> {
    nor.page_program(0, &h.encode()).await?;
    nor.wait_ready(&mut Delay, 100, 50).await?;
    boot_state(nor, h).await
}

/// Drains both channels and counts seq gaps;
/// `header`: None if a config read-back failed. `boot`: None if the NOR is unusable.
#[embassy_executor::task]
pub async fn logger_task(
    main_nor: W25q<NorSpi>,
    main_header: Option<log::Header>,
    main_boot: Option<log::LogState>,
    reset_flags: u32,
) {
    let mut prev_imu = None;
    let mut prev_baro = None;
    let init_state = match (main_header, main_boot) {
        (Some(_), Some(LogState::Ready { end })) => State::Ready { end },
        (Some(_), Some(LogState::Full)) => State::Full,
        (Some(_), Some(LogState::NeedsErase(Reason::Mismatch { end }))) => State::NeedsErase {
            dump_end: Some(end),
        },
        (Some(_), Some(LogState::NeedsErase(_))) => State::NeedsErase { dump_end: None },
        (_, _) => State::Unavailable,
    };

    let mut logger = Logger {
        nor: main_nor,
        header: main_header,
        state: init_state,
        last_cmd: 0,
        cmd_count: 0,
        last_result: packet::RESULT_NONE,
        buf: log::Page::new(),
        next_status: Instant::now() + Duration::from_secs(1),
        reset_flags,
        resume: init_state,
    };

    loop {
        // IMU paces the loop; baro is drained alongside.
        if let Ok(s) = with_timeout(IMU_TIMEOUT, IMU.receive()).await {
            IMU.stats.record_recv(&mut prev_imu, &s);
            logger.log(Record::from_imu(&s)).await;
        }
        while let Some(s) = BARO.try_receive() {
            BARO.stats.record_recv(&mut prev_baro, &s);
            logger.log(Record::from_baro(&s)).await;
        }

        if let Ok(cmd) = COMMANDS.try_receive() {
            logger.handle(cmd, prev_imu).await;
        }
        logger.erase_step().await;
        logger.dump_step().await;
        logger.status_step(prev_imu).await;
        logger.publish();
    }
}
