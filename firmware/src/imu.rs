//! LSM6DSV320X access.

use core::sync::atomic::{AtomicU32, Ordering};

use common::spike::SpikeDetector;
use common::{ImuSample, WakeStats};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::Output;
use embassy_stm32::mode::Async;
use embassy_time::{Delay, Duration, Instant, with_timeout};
use embedded_hal_async::spi::SpiDevice;
use lsm::prelude::*;
use lsm6dsv320x_rs::asynchronous as lsm;

use crate::board::ImuSpi;
use crate::{logger, stream};

/// Max time for one read (normally ~30 µs).
const READ_TIMEOUT: Duration = Duration::from_millis(5);

/// Max time for the whole configuration sequence.
const CONFIG_TIMEOUT: Duration = Duration::from_millis(50);

/// Max wait for INT1: ~5 sample periods at 960 Hz.
const INT1_TIMEOUT: Duration = Duration::from_millis(5);

/// INT1 rising edges seen. Written by imu_task, read by lower priorities.
pub static INT1_EDGES: AtomicU32 = AtomicU32::new(0);
/// INT1 waits that timed out (IMU stopped or unwired).
pub static INT1_TIMEOUTS: AtomicU32 = AtomicU32::new(0);

pub static WAKE: WakeStats = WakeStats::new();

/// Phase reference for `timer-load`.
#[cfg(feature = "timer-load")]
pub static LAST_WAKE_US: AtomicU32 = AtomicU32::new(0);

#[derive(Debug, defmt::Format)]
pub enum ImuError {
    /// SPI error.
    Bus,
    /// Transfer took too long.
    Timeout,
    /// Wrong WHO_AM_I. 0xFF: MISO floating. 0x00: MISO stuck low.
    WrongId(u8),
    /// Software reset never completed.
    ResetStuck,
    /// Driver refused: register state inconsistent with the request.
    InvalidConfig,
    /// Register bank switch failed.
    MemBank,
    /// Driver rejected a value.
    Unexpected,
}

/// Lets `?` convert driver errors into ImuError.
impl<E> From<lsm::Error<E>> for ImuError {
    fn from(e: lsm::Error<E>) -> Self {
        match e {
            lsm::Error::Bus(_) => ImuError::Bus,
            lsm::Error::HwNoResponse => ImuError::ResetStuck,
            lsm::Error::InvalidConfiguration => ImuError::InvalidConfig,
            lsm::Error::FailedToReadMemBank | lsm::Error::FailedToSetMemBank(_) => {
                ImuError::MemBank
            }
            lsm::Error::UnexpectedValue => ImuError::Unexpected,
        }
    }
}

/// Check WHO_AM_I (0x0F) reads 0x73.
pub async fn check_whoami(spi: &mut ImuSpi) -> Result<(), ImuError> {
    let mut sensor = lsm::Lsm6dsv320x::new_spi(spi, Delay);

    let id = match with_timeout(READ_TIMEOUT, sensor.device_id_get()).await {
        Err(_) => return Err(ImuError::Timeout),
        Ok(Err(_)) => return Err(ImuError::Bus),
        Ok(Ok(id)) => id,
    };

    if id == lsm::ID {
        Ok(())
    } else {
        Err(ImuError::WrongId(id))
    }
}

/// M1 config: ±2000 dps, ±16 g, 960 Hz, gyro data-ready pulsed on INT1.
/// Returns INTERNAL_FREQ_FINE: ODR deviation from nominal, 0.13 % per LSB.
pub async fn configure(spi: &mut ImuSpi) -> Result<i8, ImuError> {
    check_whoami(spi).await?;

    let mut sensor = lsm::Lsm6dsv320x::new_spi(spi, Delay);
    // Last step started, logged on failure.
    let mut step: u8 = 0;

    // One future, so a single timeout covers every step.
    let sequence = async {
        // Reset to defaults (sensors off).
        step = 1;
        sensor.sw_reset().await?;

        // SPI only: disable I2C/I3C.
        step = 2;
        sensor.ui_i2c_i3c_mode_set(UiI2cI3cMode::Disable).await?;

        // Multi-byte reads step through registers.
        step = 3;
        sensor.auto_increment_set(1).await?;
        // Don't update output registers mid-read.
        step = 4;
        sensor.block_data_update_set(1).await?;

        step = 5;
        sensor.gy_full_scale_set(GyFullScale::_2000dps).await?;
        step = 6;
        sensor.xl_full_scale_set(XlFullScale::_16g).await?;

        // Pulsed, not latched: a missed sample can't leave INT1 stuck high.
        step = 7;
        sensor.data_ready_mode_set(DataReadyMode::Pulsed).await?;
        // Gyro data-ready only: one edge per sample.
        let route = PinInt1Route {
            drdy_g: 1,
            ..Default::default()
        };
        step = 8;
        sensor.pin_int1_route_set(&route).await?;

        // Enable sensors last.
        step = 9;
        sensor
            .xl_setup(DataRate::_960hz, XlMode::HighPerformance)
            .await?;
        step = 10;
        sensor
            .gy_setup(DataRate::_960hz, GyMode::HighPerformance)
            .await?;

        // Factory-measured ODR error of this chip's internal oscillator.
        step = 11;
        let freq_fine = sensor.odr_cal_reg_get().await?;

        Ok::<i8, ImuError>(freq_fine)
    };

    let result = with_timeout(CONFIG_TIMEOUT, sequence)
        .await
        .map_err(|_| ImuError::Timeout)
        .and_then(|r| r);
    if let Err(e) = &result {
        defmt::error!("IMU: configure step {} failed: {}", step, e);
    }
    result
}

/// SPI read command for CTRL1 (0x10): bit 7 set = read.
const CTRL_BURST_CMD: u8 = 0x80 | 0x10;
/// Command byte + CTRL1..CTRL8 (0x10..0x17).
const CTRL_BURST_LEN: usize = 9;

/// CTRL1 (accel ODR/mode), CTRL2 (gyro ODR/mode), CTRL6 (gyro FS/LPF1),
/// CTRL8 (accel FS/LPF2): the log header's `imu_config`. One burst; needs
/// auto-increment (set by `configure`). Expected after M1 config: 09 09 0C 03.
pub async fn config_regs(spi: &mut ImuSpi) -> Result<[u8; 4], ImuError> {
    let mut buf = [0u8; CTRL_BURST_LEN];
    buf[0] = CTRL_BURST_CMD;
    with_timeout(READ_TIMEOUT, spi.transfer_in_place(&mut buf))
        .await
        .map_err(|_| ImuError::Timeout)?
        .map_err(|_| ImuError::Bus)?;
    // buf[n] = register 0x10 + n - 1
    Ok([buf[1], buf[2], buf[6], buf[8]])
}

/// SPI read command for OUT_TEMP_L (0x20): bit 7 set = read.
const BURST_CMD: u8 = 0x80 | 0x20;
/// Command byte + 14 data bytes (temp, gyro XYZ, accel XYZ).
const BURST_LEN: usize = 15;

/// Burst reads that failed or timed out.
pub static READ_ERRORS: AtomicU32 = AtomicU32::new(0);
/// Longest burst read since main last cleared it, µs.
pub static READ_US_MAX: AtomicU32 = AtomicU32::new(0);

/// Reads longer than this count as long: warns before the read can reach
/// the DRDY falling edge (65 µs after INT1).
const LONG_READ_US: u32 = 40;
/// Reads longer than `LONG_READ_US`.
pub static LONG_READS: AtomicU32 = AtomicU32::new(0);
/// Single-sample outliers seen by `SpikeDetector` (bench diagnostics).
pub static SPIKES: AtomicU32 = AtomicU32::new(0);
/// One 14-byte burst from 0x20: temperature, gyro XYZ, accel XYZ.
/// Returns (temp, gyro, accel) in raw counts.
async fn read_burst(spi: &mut ImuSpi) -> Result<(i16, [i16; 3], [i16; 3]), ImuError> {
    // Byte 0 goes out as the command; bytes 1..15 come back as data.
    let mut buf = [0u8; BURST_LEN];
    buf[0] = BURST_CMD;

    with_timeout(READ_TIMEOUT, spi.transfer_in_place(&mut buf))
        .await
        .map_err(|_| ImuError::Timeout)?
        .map_err(|_| ImuError::Bus)?;

    // Little-endian i16 at byte offset i.
    let word = |i: usize| i16::from_le_bytes([buf[i], buf[i + 1]]);
    Ok((
        word(1),
        [word(3), word(5), word(7)],
        [word(9), word(11), word(13)],
    ))
}

/// High-priority IMU loop: one burst read per INT1 data-ready pulse.
/// `period_us`: expected sample period, from `common::period_us(freq_fine)`.
#[embassy_executor::task]
pub async fn imu_task(
    mut spi: ImuSpi,
    mut int1: ExtiInput<'static, Async>,
    mut t_start: Output<'static>,
    mut t_end: Output<'static>,
    period_us: u32,
) {
    let mut seq: u32 = 0;
    let mut prev_wake: Option<u64> = None;
    let mut spikes = SpikeDetector::new();

    loop {
        if with_timeout(INT1_TIMEOUT, int1.wait_for_rising_edge())
            .await
            .is_err()
        {
            INT1_TIMEOUTS.fetch_add(1, Ordering::Relaxed);
            continue;
        }

        t_start.set_high();
        let t_wake = Instant::now();
        let result = read_burst(&mut spi).await;
        let read_us = t_wake.elapsed().as_micros() as u32;
        t_start.set_low();
        t_end.toggle();

        INT1_EDGES.fetch_add(1, Ordering::Relaxed);
        READ_US_MAX.fetch_max(read_us, Ordering::Relaxed);
        if read_us > LONG_READ_US {
            LONG_READS.fetch_add(1, Ordering::Relaxed);
        }

        WAKE.record(&mut prev_wake, t_wake.as_micros(), period_us);
        #[cfg(feature = "timer-load")]
        LAST_WAKE_US.store(t_wake.as_micros() as u32, Ordering::Relaxed);

        // failed read leaves a gap
        seq = seq.wrapping_add(1);

        match result {
            Ok((temp, gyro, accel)) => {
                let sample = ImuSample {
                    seq,
                    t_us: t_wake.as_micros(),
                    temp,
                    gyro,
                    accel,
                };
                // Full channel
                if stream::SAMPLES.try_send(sample).is_err() {
                    stream::DROPS.fetch_add(1, Ordering::Relaxed);
                }
                logger::IMU.try_push(sample);
                if spikes.push(sample).is_some() {
                    SPIKES.fetch_add(1, Ordering::Relaxed);
                }
            }
            Err(_) => {
                READ_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}
