//! LSM6DSV320X access.

use core::sync::atomic::{AtomicU32, Ordering};

use common::ImuSample;
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::Output;
use embassy_stm32::mode::Async;
use embassy_time::{Delay, Duration, Instant, Timer, with_timeout};
use embedded_hal_async::spi::SpiDevice;
use lsm::prelude::*;
use lsm6dsv320x_rs::asynchronous as lsm;

use crate::board::ImuSpi;
use crate::stream;

/// Max time for one read (normally ~75 µs).
const READ_TIMEOUT: Duration = Duration::from_millis(5);

/// Max time for the whole configuration sequence.
const CONFIG_TIMEOUT: Duration = Duration::from_millis(50);

/// Max wait for INT1: ~5 sample periods at 960 Hz.
const INT1_TIMEOUT: Duration = Duration::from_millis(5);

/// DEBUG: INT1 -> read start. Reads too close to data-ready corrupt accel z.
const READ_DELAY: Duration = Duration::from_micros(50);

/// INT1 rising edges seen. Written by imu_task, read by lower priorities.
pub static INT1_EDGES: AtomicU32 = AtomicU32::new(0);
/// INT1 waits that timed out (IMU stopped or unwired).
pub static INT1_TIMEOUTS: AtomicU32 = AtomicU32::new(0);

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
    /// Other driver error.
    Driver,
}

/// Lets `?` convert driver errors into ImuError.
impl<E> From<lsm::Error<E>> for ImuError {
    fn from(e: lsm::Error<E>) -> Self {
        match e {
            lsm::Error::Bus(_) => ImuError::Bus,
            lsm::Error::HwNoResponse => ImuError::ResetStuck,
            _ => ImuError::Driver,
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

    // One future, so a single timeout covers every step.
    let sequence = async {
        // Reset to defaults (sensors off).
        sensor.sw_reset().await?;

        // SPI only: disable I2C/I3C.
        sensor.ui_i2c_i3c_mode_set(UiI2cI3cMode::Disable).await?;

        // Multi-byte reads step through registers.
        sensor.auto_increment_set(1).await?;
        // Don't update output registers mid-read.
        sensor.block_data_update_set(1).await?;

        sensor.gy_full_scale_set(GyFullScale::_2000dps).await?;
        sensor.xl_full_scale_set(XlFullScale::_16g).await?;

        // Pulsed, not latched: a missed sample can't leave INT1 stuck high.
        sensor.data_ready_mode_set(DataReadyMode::Pulsed).await?;
        // Gyro data-ready only: one edge per sample.
        let route = PinInt1Route {
            drdy_g: 1,
            ..Default::default()
        };
        sensor.pin_int1_route_set(&route).await?;

        // Enable sensors last.
        sensor
            .xl_setup(DataRate::_960hz, XlMode::HighPerformance)
            .await?;
        sensor
            .gy_setup(DataRate::_960hz, GyMode::HighPerformance)
            .await?;

        // Factory-measured ODR error of this chip's internal oscillator.
        let freq_fine = sensor.odr_cal_reg_get().await?;

        Ok::<i8, ImuError>(freq_fine)
    };

    with_timeout(CONFIG_TIMEOUT, sequence)
        .await
        .map_err(|_| ImuError::Timeout)?
}

/// SPI read command for OUT_TEMP_L (0x20): bit 7 set = read.
const BURST_CMD: u8 = 0x80 | 0x20;
/// Command byte + 14 data bytes (temp, gyro XYZ, accel XYZ).
const BURST_LEN: usize = 15;

/// Burst reads that failed or timed out.
pub static READ_ERRORS: AtomicU32 = AtomicU32::new(0);
/// Longest burst read since main last cleared it, µs.
pub static READ_US_MAX: AtomicU32 = AtomicU32::new(0);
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

/// Gaps between samples longer than 1.5 periods (missed INT1 edges).
pub static GAPS: AtomicU32 = AtomicU32::new(0);
/// Longest time between two wakes since main last cleared it, µs.
pub static DT_US_MAX: AtomicU32 = AtomicU32::new(0);

/// High-priority IMU loop: one burst read per INT1 data-ready pulse.
/// `period_us`: expected sample period, from `common::period_us(freq_fine)`.
#[embassy_executor::task]
pub async fn imu_task(
    mut spi: ImuSpi,
    mut int1: ExtiInput<'static, Async>,
    mut t_start: Output<'static>,
    mut t_end: Output<'static>,
    mut debug_spike: Output<'static>,
    period_us: u32,
) {
    let mut seq: u32 = 0;
    // None until the first sample: no previous wake to compare against.
    let mut prev_wake: Option<Instant> = None;
    let mut prev_z: Option<i16> = None;

    loop {
        if with_timeout(INT1_TIMEOUT, int1.wait_for_rising_edge())
            .await
            .is_err()
        {
            INT1_TIMEOUTS.fetch_add(1, Ordering::Relaxed);
            continue;
        }

        Timer::after(READ_DELAY).await;

        t_start.set_high();
        let t_wake = Instant::now();
        let result = read_burst(&mut spi).await;
        let read_us = t_wake.elapsed().as_micros() as u32;
        t_start.set_low();
        // Toggle, not pulse: every edge on this pin is one read end.
        t_end.toggle();

        INT1_EDGES.fetch_add(1, Ordering::Relaxed);
        READ_US_MAX.fetch_max(read_us, Ordering::Relaxed);

        // Gap check on wake times. Catches edges the task never saw,
        // which seq cannot. After an INT1 timeout this counts one gap.
        if let Some(prev) = prev_wake {
            let dt_us = (t_wake - prev).as_micros() as u32;
            DT_US_MAX.fetch_max(dt_us, Ordering::Relaxed);
            if common::is_gap(dt_us, period_us) {
                GAPS.fetch_add(1, Ordering::Relaxed);
            }
        }
        prev_wake = Some(t_wake);

        // seq counts edges, so a failed read leaves a gap.
        seq = seq.wrapping_add(1);

        match result {
            Ok((temp, gyro, accel)) => {
                // DEBUG: analyzer trigger for the accel z spikes.
                let z = accel[2];
                if prev_z.is_some_and(|p| (z as i32 - p as i32).abs() > 500) {
                    debug_spike.set_high();
                } else {
                    debug_spike.set_low();
                }
                prev_z = Some(z);

                let sample = ImuSample {
                    seq,
                    t_us: t_wake.as_micros(),
                    temp,
                    gyro,
                    accel,
                };
                // Full channel: drop and count, never wait on the low-priority side.
                if stream::SAMPLES.try_send(sample).is_err() {
                    stream::DROPS.fetch_add(1, Ordering::Relaxed);
                }
            }
            Err(_) => {
                READ_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}
