//! LSM6DSV320X access.

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::Output;
use embassy_stm32::mode::Async;
use embassy_time::{Delay, Duration, with_timeout};
use lsm::prelude::*;
use lsm6dsv320x_rs::asynchronous as lsm;

use crate::board::ImuSpi;

/// Max time for one read (normally ~10 µs).
const READ_TIMEOUT: Duration = Duration::from_millis(5);

/// Max time for the whole configuration sequence.
const CONFIG_TIMEOUT: Duration = Duration::from_millis(50);

/// Max wait for INT1: ~5 sample periods at 960 Hz.
const INT1_TIMEOUT: Duration = Duration::from_millis(5);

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
pub async fn configure(spi: &mut ImuSpi) -> Result<(), ImuError> {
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

        Ok::<(), ImuError>(())
    };

    with_timeout(CONFIG_TIMEOUT, sequence)
        .await
        .map_err(|_| ImuError::Timeout)?
}

/// Raw gyro and accel counts (X, Y, Z).
pub async fn read_raw(spi: &mut ImuSpi) -> Result<([i16; 3], [i16; 3]), ImuError> {
    let mut sensor = lsm::Lsm6dsv320x::new_spi(spi, Delay);

    let read = async {
        let gyro = sensor.angular_rate_raw_get().await?;
        let accel = sensor.acceleration_raw_get().await?;
        Ok::<_, ImuError>((gyro, accel))
    };

    with_timeout(READ_TIMEOUT, read)
        .await
        .map_err(|_| ImuError::Timeout)?
}

/// High-priority IMU loop: one iteration per INT1 data-ready pulse.
#[embassy_executor::task]
pub async fn imu_task(
    mut int1: ExtiInput<'static, Async>,
    mut t_start: Output<'static>,
    mut t_end: Output<'static>,
) {
    loop {
        if with_timeout(INT1_TIMEOUT, int1.wait_for_rising_edge())
            .await
            .is_err()
        {
            INT1_TIMEOUTS.fetch_add(1, Ordering::Relaxed);
            continue;
        }

        t_start.set_high();
        // Piece 3: burst read + timestamp go here.
        t_start.set_low();
        // Toggle, not pulse: every edge on this pin is one read end, wide
        // enough for any analyzer sample rate.
        t_end.toggle();

        INT1_EDGES.fetch_add(1, Ordering::Relaxed);
    }
}
