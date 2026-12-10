//! LSM6DSV320X access.

use embassy_time::{Delay, Duration, with_timeout};
use lsm6dsv320x_rs::asynchronous as lsm;

use crate::board::ImuSpi;

/// Upper bound for one register read. A 2-byte transfer at 1.69 MHz takes
/// ~10 µs; if DMA or the bus hangs we fail instead of waiting forever.
const READ_TIMEOUT: Duration = Duration::from_millis(5);

#[derive(Debug, defmt::Format)]
pub enum ImuError {
    /// SPI transfer reported an error.
    Bus,
    /// SPI transfer did not complete within READ_TIMEOUT.
    Timeout,
    /// Something answered, but it is not an LSM6DSV320X.
    /// 0xFF usually means MISO is floating (pulled up); 0x00 means MISO stuck low.
    WrongId(u8),
}

/// Read WHO_AM_I (register 0x0F) and check it against the expected 0x73.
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
