use common::w25q::{Error, PAGE_LEN, SECTOR_LEN, W25q};
use defmt::{Debug2Format, error, info};
use embassy_time::{Delay, Instant};
use embedded_hal_async::spi::SpiDevice;

const ADDR: u32 = 0x123000;

pub async fn run<SPI: SpiDevice>(nor: &mut W25q<SPI>) {
    match steps(nor).await {
        Ok(true) => info!("NOR test: PASS"),
        Ok(false) => error!("NOR test: FAIL"),
        Err(e) => error!("NOR test: FAIL {}", Debug2Format(&e)),
    }
}

async fn steps<SPI: SpiDevice>(nor: &mut W25q<SPI>) -> Result<bool, Error<SPI::Error>> {
    let t = Instant::now();
    nor.sector_erase(ADDR).await?;
    nor.wait_ready(&mut Delay, 1000, 500).await?;
    info!("NOR test: erase {} us", t.elapsed().as_micros());

    let mut buf = [0u8; PAGE_LEN];
    for off in (0..SECTOR_LEN).step_by(PAGE_LEN) {
        nor.read(ADDR + off, &mut buf).await?;
        if !is_blank(&buf) {
            error!("NOR test: page {=u32:#x} not blank", ADDR + off);
            return Ok(false);
        }
    }

    let pattern: [u8; PAGE_LEN] = core::array::from_fn(|i| i as u8);
    let t = Instant::now();
    nor.page_program(ADDR, &pattern).await?;
    nor.wait_ready(&mut Delay, 20, 250).await?;
    info!("NOR test: program {} us", t.elapsed().as_micros());

    nor.read(ADDR, &mut buf).await?;
    if let Some(i) = buf.iter().zip(&pattern).position(|(a, b)| a != b) {
        error!(
            "NOR test: offset {} read {=u8:#04x} want {=u8:#04x}",
            i, buf[i], pattern[i]
        );
        return Ok(false);
    }
    Ok(true)
}

fn is_blank(buf: &[u8]) -> bool {
    if buf.iter().any(|&b| 0xFF != b) {
        return false;
    }
    true
}
