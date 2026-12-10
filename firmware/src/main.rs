#![no_std]
#![no_main]

mod board;

use defmt::info;
use embassy_executor::Spawner;
use embassy_time::{Instant, Timer};
use {defmt_rtt as _, panic_probe as _};

use board::Board;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(Default::default());
    let mut board = Board::new(p.PB0);

    info!("coa_fc firmware up");

    loop {
        board.led_status.toggle();
        info!("tick, uptime = {} us", Instant::now().as_micros());
        Timer::after_millis(500).await;
    }
}
