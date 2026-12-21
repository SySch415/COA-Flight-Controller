//! Commands from the PC on USART3 RX: deframe, decode, hand to the logger.

use defmt::{Debug2Format, info, warn};
use embassy_stm32::usart::RingBufferedUartRx;

#[embassy_executor::task]
pub async fn cmd_task(mut rx: RingBufferedUartRx<'static>) {
    let mut chunk: [u8; 16] = [0u8; 16];
    let mut frame: [u8; 16] = [0u8; 16];
    let mut len: usize = 0;
    let mut overflow: bool = false;

    loop {
        match rx.read(&mut chunk).await {
            Ok(n) => {
                for &b in &chunk[..n] {
                    match b {
                        0x00 => {
                            match (len, overflow) {
                                (0, _) => {}
                                (_, true) => warn!("Oversized frame"),
                                (_, _) => match common::packet::decode_command(&frame[..len]) {
                                    Ok(c) => info!("CMD: {}", Debug2Format(&c)),
                                    Err(e) => warn!("CMD: rx error {}", Debug2Format(&e)),
                                },
                            }
                            len = 0;
                            overflow = false;
                        }
                        _ => {
                            if len < frame.len() {
                                frame[len] = b;
                                len += 1;
                            } else {
                                overflow = true;
                            }
                        }
                    }
                }
            }
            Err(e) => {
                warn!("Read empty {}", Debug2Format(&e));
                len = 0;
                overflow = false
            }
        }
    }
}
