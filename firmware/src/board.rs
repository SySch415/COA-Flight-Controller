//! Every pin and peripheral assignment for the NUCLEO-F722ZE lives here.
//! Moving to the perfboard or the F722RET6 PCB should only change this file.

use embassy_stm32::Peri;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::peripherals;

/// Board resources, already configured, handed to tasks by `main`.
pub struct Board {
    /// LD1 (green). Status heartbeat.
    pub led_status: Output<'static>,
}

impl Board {
    /// Consumes the peripherals it needs and configures them into a safe
    /// power-up state (LED off).
    pub fn new(led_pin: Peri<'static, peripherals::PB0>) -> Self {
        Self {
            led_status: Output::new(led_pin, Level::Low, Speed::Low),
        }
    }
}
