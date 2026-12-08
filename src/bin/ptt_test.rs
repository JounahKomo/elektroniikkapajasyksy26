#![no_std]
#![no_main]

//! Push-to-talk button test: the verbose build of the radiophone application (see
//! [`radiophone`]). The button interrupt (PB1, pressed = low) switches the radio between talking
//! (microphone -> radio, followed by a roger beep on release) and listening (radio -> speaker).
//! The same as the main firmware, but it logs info messages over RTT (button changes, ACK counts,
//! mic peak, received packets) and stops in the debugger on a panic.
//!
//! Flash it on two boards: hold the button on one to make it talk, the other plays what it hears.

use embassy_executor::Spawner;
use nucleo_l432kc_app::max98357a::config_80mhz;
use nucleo_l432kc_app::radiophone;
use {defmt_rtt as _, panic_probe as _};

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(config_80mhz());
    radiophone::run(spawner, p, true).await
}
