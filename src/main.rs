#![no_std]
#![no_main]

//! Radiophone firmware: a half-duplex push-to-talk walkie-talkie (see [`radiophone`]).
//!
//! Hold the button (PB1 to GND) to talk, release it to send a roger beep and listen again.
//! No info messages are logged (`verbose = false`); only warnings and errors.
//!
//! Unlike the test programs this one does not stop in the debugger on a panic: it resets the
//! chip so the radio comes back by itself when running standalone.

use embassy_executor::Spawner;
use nucleo_l432kc_app::max98357a::config_80mhz;
use nucleo_l432kc_app::radiophone;
use defmt_rtt as _;

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    defmt::error!("panic: resetting");
    // Roughly 100 ms (at up to 80 MHz) so the message gets out and a panic during start-up
    // cannot become a tight reset loop
    cortex_m::asm::delay(8_000_000);
    cortex_m::peripheral::SCB::sys_reset()
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // 80 MHz SYSCLK: the I2S timer derives BCLK = 80 MHz / 78 from it
    let p = embassy_stm32::init(config_80mhz());
    radiophone::run(spawner, p, false).await
}
