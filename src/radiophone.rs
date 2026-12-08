//! The radiophone application: a half-duplex push-to-talk walkie-talkie.
//!
//! - **Talk** (button pressed, PB1 reads low): the INMP441 microphone is captured and sent over
//!   the NRF24L01 as 32-byte packets of 8-bit unsigned PCM @ 8 kHz on channel 76 (the format of
//!   `nrf24_audio_rx`). The speaker is silent. When the button is released a *roger beep*
//!   (`audio/roger_beep.raw`) is sent after the speech so the other side knows the turn is over.
//! - **Listen** (button released, also the power-on state): the radio receives and the audio is
//!   played on the speaker through a jitter buffer. The microphone is ignored.
//!
//! Two boards running this program can talk to each other: hold the button on one, the other
//! plays what it hears.
//!
//! The button is PB1 (D6) to GND with the internal pull-up, so it reads low while pressed.
//! PB1 has its own EXTI line (EXTI1): every edge raises an interrupt that wakes
//! [`button_task`], which debounces it and publishes the new state in [`TALK`]. The audio loop
//! in [`run`] sees the change within one 62 us frame and re-configures the radio.
//!
//! Radio (SPI1): SCK = PA5, MISO = PA6, MOSI = PA7, CSN = PA11, CE = PB0.
//! Audio (I2S, [`crate::i2s_mic_dma`]): BCLK = PA3, LRC/WS = PA4, mic SD = PA1, speaker DIN = PA10.
//! LED LD3 (PB3) is lit while talking.

use core::sync::atomic::{AtomicBool, Ordering};

use defmt::error;
use embassy_executor::Spawner;
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::spi::{Config, Spi};
use embassy_stm32::time::Hertz;
use embassy_time::Timer;

use crate::i2s_mic_dma::I2sMicDma;
use crate::nrf24::{Nrf24, PAYLOAD_SIZE};

/// `info!` that is only emitted when `$verbose` is true (warnings and errors always are).
macro_rules! vinfo {
    ($verbose:expr, $($arg:tt)*) => {
        if $verbose {
            defmt::info!($($arg)*);
        }
    };
}

/// The button must stay unchanged this long after an edge before it is accepted.
const DEBOUNCE_MS: u64 = 20;

/// Microphone gain (1 = none). The verbose log shows the peak out of 32767.
const GAIN: i32 = 4;
/// Playback volume shift (0 = unchanged, 1 = 2x, ...). Samples are clipped.
const VOLUME_SHIFT: u32 = 0;

/// Roger beep sent when the button is released: 8 kHz, 8-bit unsigned PCM (0.28 s).
static ROGER_BEEP: &[u8] = include_bytes!("../audio/roger_beep.raw");

/// Jitter buffer capacity in samples (power of two): 2048 = 256 ms.
const BUF_SIZE: usize = 2048;
const MASK: usize = BUF_SIZE - 1;
/// Samples to collect before playback (re)starts: 512 = 64 ms.
const PREBUFFER: usize = 512;
/// Poll the radio once every this many frames: 16 = 1 ms (packets arrive every 4 ms).
const POLL_FRAMES: u32 = 16;

/// True while the radio should talk (button pressed). Written by the button task, read by the
/// audio loop.
static TALK: AtomicBool = AtomicBool::new(false);

/// Waits for button interrupts (EXTI1), debounces them and publishes the result in [`TALK`].
/// The button is wired to GND with a pull-up, so it reads low while pressed (= talk).
#[embassy_executor::task]
async fn button_task(mut button: ExtiInput<'static>, verbose: bool) {
    loop {
        let talk = button.is_low();
        if TALK.swap(talk, Ordering::Release) != talk {
            vinfo!(verbose, "Button {}", if talk { "pressed -> TALK" } else { "released -> LISTEN" });
        }
        // Sleep until the pin changes (interrupt), let the contact bounce settle, then loop
        // to read the final level. Edges during the settle time are ignored on purpose.
        button.wait_for_any_edge().await;
        Timer::after_millis(DEBOUNCE_MS).await;
    }
}

/// Jitter buffer and 8 kHz -> 16 kHz sample feeder for the receive side.
struct Player {
    data: [u8; BUF_SIZE],
    head: usize,
    count: usize,
    playing: bool,
    sample: i16,
    /// Every 8 kHz sample is played in two consecutive 16 kHz frames
    second_frame: bool,
    packets: u32,
    underruns: u32,
    overruns: u32,
}

impl Player {
    const fn new() -> Self {
        Self {
            data: [128; BUF_SIZE],
            head: 0,
            count: 0,
            playing: false,
            sample: 0,
            second_frame: true,
            packets: 0,
            underruns: 0,
            overruns: 0,
        }
    }

    /// Forget buffered audio (on entering listen mode).
    fn reset(&mut self) {
        self.head = 0;
        self.count = 0;
        self.playing = false;
        self.sample = 0;
        self.second_frame = true;
    }

    /// Append a received packet; it is dropped (and counted) if the buffer is full.
    fn push(&mut self, packet: &[u8]) {
        self.packets += 1;
        if self.count + packet.len() > BUF_SIZE {
            self.overruns += 1;
            return;
        }
        for &s in packet {
            self.data[(self.head + self.count) & MASK] = s;
            self.count += 1;
        }
    }

    /// Sample for the next 16 kHz output frame.
    fn next_frame_sample(&mut self) -> i16 {
        self.second_frame = !self.second_frame;
        if self.second_frame {
            return self.sample;
        }
        if !self.playing && self.count >= PREBUFFER {
            self.playing = true;
        } else if self.playing && self.count == 0 {
            self.playing = false;
            self.underruns += 1;
        }
        self.sample = if self.playing {
            let raw = self.data[self.head];
            self.head = (self.head + 1) & MASK;
            self.count -= 1;
            (((raw as i32) - 128) << (8 + VOLUME_SHIFT)).clamp(-32768, 32767) as i16
        } else {
            0
        };
        self.sample
    }
}

/// Runs the radiophone forever. `p` must come from `embassy_stm32::init` with
/// [`crate::max98357a::config_80mhz`]. With `verbose` false nothing is logged below the warning
/// level (no info messages, not even the radio driver's).
pub async fn run(spawner: Spawner, p: embassy_stm32::Peripherals, verbose: bool) -> ! {
    let mut led = Output::new(p.PB3, Level::Low, Speed::Low);
    let ce = Output::new(p.PB0, Level::Low, Speed::Low);
    let csn = Output::new(p.PA11, Level::High, Speed::High);

    vinfo!(verbose, "=== Radiophone: button PB1 pressed (low) = talk, released (high) = listen ===");

    // Button interrupt (PB1 = EXTI1, internal pull-up)
    let button = ExtiInput::new(p.PB1, p.EXTI1, Pull::Up);
    spawner.spawn(button_task(button, verbose)).unwrap();

    let mut spi_config = Config::default();
    spi_config.frequency = Hertz(4_000_000);
    // Slow edges: less noise coupled into the neighbouring I2S wires
    spi_config.rise_fall_speed = Speed::Low;
    let spi = Spi::new_blocking(p.SPI1, p.PA5, p.PA7, p.PA6, spi_config);
    let mut radio = Nrf24::new(spi, ce, csn);
    radio.set_quiet(!verbose);

    if !radio.init().await {
        error!("Failed to initialize NRF24L01! Check wiring, 3.3V power, and GND.");
        loop {
            led.toggle();
            Timer::after_millis(100).await;
        }
    }

    // Hardware I2S: TIM2 makes BCLK/WS, DMA1 CH2 plays the speaker, DMA1 CH1 captures the mic
    let mut audio = I2sMicDma::new(p.TIM2, p.PA3, p.PA4, p.PA10, p.PA1, p.DMA1_CH2, p.DMA1_CH1);
    Timer::after_millis(20).await;
    if !audio.sync() {
        error!("No I2S word-select edge found in the capture buffer!");
    }

    // Warm up (INMP441 start-up filter takes ~350 ms) and detect L/R: GND = left, VDD = right
    vinfo!(verbose, "Warming up microphone (350 ms)...");
    let mut left_warmup = 0u32;
    let mut right_warmup = 0u32;
    let mut frames = 0u32;
    while frames < 16_000 * 350 / 1000 {
        match audio.poll_frame() {
            Some((l, r)) => {
                frames += 1;
                left_warmup += (l != 0) as u32;
                right_warmup += (r != 0) as u32;
            }
            None => Timer::after_micros(500).await,
        }
    }
    if left_warmup == 0 && right_warmup == 0 {
        error!("Microphone SD line (PA1) never left 0: no data from the INMP441!");
    }
    let use_right = right_warmup > left_warmup;
    vinfo!(verbose, "Microphone channel: {}", if use_right { "Right" } else { "Left" });

    let mut player = Player::new();
    let mut payload = [128u8; PAYLOAD_SIZE];
    let mut rx_buf = [0u8; PAYLOAD_SIZE];

    // Transmit state
    let mut prev_x = 0i32;
    let mut prev_y = 0i32;
    let mut peak = 0i32;
    let mut acc = 0i32;
    let mut half = false; // first of the two frames of an 8 kHz sample already seen
    let mut n = 0usize; // samples in the current packet
    let mut in_flight = false;
    let mut packets = 0u32;
    let mut sent_ok = 0u32;
    let mut no_ack = 0u32;
    // The button was released: the roger beep replaces the microphone until it has been sent
    let mut releasing = false;
    let mut beep_pos = 0usize;

    // Receive state
    let mut frames_since_poll = 0u32;
    let mut frames_since_log = 0u32;

    // Start in listen mode: the radio must be receiving when nobody is talking
    let mut talking = false;
    let mut enter_rx = false;
    if !radio.config_rx().await {
        error!("Radio did not enter receive mode");
    }
    vinfo!(verbose, "Listening.");

    loop {
        let want_talk = TALK.load(Ordering::Acquire);

        if enter_rx {
            // The roger beep is on its way: let the last packet finish, then listen. The mic
            // ring holds 8 ms and the radio switch takes ~7 ms; frames skipped are harmless.
            enter_rx = false;
            Timer::after_millis(3).await;
            if in_flight {
                let _ = radio.finish_send();
                in_flight = false;
            }
            player.reset();
            player.packets = 0;
            if !radio.config_rx().await {
                error!("Radio did not enter receive mode");
            }
            frames_since_poll = 0;
            frames_since_log = 0;
            led.set_low();
            vinfo!(verbose, "LISTENING: radio -> speaker");
        } else if !talking && want_talk {
            // Stop the speaker (the ring would repeat the last samples), then go TX
            talking = true;
            releasing = false;
            audio.silence_output();
            if !radio.config_tx().await {
                error!("Radio did not enter transmit mode");
            }
            prev_x = 0;
            prev_y = 0;
            acc = 0;
            half = false;
            n = 0;
            in_flight = false;
            packets = 0;
            sent_ok = 0;
            no_ack = 0;
            peak = 0;
            led.set_high();
            vinfo!(verbose, "TALKING: microphone -> radio");
        } else if talking && !want_talk && !releasing {
            // Button released: carry on with the roger beep instead of the microphone
            releasing = true;
            beep_pos = 0;
        } else if talking && want_talk && releasing {
            // Pressed again before the beep was over: back to the microphone
            releasing = false;
        }

        // One captured frame per 62 us paces both directions (capture and speaker output
        // share the I2S clocks)
        let Some((l, r)) = audio.poll_frame() else {
            Timer::after_micros(100).await;
            continue;
        };

        if talking {
            // DC-blocking high-pass: y[n] = x[n] - x[n-1] + 253/256 * y[n-1]
            let x = (if use_right { r } else { l }) as i32;
            let y = x - prev_x + ((prev_y * 253) >> 8);
            prev_x = x;
            prev_y = y;
            let out = (y * GAIN).clamp(-32767, 32767);
            peak = peak.max(out.abs());
            acc += out;

            if !half {
                half = true;
                continue;
            }
            half = false;
            payload[n] = if releasing {
                // Roger beep, padded with silence to a whole packet
                let b = ROGER_BEEP.get(beep_pos).copied().unwrap_or(128);
                beep_pos += 1;
                b
            } else {
                // Average of two frames = simple anti-alias filter; 16-bit -> unsigned 8-bit
                (((acc >> 1) >> 8) + 128).clamp(0, 255) as u8
            };
            acc = 0;
            n += 1;
            if n < PAYLOAD_SIZE {
                continue;
            }
            n = 0;

            // Packet complete: collect the previous result, then start the next send
            if in_flight {
                match radio.finish_send() {
                    Some(true) => sent_ok += 1,
                    _ => no_ack += 1,
                }
            }
            radio.start_send(&payload);
            in_flight = true;
            packets += 1;

            if releasing && beep_pos >= ROGER_BEEP.len() {
                // The whole beep has been sent: stop talking
                talking = false;
                releasing = false;
                enter_rx = true;
                continue;
            }

            if packets >= 250 {
                vinfo!(
                    verbose,
                    "TX: {} acked, {} lost/no-ack | mic peak {} / 32767 | capture overruns {}",
                    sent_ok,
                    no_ack,
                    peak,
                    audio.overruns()
                );
                if !radio.link_ok(false) {
                    error!("Radio lost its configuration: re-initializing");
                    radio.recover(false).await;
                    in_flight = false;
                }
                packets = 0;
                sent_ok = 0;
                no_ack = 0;
                peak = 0;
            }
        } else {
            // Listening: play the jitter buffer (the mic frame is only used as the clock)
            audio.push_output(player.next_frame_sample());
            frames_since_poll += 1;
            frames_since_log += 1;

            if frames_since_poll >= POLL_FRAMES {
                frames_since_poll = 0;
                while radio.read_packet(&mut rx_buf) {
                    player.push(&rx_buf);
                }
            }

            if frames_since_log >= 16_026 {
                frames_since_log = 0;
                vinfo!(
                    verbose,
                    "RX: {} packets, buffered {} samples, underruns {}, overruns {}",
                    player.packets,
                    player.count,
                    player.underruns,
                    player.overruns
                );
                player.packets = 0;
                if !radio.link_ok(true) {
                    error!("Radio lost its configuration: re-initializing");
                    radio.recover(true).await;
                }
            }
        }
    }
}
