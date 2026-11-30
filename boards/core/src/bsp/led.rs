use defmt::error;
use embassy_executor::{Spawner, task};
use embassy_futures::select::{Either, select};
use embassy_stm32::{
    Peri,
    gpio::{Level, Output, Pin, Speed},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use embassy_time::{Duration, Timer};
use heapless::Vec;

const MAX_STEPS: usize = 8;
const MAX_INSTANCES: usize = 1;

pub struct State {
    signal: Signal<CriticalSectionRawMutex, Cmd>,
}

impl State {
    pub const fn new() -> Self {
        Self {
            signal: Signal::new(),
        }
    }
}

pub struct Config<P: Pin> {
    pub spawner: Spawner,
    pub pin: Peri<'static, P>,
    pub state: &'static State,
}

#[derive(Clone, Copy)]
pub struct Led {
    signal: &'static Signal<CriticalSectionRawMutex, Cmd>,
}

impl Led {
    pub fn init<P: Pin>(config: Config<P>) -> Self {
        let Config {
            spawner,
            pin,
            state,
        } = config;

        let led = Output::new(pin, Level::Low, Speed::Low);

        match status_led_task(led, &state.signal) {
            Ok(token) => spawner.spawn(token),
            Err(e) => error!("status led task: {}", e),
        }

        Self {
            signal: &state.signal,
        }
    }

    fn set_state(&self, cmd: Cmd) {
        self.signal.signal(cmd);
    }

    pub fn turn_off(&self) {
        self.set_state(Cmd::Off);
    }

    pub fn turn_on(&self) {
        self.set_state(Cmd::On);
    }

    pub fn set_routine(&self, steps: Vec<(Level, Duration), MAX_STEPS>) {
        self.set_state(Cmd::Routine(steps));
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum Cmd {
    On,
    Off,
    Routine(Vec<(Level, Duration), MAX_STEPS>),
}

#[task(pool_size = MAX_INSTANCES)]
async fn status_led_task(
    mut led: Output<'static>,
    signal: &'static Signal<CriticalSectionRawMutex, Cmd>,
) {
    let mut cmd = Cmd::Off;

    loop {
        cmd = match &cmd {
            Cmd::On => {
                led.set_high();
                signal.wait().await
            }
            Cmd::Off => {
                led.set_low();
                signal.wait().await
            }
            Cmd::Routine(steps) if steps.is_empty() => signal.wait().await,
            Cmd::Routine(steps) => 'routine: loop {
                for &(level, duration) in steps {
                    led.set_level(level);
                    if let Either::First(next) = select(signal.wait(), Timer::after(duration)).await
                    {
                        break 'routine next;
                    }
                }
            },
        };
    }
}
