use defmt::error;
use embassy_executor::{Spawner, task};
use embassy_futures::select::{Either, select};
use embassy_stm32::{
    Peri,
    gpio::{Level, OutputType},
    peripherals::TIM1,
    time::Hertz,
    timer::{
        Ch4, TimerPin,
        low_level::CountingMode,
        simple_pwm::{PwmPin, SimplePwm},
    },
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

pub struct Config<P: TimerPin<TIM1, Ch4>> {
    pub spawner: Spawner,
    pub tim: Peri<'static, TIM1>,
    pub state: &'static State,
    pub pin: Peri<'static, P>,
    pub freq: Hertz,
}

#[derive(Clone, Copy)]
pub struct Buzzer {
    signal: &'static Signal<CriticalSectionRawMutex, Cmd>,
}

impl Buzzer {
    pub fn init<P: TimerPin<TIM1, Ch4>>(config: Config<P>) -> Self {
        let Config {
            spawner,
            tim,
            state,
            pin,
            freq,
        } = config;

        let mut pwm = SimplePwm::new(
            tim,
            None,
            None,
            None,
            Some(PwmPin::new(pin, OutputType::PushPull)),
            freq,
            CountingMode::default(),
        );

        pwm.ch4().set_duty_cycle_fully_off();
        pwm.ch4().enable();

        match status_buzzer_task(pwm, &state.signal) {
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

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum BuzzerState {
    On,
    Off,
}

#[task(pool_size = MAX_INSTANCES)]
async fn status_buzzer_task(
    mut pwm: SimplePwm<'static, TIM1>,
    signal: &'static Signal<CriticalSectionRawMutex, Cmd>,
) {
    let mut cmd = Cmd::Off;
    loop {
        cmd = match &cmd {
            Cmd::On => {
                pwm.ch4().set_duty_cycle_percent(50);
                signal.wait().await
            }
            Cmd::Off => {
                pwm.ch4().set_duty_cycle_fully_off();
                signal.wait().await
            }
            Cmd::Routine(steps) => 'routine: loop {
                for &(state, duration) in steps {
                    match state {
                        Level::High => pwm.ch4().set_duty_cycle_percent(50),
                        Level::Low => pwm.ch4().set_duty_cycle_fully_off(),
                    }

                    if let Either::First(next) = select(signal.wait(), Timer::after(duration)).await
                    {
                        break 'routine next;
                    }
                }
            },
        }
    }
}
