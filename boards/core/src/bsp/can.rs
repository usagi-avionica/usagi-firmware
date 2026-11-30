use super::irq::Irq;
use defmt::{error, warn};
use embassy_executor::{Spawner, task};
use embassy_stm32::{
    Peri,
    can::{
        self, CanRx, CanTx, Frame, IT0InterruptHandler, IT1InterruptHandler, Instance,
        OperatingMode, RxPin, TxPin, frame::Envelope,
    },
    interrupt::typelevel::Binding,
};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    channel::{Channel, TrySendError},
    pubsub::{self, PubSubChannel},
};
use embassy_time::Instant;

const QUEUE_LEN: usize = 16;
const MAX_INSTANCES: usize = 1;
const MAX_SUBSCRIBERS: usize = 4;

pub type Subscriber =
    pubsub::Subscriber<'static, CriticalSectionRawMutex, Envelope, QUEUE_LEN, MAX_SUBSCRIBERS, 0>;
pub use pubsub::Error as SubscribeError;

pub struct State {
    tx: Channel<CriticalSectionRawMutex, Frame, QUEUE_LEN>,
    ch: PubSubChannel<CriticalSectionRawMutex, Envelope, QUEUE_LEN, MAX_SUBSCRIBERS, 0>,
}

impl State {
    pub const fn new() -> Self {
        Self {
            tx: Channel::new(),
            ch: PubSubChannel::new(),
        }
    }
}

pub struct Config<T, TxP, RxP>
where
    T: Instance,
    TxP: TxPin<T>,
    RxP: RxPin<T>,
{
    pub spawner: Spawner,
    pub p: Peri<'static, T>,
    pub state: &'static State,
    pub can_tx: Peri<'static, TxP>,
    pub can_rx: Peri<'static, RxP>,
    pub irq: Irq,
    pub bitrate: u32,
    pub loopback: bool,
    pub silent: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct Can {
    tx: &'static Channel<CriticalSectionRawMutex, Frame, QUEUE_LEN>,
    ch: &'static PubSubChannel<CriticalSectionRawMutex, Envelope, QUEUE_LEN, MAX_SUBSCRIBERS, 0>,
}

impl Can {
    pub fn init<T, TxP, RxP>(config: Config<T, TxP, RxP>) -> Self
    where
        T: Instance,
        TxP: TxPin<T>,
        RxP: RxPin<T>,
        Irq: Binding<T::IT0Interrupt, IT0InterruptHandler<T>>
            + Binding<T::IT1Interrupt, IT1InterruptHandler<T>>,
    {
        let Config {
            spawner,
            p,
            state,
            can_tx,
            can_rx,
            irq,
            bitrate,
            loopback,
            silent,
        } = config;

        let mut can = can::CanConfigurator::new(p, can_rx, can_tx, irq);
        can.set_bitrate(bitrate);

        let mode = match (loopback, silent) {
            (false, false) => OperatingMode::NormalOperationMode,
            (false, true) => OperatingMode::BusMonitoringMode,
            (true, false) => OperatingMode::ExternalLoopbackMode,
            (true, true) => OperatingMode::InternalLoopbackMode,
        };

        let can = can.start(mode);

        let (tx, rx, _) = can.split();

        // In loopback the controller already hands our own frames back to RX.
        let echo = !loopback;

        match tx_task(tx, &state.tx, &state.ch, echo) {
            Ok(token) => spawner.spawn(token),
            Err(e) => error!("can tx task: {}", e),
        };
        match rx_task(rx, &state.ch) {
            Ok(token) => spawner.spawn(token),
            Err(e) => error!("can rx task: {}", e),
        };

        Self {
            tx: &state.tx,
            ch: &state.ch,
        }
    }
}

#[task(pool_size = MAX_INSTANCES)]
async fn rx_task(
    mut rx: CanRx<'static>,
    ch: &'static PubSubChannel<CriticalSectionRawMutex, Envelope, QUEUE_LEN, MAX_SUBSCRIBERS, 0>,
) {
    let ch = ch.immediate_publisher();
    loop {
        match rx.read().await {
            Ok(env) => ch.publish_immediate(env),
            Err(e) => warn!("can rx bus error: {}", e),
        }
    }
}

#[task(pool_size = MAX_INSTANCES)]
async fn tx_task(
    mut tx: CanTx<'static>,
    src: &'static Channel<CriticalSectionRawMutex, Frame, QUEUE_LEN>,
    ch: &'static PubSubChannel<CriticalSectionRawMutex, Envelope, QUEUE_LEN, MAX_SUBSCRIBERS, 0>,
    echo: bool,
) {
    let ch = ch.immediate_publisher();
    loop {
        let frame = src.receive().await;
        if let Some(dropped) = tx.write(&frame).await {
            warn!("can tx dropped lower priority frame: {}", dropped);
        }
        if echo {
            ch.publish_immediate(Envelope {
                ts: Instant::now(),
                frame,
            });
        }
    }
}

impl Can {
    pub fn subscribe(&self) -> Result<Subscriber, SubscribeError> {
        self.ch.subscriber()
    }

    pub async fn write(&self, frame: Frame) {
        self.tx.send(frame).await
    }

    pub fn try_write(&self, frame: Frame) -> Result<(), Frame> {
        self.tx.try_send(frame).map_err(|TrySendError::Full(f)| f)
    }
}
