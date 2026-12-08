use super::irq::Irq;
use core::num::{NonZeroU8, NonZeroU16};
use defmt::{error, warn};
use embassy_executor::{Spawner, task};
use embassy_stm32::{
    Peri,
    can::{
        self, CanRx, CanTx, IT0InterruptHandler, IT1InterruptHandler, Instance, OperatingMode,
        RxPin, TxPin,
        config::{DataBitTiming, FrameTransmissionConfig, NominalBitTiming},
        frame::{FdEnvelope, FdFrame},
    },
    interrupt::typelevel::Binding,
    pac, peripherals, rcc,
};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    channel::{Channel, TryReceiveError, TrySendError},
};
use embassy_time::Instant;

const QUEUE_LEN: usize = 16;
const MAX_INSTANCES: usize = 1;

/// Sample points, in percent of the bit time.
const NOMINAL_SAMPLE_POINT: u32 = 80;
const DATA_SAMPLE_POINT: u32 = 75;

/// Transmitter delay compensation only works with a data prescaler of 1 or 2.
const MAX_PRESCALER: u32 = 2;

/// The register block of an FDCAN instance.
pub trait Regs: Instance {
    fn regs() -> pac::can::Fdcan;
}

macro_rules! impl_regs {
    ($($p:ident),*) => {
        $(impl Regs for peripherals::$p {
            fn regs() -> pac::can::Fdcan {
                pac::$p
            }
        })*
    };
}

impl_regs!(FDCAN1, FDCAN2, FDCAN3);

pub struct State {
    tx: Channel<CriticalSectionRawMutex, FdFrame, QUEUE_LEN>,
    rx: Channel<CriticalSectionRawMutex, FdEnvelope, QUEUE_LEN>,
}

impl State {
    pub const fn new() -> Self {
        Self {
            tx: Channel::new(),
            rx: Channel::new(),
        }
    }
}

pub struct Config<T, TxP, RxP>
where
    T: Regs,
    TxP: TxPin<T>,
    RxP: RxPin<T>,
{
    pub spawner: Spawner,
    pub p: Peri<'static, T>,
    pub state: &'static State,
    pub can_tx: Peri<'static, TxP>,
    pub can_rx: Peri<'static, RxP>,
    pub irq: Irq,
    /// Bit rate of the arbitration phase, and of every bit of a classic frame.
    pub nominal_bitrate: u32,
    /// Bit rate of the data phase of an FD frame. Both rates must divide the
    /// FDCAN kernel clock with the same prescaler, at most [`MAX_PRESCALER`].
    pub data_bitrate: u32,
    pub loopback: bool,
    pub silent: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct Can {
    tx: &'static Channel<CriticalSectionRawMutex, FdFrame, QUEUE_LEN>,
    rx: &'static Channel<CriticalSectionRawMutex, FdEnvelope, QUEUE_LEN>,
}

impl Can {
    pub fn init<T, TxP, RxP>(config: Config<T, TxP, RxP>) -> Self
    where
        T: Regs,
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
            nominal_bitrate,
            data_bitrate,
            loopback,
            silent,
        } = config;

        let mut can = can::CanConfigurator::new(p, can_rx, can_tx, irq);

        let clock = rcc::frequency::<T>().0;
        let Some((nominal, data)) = bit_timing(clock, nominal_bitrate, data_bitrate) else {
            defmt::panic!(
                "can: no bit timing for {} / {} bit/s from a {} Hz clock",
                nominal_bitrate,
                data_bitrate,
                clock
            );
        };
        can.set_config(
            can.config()
                .set_nominal_bit_timing(nominal)
                .set_data_bit_timing(data)
                .set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS),
        );

        let mode = match (loopback, silent) {
            (false, false) => OperatingMode::NormalOperationMode,
            (false, true) => OperatingMode::BusMonitoringMode,
            (true, false) => OperatingMode::ExternalLoopbackMode,
            (true, true) => OperatingMode::InternalLoopbackMode,
        };

        let can = can.start(mode);
        // After `start`: it rewrites the data bit timing register.
        enable_tdc(T::regs(), tdc_offset(&data));

        let (tx, rx, _) = can.split();

        // In loopback the controller already hands our own frames back to RX.
        let echo = !loopback;

        match tx_task(tx, &state.tx, &state.rx, echo) {
            Ok(token) => spawner.spawn(token),
            Err(e) => error!("can tx task: {}", e),
        };
        match rx_task(rx, &state.rx) {
            Ok(token) => spawner.spawn(token),
            Err(e) => error!("can rx task: {}", e),
        };

        Self {
            tx: &state.tx,
            rx: &state.rx,
        }
    }
}

/// Bit timing for both phases from a `clock` Hz kernel clock.
///
/// Both phases share one prescaler, so they share the time quantum, as CiA
/// 601-3 recommends. The lowest prescaler that fits gives the most quanta per
/// bit, so the closest sample points. SJW is as wide as seg2, its maximum.
///
/// `None` if no prescaler up to [`MAX_PRESCALER`] divides the clock exactly
/// into both bit rates within the controller's ranges.
fn bit_timing(clock: u32, nominal: u32, data: u32) -> Option<(NominalBitTiming, DataBitTiming)> {
    (1..=MAX_PRESCALER).find_map(|prescaler| {
        let nominal_tq = exact_div(clock, prescaler * nominal)?;
        let data_tq = exact_div(clock, prescaler * data)?;
        let (nominal_seg1, nominal_seg2) = segments(nominal_tq, NOMINAL_SAMPLE_POINT, 255, 127)?;
        let (data_seg1, data_seg2) = segments(data_tq, DATA_SAMPLE_POINT, 31, 15)?;
        let prescaler = NonZeroU16::new(prescaler as u16)?;

        Some((
            NominalBitTiming {
                prescaler,
                seg1: nominal_seg1,
                seg2: nominal_seg2,
                sync_jump_width: nominal_seg2,
            },
            DataBitTiming {
                // Ignored by embassy-stm32: `enable_tdc` sets it.
                transceiver_delay_compensation: true,
                prescaler,
                seg1: data_seg1,
                seg2: data_seg2,
                sync_jump_width: data_seg2,
            },
        ))
    })
}

/// Split a bit of `tq` quanta into the sync quantum, seg1 and seg2, putting
/// the sample point (the end of seg1) as close to `sample_point` percent as
/// the quanta allow.
fn segments(
    tq: u32,
    sample_point: u32,
    seg1_max: u32,
    seg2_max: u32,
) -> Option<(NonZeroU8, NonZeroU8)> {
    let seg2 = (tq * (100 - sample_point) + 50) / 100;
    let seg1 = tq.checked_sub(1 + seg2)?;
    if seg1 > seg1_max || seg2 > seg2_max {
        return None;
    }
    Some((NonZeroU8::new(seg1 as u8)?, NonZeroU8::new(seg2 as u8)?))
}

/// Where the transmitter checks its own data bits, in kernel clock periods
/// after it sees each one come back: the data sample point.
fn tdc_offset(data: &DataBitTiming) -> u8 {
    // At most (1 + 31) * 2 = 64, within TDCO's 0 to 127.
    ((1 + u8::from(data.seg1)) as u16 * u16::from(data.prescaler)) as u8
}

/// Turn on transmitter delay compensation, which embassy-stm32 doesn't.
///
/// In the data phase a transmitter checks each bit it sends once it comes
/// back from the bus through the transceiver. Without compensation it checks
/// at the sample point, so above about 2 Mbit/s the bit may not be back yet.
/// With it, the controller measures that loop delay in every FD frame and
/// checks `offset` clock periods after it instead.
fn enable_tdc(regs: pac::can::Fdcan, offset: u8) {
    // These registers only take writes in configuration mode. It is entered
    // before anything is sent, so leaving the bus for a moment costs nothing.
    regs.cccr().modify(|w| w.set_init(true));
    while !regs.cccr().read().init() {}
    regs.cccr().modify(|w| w.set_cce(true));

    regs.tdcr().write(|w| {
        w.set_tdco(offset);
        // No filter window: the first dominant edge starts the measurement.
        w.set_tdcf(0);
    });
    regs.dbtp().modify(|w| w.set_tdc(true));

    regs.cccr().modify(|w| w.set_cce(false));
    regs.cccr().modify(|w| w.set_init(false));
    while regs.cccr().read().init() {}
}

/// `n / d` if it divides exactly.
fn exact_div(n: u32, d: u32) -> Option<u32> {
    (n.checked_rem(d)? == 0).then(|| n / d)
}

#[task(pool_size = MAX_INSTANCES)]
async fn rx_task(
    mut rx: CanRx<'static>,
    dst: &'static Channel<CriticalSectionRawMutex, FdEnvelope, QUEUE_LEN>,
) {
    loop {
        match rx.read_fd().await {
            Ok(env) => {
                if dst.try_send(env).is_err() {
                    warn!("can rx queue full, dropping frame");
                }
            }
            Err(e) => warn!("can rx bus error: {}", e),
        }
    }
}

#[task(pool_size = MAX_INSTANCES)]
async fn tx_task(
    mut tx: CanTx<'static>,
    src: &'static Channel<CriticalSectionRawMutex, FdFrame, QUEUE_LEN>,
    dst: &'static Channel<CriticalSectionRawMutex, FdEnvelope, QUEUE_LEN>,
    echo: bool,
) {
    loop {
        let frame = src.receive().await;
        if let Some(dropped) = tx.write_fd(&frame).await {
            warn!("can tx dropped lower priority frame: {}", dropped);
        }
        if echo {
            let env = FdEnvelope {
                ts: Instant::now(),
                frame,
            };
            if dst.try_send(env).is_err() {
                warn!("can rx queue full, dropping echo");
            }
        }
    }
}

impl Can {
    pub async fn read(&self) -> FdEnvelope {
        self.rx.receive().await
    }

    pub fn try_read(&self) -> Option<FdEnvelope> {
        match self.rx.try_receive() {
            Ok(env) => Some(env),
            Err(TryReceiveError::Empty) => None,
        }
    }

    pub async fn write(&self, frame: FdFrame) {
        self.tx.send(frame).await
    }

    pub fn try_write(&self, frame: FdFrame) -> Result<(), FdFrame> {
        self.tx.try_send(frame).map_err(|TrySendError::Full(f)| f)
    }
}
