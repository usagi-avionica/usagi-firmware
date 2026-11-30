use core::convert::Infallible;

use super::irq::Irq;
use defmt::{error, trace, warn};
use embassy_executor::{Spawner, task};
use embassy_stm32::{
    Peri, dma,
    interrupt::typelevel::Binding,
    mode::Async,
    usart::{
        self, DataBits, Instance, InterruptHandler, Parity, RingBufferedUartRx, RxDma, RxPin,
        StopBits, TxDma, TxPin, UartTx,
    },
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, pipe::Pipe};
use embedded_io_async::{ErrorType, Read, Write};
use static_cell::ConstStaticCell;

const BUF_LEN: usize = 256;
const MAX_INSTANCES: usize = 1;

pub struct State {
    rx_buf: ConstStaticCell<[u8; BUF_LEN]>,
    tx: Pipe<CriticalSectionRawMutex, BUF_LEN>, // board -> uart
    rx: Pipe<CriticalSectionRawMutex, BUF_LEN>, // uart -> board
}

impl State {
    pub const fn new() -> Self {
        Self {
            rx_buf: ConstStaticCell::new([0u8; BUF_LEN]),
            tx: Pipe::new(),
            rx: Pipe::new(),
        }
    }
}

pub struct Config<T, TxP, RxP, TxD, RxD>
where
    T: Instance,
    TxP: TxPin<T>,
    RxP: RxPin<T>,
    TxD: TxDma<T>,
    RxD: RxDma<T>,
{
    pub spawner: Spawner,
    pub p: Peri<'static, T>,
    pub state: &'static State,
    pub tx_pin: Peri<'static, TxP>,
    pub rx_pin: Peri<'static, RxP>,
    pub tx_dma: Peri<'static, TxD>,
    pub rx_dma: Peri<'static, RxD>,
    pub irq: Irq,
    pub baudrate: u32,
    pub data_bits: DataBits,
    pub stop_bits: StopBits,
    pub parity: Parity,
}

#[derive(Debug, Clone, Copy)]
pub struct Uart {
    tx: &'static Pipe<CriticalSectionRawMutex, BUF_LEN>,
    rx: &'static Pipe<CriticalSectionRawMutex, BUF_LEN>,
}

impl Uart {
    pub fn init<T, TxP, RxP, TxD, RxD>(config: Config<T, TxP, RxP, TxD, RxD>) -> Self
    where
        T: Instance,
        TxP: TxPin<T>,
        RxP: RxPin<T>,
        TxD: TxDma<T>,
        RxD: RxDma<T>,
        Irq: Binding<T::Interrupt, InterruptHandler<T>>
            + Binding<TxD::Interrupt, dma::InterruptHandler<TxD>>
            + Binding<RxD::Interrupt, dma::InterruptHandler<RxD>>,
    {
        let Config {
            spawner,
            p,
            state,
            tx_pin,
            rx_pin,
            tx_dma,
            rx_dma,
            irq,
            baudrate,
            data_bits,
            stop_bits,
            parity,
        } = config;

        let mut config = usart::Config::default();
        config.baudrate = baudrate;
        config.stop_bits = stop_bits;
        config.data_bits = data_bits;
        config.parity = parity;

        let uart = match usart::Uart::new(p, rx_pin, tx_pin, tx_dma, rx_dma, irq, config) {
            Ok(uart) => uart,
            Err(e) => panic!("failed to configure uart: {:#?}", e),
        };

        let (tx, rx) = uart.split();
        let rx = rx.into_ring_buffered(state.rx_buf.take());

        match tx_task(tx, &state.tx) {
            Ok(token) => spawner.spawn(token),
            Err(e) => error!("uart tx task: {}", e),
        };
        match rx_task(rx, &state.rx) {
            Ok(token) => spawner.spawn(token),
            Err(e) => error!("uart tx task: {}", e),
        };

        Self {
            tx: &state.tx,
            rx: &state.rx,
        }
    }
}

#[task(pool_size = MAX_INSTANCES)]
async fn tx_task(
    mut tx: UartTx<'static, Async>,
    src: &'static Pipe<CriticalSectionRawMutex, BUF_LEN>,
) {
    let mut buf = [0u8; 64];

    loop {
        let len = src.read(&mut buf).await;
        if let Err(e) = tx.write(&buf[..len]).await {
            warn!("uart tx: {}", e);
        }

        trace!("uart tx task sent: {}", &buf[..len]);
    }
}

#[task(pool_size = MAX_INSTANCES)]
async fn rx_task(
    mut rx: RingBufferedUartRx<'static>,
    out: &'static Pipe<CriticalSectionRawMutex, BUF_LEN>,
) {
    let mut buf = [0u8; 64];

    loop {
        match rx.read(&mut buf).await {
            Ok(len) => {
                out.write(&buf[..len]).await;
                trace!("uart rx task received: {}", &buf[..len]);
            }
            Err(e) => warn!("uart rx: {}", e),
        }
    }
}

impl ErrorType for Uart {
    type Error = Infallible;
}

impl Read for Uart {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        Ok(self.rx.read(buf).await)
    }
}

impl Write for Uart {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        Ok(self.tx.write(buf).await)
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }
}
