use super::irq::Irq;
use core::{
    convert::Infallible,
    sync::atomic::{AtomicBool, Ordering},
};
use defmt::{error, trace, warn};
use embassy_executor::{Spawner, task};
use embassy_futures::select::select;
use embassy_stm32::{
    Peri,
    peripherals::{PA11, PA12, USB},
    usb::Driver,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, pipe::Pipe, signal::Signal};
use embassy_usb::{
    Builder, Handler, UsbDevice,
    class::cdc_acm::{CdcAcmClass, ControlChanged, Receiver, Sender, State},
    driver::EndpointError,
};
use embedded_io_async::{ErrorType, Read, Write};
use static_cell::StaticCell;

pub use embassy_sync::pipe::{TryReadError, TryWriteError};

const BUF_LEN: usize = 256;
const USB_MAX_PACKET_SIZE: u16 = 64;

static TX_PIPE: Pipe<CriticalSectionRawMutex, BUF_LEN> = Pipe::new(); // board -> usb
static RX_PIPE: Pipe<CriticalSectionRawMutex, BUF_LEN> = Pipe::new(); // usb -> board

static CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static MSOS_DESCRIPTOR: StaticCell<[u8; 0]> = StaticCell::new();
static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
static STATE: StaticCell<State<'static>> = StaticCell::new();
static HANDLER: StaticCell<UsbEventHandler> = StaticCell::new();
static CONNECTED: AtomicBool = AtomicBool::new(false);
static BUS_STATE: UsbBusState = UsbBusState {
    configured: AtomicBool::new(false),
    suspended: AtomicBool::new(false),
    changed: Signal::new(),
};

struct UsbBusState {
    configured: AtomicBool,
    suspended: AtomicBool,
    changed: Signal<CriticalSectionRawMutex, ()>,
}

impl UsbBusState {
    fn set(&self, configured: bool, suspended: bool) {
        self.configured.store(configured, Ordering::Relaxed);
        self.suspended.store(suspended, Ordering::Relaxed);
        self.changed.signal(());
    }

    fn active(&self) -> bool {
        self.configured.load(Ordering::Relaxed) && !self.suspended.load(Ordering::Relaxed)
    }
}

pub struct Config {
    pub spawner: Spawner,
    pub p: Peri<'static, USB>,
    pub irq: Irq,
    pub dp: Peri<'static, PA12>,
    pub dm: Peri<'static, PA11>,
    pub vid: u16,
    pub pid: u16,
    pub manufacturer: Option<&'static str>,
    pub product: Option<&'static str>,
    pub serial_number: Option<&'static str>,
}

#[derive(Clone, Copy)]
pub struct Usb {
    tx: &'static Pipe<CriticalSectionRawMutex, BUF_LEN>,
    rx: &'static Pipe<CriticalSectionRawMutex, BUF_LEN>,
}

impl Usb {
    pub fn init(config: Config) -> Self {
        let Config {
            spawner,
            p,
            irq,
            dp,
            dm,
            vid,
            pid,
            manufacturer,
            product,
            serial_number,
        } = config;

        let driver = Driver::new(p, irq, dp, dm);

        let mut config = embassy_usb::Config::new(vid, pid);
        config.manufacturer = manufacturer;
        config.product = product;
        config.serial_number = serial_number;

        let mut builder = Builder::new(
            driver,
            config,
            CONFIG_DESCRIPTOR.init([0; 256]),
            BOS_DESCRIPTOR.init([0; 256]),
            MSOS_DESCRIPTOR.init([]),
            CONTROL_BUF.init([0; 64]),
        );
        builder.handler(HANDLER.init(UsbEventHandler));

        let class = CdcAcmClass::new(&mut builder, STATE.init(State::new()), USB_MAX_PACKET_SIZE);

        let (tx, rx, ctrl) = class.split_with_control();

        let device = builder.build();

        match tx_task(tx, &TX_PIPE) {
            Ok(token) => spawner.spawn(token),
            Err(e) => error!("usb tx task: {}", e),
        };
        match rx_task(rx, &RX_PIPE) {
            Ok(token) => spawner.spawn(token),
            Err(e) => error!("usb rx task: {}", e),
        };
        match state_task(ctrl) {
            Ok(token) => spawner.spawn(token),
            Err(e) => error!("usb state task: {}", e),
        };
        match usb_task(device) {
            Ok(token) => spawner.spawn(token),
            Err(e) => error!("usb task: {}", e),
        };

        Self {
            tx: &TX_PIPE,
            rx: &RX_PIPE,
        }
    }
}

struct UsbEventHandler;

impl Handler for UsbEventHandler {
    fn enabled(&mut self, enabled: bool) {
        if !enabled {
            BUS_STATE.set(false, false);
        }
    }

    fn reset(&mut self) {
        BUS_STATE.set(false, false);
    }

    fn configured(&mut self, configured: bool) {
        BUS_STATE.set(configured, BUS_STATE.suspended.load(Ordering::Relaxed));
    }

    fn suspended(&mut self, suspended: bool) {
        BUS_STATE.set(BUS_STATE.configured.load(Ordering::Relaxed), suspended);
    }
}

#[task]
async fn usb_task(mut usb: UsbDevice<'static, Driver<'static, USB>>) {
    usb.run().await;
}

#[task]
async fn state_task(control: ControlChanged<'static>) {
    loop {
        let connected = BUS_STATE.active() && control.dtr();
        let was_connected = CONNECTED.swap(connected, Ordering::Relaxed);

        match (was_connected, connected) {
            (false, true) => {
                trace!("usb link up");
            }
            (true, false) => {
                trace!("usb link down");
                TX_PIPE.clear();
            }
            _ => {}
        }

        select(control.control_changed(), BUS_STATE.changed.wait()).await;
    }
}

#[task]
async fn tx_task(
    mut tx: Sender<'static, Driver<'static, USB>>,
    src: &'static Pipe<CriticalSectionRawMutex, BUF_LEN>,
) {
    let mut buf = [0u8; USB_MAX_PACKET_SIZE as _];

    loop {
        tx.wait_connection().await;
        trace!("usb tx task connected");

        loop {
            let len = src.read(&mut buf).await;
            if let Err(e) = tx.write_packet(&buf[..len]).await {
                warn!("usb tx task: {}", e);
                break;
            }

            trace!("usb tx task sent: {}", &buf[..len]);

            if len == USB_MAX_PACKET_SIZE.into()
                && src.is_empty()
                && tx.write_packet(&[]).await.is_err()
            {
                break;
            }
        }
    }
}

#[task]
async fn rx_task(
    mut rx: Receiver<'static, Driver<'static, USB>>,
    out: &'static Pipe<CriticalSectionRawMutex, BUF_LEN>,
) {
    let mut buf = [0u8; USB_MAX_PACKET_SIZE as _];

    loop {
        rx.wait_connection().await;
        trace!("usb rx task connected");

        loop {
            match rx.read_packet(&mut buf).await {
                Ok(len) => {
                    trace!("usb rx task received: {}", &buf[..len]);
                    out.write(&buf[..len]).await;
                }
                Err(EndpointError::Disabled) => break,
                Err(EndpointError::BufferOverflow) => warn!("usb rx task buffer overflow"),
            }
        }
        trace!("usb rx task disconnected");
    }
}

impl Usb {
    pub fn try_write(&mut self, buf: &[u8]) -> Result<(), TryWriteError> {
        if buf.is_empty() || !CONNECTED.load(Ordering::Relaxed) {
            return Ok(());
        }

        if self.tx.free_capacity() < buf.len() {
            return Err(TryWriteError::Full);
        }

        let mut rest = buf;
        while !rest.is_empty() {
            let n = self.tx.try_write(rest)?;
            rest = &rest[n..];
        }
        Ok(())
    }

    pub fn try_read(&mut self, buf: &mut [u8]) -> Result<usize, TryReadError> {
        if buf.is_empty() {
            return Ok(0);
        }
        let mut n = self.rx.try_read(buf)?;

        if n < buf.len() {
            n += self.rx.try_read(&mut buf[n..]).unwrap_or(0);
        }
        Ok(n)
    }
}

impl ErrorType for Usb {
    type Error = Infallible;
}

impl Read for Usb {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        Ok(self.rx.read(buf).await)
    }
}

impl Write for Usb {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        if !CONNECTED.load(Ordering::Relaxed) {
            return Ok(buf.len());
        }

        let len = self.tx.write(buf).await;

        if !CONNECTED.load(Ordering::Relaxed) {
            self.tx.clear();
        }

        Ok(len)
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }
}
