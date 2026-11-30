use super::irq::Irq;
use embassy_stm32::{
    Peri, dma,
    gpio::{Level, Output, Pin, Speed},
    interrupt::typelevel::Binding,
    mode::Async,
    spi::{self, Instance, MisoPin, Mode, MosiPin, RxDma, SckPin, TxDma, mode::Master},
    time::Hertz,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use static_cell::StaticCell;

pub type SpiBus = Mutex<CriticalSectionRawMutex, spi::Spi<'static, Async, Master>>;
pub type SpiDevice = embassy_embedded_hal::shared_bus::asynch::spi::SpiDevice<
    'static,
    CriticalSectionRawMutex,
    spi::Spi<'static, Async, Master>,
    Output<'static>,
>;

pub struct Config<T, Sck, Mosi, Miso, Tx, Rx>
where
    T: Instance,
    Sck: SckPin<T>,
    Mosi: MosiPin<T>,
    Miso: MisoPin<T>,
    Tx: TxDma<T>,
    Rx: RxDma<T>,
{
    pub p: Peri<'static, T>,
    pub cell: &'static StaticCell<SpiBus>,
    pub sck_pin: Peri<'static, Sck>,
    pub mosi_pin: Peri<'static, Mosi>,
    pub miso_pin: Peri<'static, Miso>,
    pub tx_dma: Peri<'static, Tx>,
    pub rx_dma: Peri<'static, Rx>,
    pub irq: Irq,
    pub frequency: Hertz,
    pub mode: Mode,
}

pub struct Spi {
    spi: &'static SpiBus,
}

impl Spi {
    pub fn init<T, Sck, Mosi, Miso, Tx, Rx>(config: Config<T, Sck, Mosi, Miso, Tx, Rx>) -> Self
    where
        T: Instance,
        Sck: SckPin<T>,
        Mosi: MosiPin<T>,
        Miso: MisoPin<T>,
        Tx: TxDma<T>,
        Rx: RxDma<T>,
        Irq: Binding<Tx::Interrupt, dma::InterruptHandler<Tx>>
            + Binding<Rx::Interrupt, dma::InterruptHandler<Rx>>,
    {
        let Config {
            p,
            cell,
            sck_pin,
            mosi_pin,
            miso_pin,
            tx_dma,
            rx_dma,
            irq,
            frequency,
            mode,
        } = config;

        let mut config = spi::Config::default();
        config.frequency = frequency;
        config.mode = mode;

        let spi = spi::Spi::new(p, sck_pin, mosi_pin, miso_pin, tx_dma, rx_dma, irq, config);

        let spi = cell.init(Mutex::new(spi));

        Self { spi }
    }

    pub fn new_device(&self, cs: Peri<'static, impl Pin>) -> SpiDevice {
        let cs = Output::new(cs, Level::High, Speed::VeryHigh);
        SpiDevice::new(self.spi, cs)
    }
}
