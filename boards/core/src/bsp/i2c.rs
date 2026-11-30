use super::irq::Irq;
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_stm32::{
    Peri, dma,
    i2c::{
        self, ErrorInterruptHandler, EventInterruptHandler, Instance, Master, RxDma, SclPin,
        SdaPin, TxDma,
    },
    interrupt::typelevel::Binding,
    mode::Async,
    time::Hertz,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use static_cell::StaticCell;

pub type I2cBus = Mutex<CriticalSectionRawMutex, i2c::I2c<'static, Async, Master>>;

pub struct Config<T, Scl, Sda, Tx, Rx>
where
    T: Instance,
    Scl: SclPin<T>,
    Sda: SdaPin<T>,
    Tx: TxDma<T>,
    Rx: RxDma<T>,
{
    pub p: Peri<'static, T>,
    pub cell: &'static StaticCell<I2cBus>,
    pub scl_pin: Peri<'static, Scl>,
    pub sda_pin: Peri<'static, Sda>,
    pub tx_dma: Peri<'static, Tx>,
    pub rx_dma: Peri<'static, Rx>,
    pub irq: Irq,
    pub frequency: Hertz,
}

pub struct I2c {
    i2c: &'static I2cBus,
}

impl I2c {
    pub fn init<T, Scl, Sda, Tx, Rx>(config: Config<T, Scl, Sda, Tx, Rx>) -> Self
    where
        T: Instance,
        Scl: SclPin<T>,
        Sda: SdaPin<T>,
        Tx: TxDma<T>,
        Rx: RxDma<T>,
        Irq: Binding<T::EventInterrupt, EventInterruptHandler<T>>
            + Binding<T::ErrorInterrupt, ErrorInterruptHandler<T>>
            + Binding<Tx::Interrupt, dma::InterruptHandler<Tx>>
            + Binding<Rx::Interrupt, dma::InterruptHandler<Rx>>,
    {
        let Config {
            p,
            cell,
            scl_pin,
            sda_pin,
            tx_dma,
            rx_dma,
            irq,
            frequency,
        } = config;

        let mut config = i2c::Config::default();
        config.frequency = frequency;

        let i2c = i2c::I2c::new(p, scl_pin, sda_pin, tx_dma, rx_dma, irq, config);

        let i2c = cell.init(Mutex::new(i2c));

        Self { i2c }
    }

    pub fn new_device(
        &self,
    ) -> I2cDevice<'static, CriticalSectionRawMutex, i2c::I2c<'static, Async, Master>> {
        I2cDevice::new(self.i2c)
    }
}
