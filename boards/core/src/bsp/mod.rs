pub mod buzzer;
pub mod can;
pub mod clocks;
pub mod i2c;
pub mod irq;
pub mod led;
pub mod memory;
pub mod rtc;
pub mod spi;
pub mod uart;
pub mod usb;

use buzzer::Buzzer;
use can::Can;
use clocks::config_clocks;
use embassy_executor::Spawner;
use embassy_stm32::{
    gpio::Level,
    spi::{Mode, Phase, Polarity},
    time::Hertz,
    usart::{DataBits, Parity, StopBits},
};
use embassy_time::Duration;
use heapless::vec::Vec;
use i2c::{I2c, I2cBus};
use irq::Irq;
use led::Led;
use memory::Memory;
use rtc::{Clock, Rtc};
use spi::{Spi, SpiBus};
use static_cell::StaticCell;
use uart::Uart;
use usb::Usb;

static STATUS_LED: led::State = led::State::new();
static STATUS_BUZZER: buzzer::State = buzzer::State::new();
static USART2: uart::State = uart::State::new();
static I2C3: StaticCell<I2cBus> = StaticCell::new();
static SPI1: StaticCell<SpiBus> = StaticCell::new();
static SPI2: StaticCell<SpiBus> = StaticCell::new();
static FDCAN2: can::State = can::State::new();

/// Board support package
pub struct Bsp {
    pub led: Led,
    pub buzzer: Buzzer,
    pub swd_uart: Uart,
    pub usb: Usb,
    pub i2c: I2c,
    pub spi_memory: Spi,
    pub memory: Memory,
    pub spi: Spi,
    pub can: Can,
    pub rtc: Rtc,
    pub clock: Clock,
}

impl Bsp {
    pub async fn init(spawner: Spawner) -> Self {
        let p = config_clocks();

        let config = rtc::Config {
            p: p.RTC,
            subsec_freq: Hertz(256),
        };

        let (rtc, clock) = Rtc::init(config);

        let config = led::Config {
            spawner,
            pin: p.PA0,
            state: &STATUS_LED,
        };

        let led = Led::init(config);

        led.set_routine(Vec::from_array([
            (Level::High, Duration::from_millis(500)),
            (Level::Low, Duration::from_millis(500)),
        ]));

        let config = buzzer::Config {
            spawner,
            tim: p.TIM1,
            state: &STATUS_BUZZER,
            pin: p.PC3,
            freq: Hertz(4000),
        };

        let buzzer = Buzzer::init(config);

        buzzer.set_routine(Vec::from_array([
            (Level::High, Duration::from_millis(5)),
            (Level::Low, Duration::from_millis(290)),
            (Level::High, Duration::from_millis(5)),
            (Level::Low, Duration::from_millis(1700)),
        ]));

        let config = uart::Config {
            spawner: spawner,
            p: p.USART2,
            state: &USART2,
            tx_pin: p.PA2,
            rx_pin: p.PA3,
            tx_dma: p.DMA1_CH2,
            rx_dma: p.DMA1_CH1,
            irq: Irq,
            baudrate: 115200,
            data_bits: DataBits::DataBits8,
            stop_bits: StopBits::STOP1,
            parity: Parity::ParityEven,
        };

        let swd_uart = Uart::init(config);

        let config = usb::Config {
            spawner,
            p: p.USB,
            irq: Irq,
            dp: p.PA12,
            dm: p.PA11,
            vid: 0xDEAD,
            pid: 0xBEEF,
            manufacturer: Some("Usagi Avionica"),
            product: Some("Usagi Core"),
            serial_number: Some("0001"),
        };

        let usb = Usb::init(config);

        let config = i2c::Config {
            p: p.I2C3,
            cell: &I2C3,
            scl_pin: p.PC8,
            sda_pin: p.PC9,
            tx_dma: p.DMA1_CH4,
            rx_dma: p.DMA1_CH3,
            irq: Irq,
            frequency: Hertz(400_000),
        };

        let i2c = I2c::init(config);

        let config = spi::Config {
            p: p.SPI1,
            cell: &SPI1,
            sck_pin: p.PA5,
            mosi_pin: p.PA7,
            miso_pin: p.PA6,
            tx_dma: p.DMA1_CH8,
            rx_dma: p.DMA1_CH7,
            irq: Irq,
            frequency: Hertz(5_000_000),
            mode: Mode {
                polarity: Polarity::IdleLow,
                phase: Phase::CaptureOnFirstTransition,
            },
        };

        let spi_memory = Spi::init(config);

        let memory = match Memory::init(spi_memory.new_device(p.PA4)).await {
            Ok(memory) => memory,
            Err(e) => panic!("failed to initialize memory: {}", e),
        };

        let config = spi::Config {
            p: p.SPI2,
            cell: &SPI2,
            sck_pin: p.PB13,
            mosi_pin: p.PB15,
            miso_pin: p.PB14,
            tx_dma: p.DMA1_CH6,
            rx_dma: p.DMA1_CH5,
            irq: Irq,
            frequency: Hertz(5_000_000),
            mode: Mode {
                polarity: Polarity::IdleLow,
                phase: Phase::CaptureOnFirstTransition,
            },
        };

        let spi = Spi::init(config);

        let config = can::Config {
            spawner,
            p: p.FDCAN2,
            state: &FDCAN2,
            can_tx: p.PB6,
            can_rx: p.PB5,
            irq: Irq,
            nominal_bitrate: 1_000_000,
            data_bitrate: 5_000_000,
            loopback: true,
            silent: false,
        };

        let can = Can::init(config);

        Self {
            led,
            buzzer,
            swd_uart,
            usb,
            i2c,
            spi_memory,
            memory,
            spi,
            can,
            rtc,
            clock,
        }
    }
}
