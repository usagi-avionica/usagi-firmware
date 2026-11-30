use embassy_stm32::{
    bind_interrupts, can, dma, i2c,
    peripherals::{
        DMA1_CH1, DMA1_CH2, DMA1_CH3, DMA1_CH4, DMA1_CH5, DMA1_CH6, DMA1_CH7, DMA1_CH8, FDCAN2,
        I2C3, USART2, USB,
    },
    usart, usb,
};

bind_interrupts!(pub struct Irq {
    USB_LP => usb::InterruptHandler<USB>;
    FDCAN2_IT0 => can::IT0InterruptHandler<FDCAN2>;
    FDCAN2_IT1 => can::IT1InterruptHandler<FDCAN2>;
    USART2 => usart::InterruptHandler<USART2>;
    DMA1_CHANNEL2 => dma::InterruptHandler<DMA1_CH2>; // USART2_TX
    DMA1_CHANNEL1 => dma::InterruptHandler<DMA1_CH1>; // USART2_RX
    I2C3_EV => i2c::EventInterruptHandler<I2C3>;
    I2C3_ER => i2c::ErrorInterruptHandler<I2C3>;
    DMA1_CHANNEL4 => dma::InterruptHandler<DMA1_CH4>; // I2C3_TX
    DMA1_CHANNEL3 => dma::InterruptHandler<DMA1_CH3>; // I2C3_RX
    DMA1_CHANNEL8 => dma::InterruptHandler<DMA1_CH8>; // SPI1_TX
    DMA1_CHANNEL7 => dma::InterruptHandler<DMA1_CH7>; // SPI1_RX
    DMA1_CHANNEL6 => dma::InterruptHandler<DMA1_CH6>; // SPI2_TX
    DMA1_CHANNEL5 => dma::InterruptHandler<DMA1_CH5>; // SPI2_RX
});
