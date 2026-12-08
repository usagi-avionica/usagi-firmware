use embassy_stm32::{
    Config, Peripherals, init,
    rcc::{
        AHBPrescaler, APBPrescaler, Hse, HseMode, LsConfig, Pll, PllMul, PllPDiv, PllPreDiv,
        PllQDiv, PllRDiv, PllSource, Sysclk,
        mux::{Clk48sel, Fdcansel, I2csel},
    },
    time::Hertz,
};

const HSE_CLOCK: Hertz = Hertz(24_000_000);

pub fn config_clocks() -> Peripherals {
    let mut config = Config::default();

    config.rcc.hse = Some(Hse {
        freq: HSE_CLOCK,
        mode: HseMode::Oscillator,
    });

    config.rcc.pll = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV6,
        mul: PllMul::MUL80,
        divp: Some(PllPDiv::DIV2),
        divq: Some(PllQDiv::DIV4),
        divr: Some(PllRDiv::DIV2),
    });

    config.rcc.ahb_pre = AHBPrescaler::DIV1;
    config.rcc.apb1_pre = APBPrescaler::DIV1;
    config.rcc.apb2_pre = APBPrescaler::DIV1;
    config.rcc.sys = Sysclk::PLL1_R;
    config.rcc.mux.clk48sel = Clk48sel::HSI48;
    config.rcc.mux.fdcansel = Fdcansel::PLL1_Q;

    // I2C3 from HSI16 rather than PCLK1 to work around an embassy-stm32 (0.6.0)
    // bug: its I2C timing calculation doesn't keep SCLDEL and SDADEL within
    // their 4-bit fields, so at 160 MHz they wrap (39 -> 7, 20 -> 4) and leave
    // the data setup time at exactly the 100 ns minimum. At 16 MHz every field
    // fits: TIMINGR = 0x00740C19 for 400 kHz.
    config.rcc.mux.i2c3sel = I2csel::HSI;

    // RTC from the 32.768 kHz crystal (Embassy's default is the LSI).
    // Changing the source resets the backup domain once, losing the RTC time.
    config.rcc.ls = LsConfig::default_lse();

    init(config)
}
