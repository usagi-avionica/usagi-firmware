use embassy_stm32::{
    Config, Peripherals, init,
    rcc::{
        AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllPDiv, PllPreDiv, PllQDiv,
        PllRDiv, PllSource, Sysclk,
        mux::{Clk48sel, Fdcansel},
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

    init(config)
}
