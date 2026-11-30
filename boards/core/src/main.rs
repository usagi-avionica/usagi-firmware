#![no_std]
#![no_main]

mod bsp;

use bsp::*;
use defmt_rtt as _;
use embassy_executor::{Spawner, main};
use panic_probe as _;

#[main]
async fn main(spawner: Spawner) {
    let bsp = Bsp::init(spawner).await;
}
