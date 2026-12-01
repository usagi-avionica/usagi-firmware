#![no_std]
#![no_main]

mod bsp;

use bsp::{Bsp, can::Can, uart::Uart, usb::Usb};
use defmt::{debug, warn};
use defmt_rtt as _;
use embassy_executor::{Spawner, main, task};
use embassy_time::{Instant, Timer};
use panic_probe as _;
use protocol::can::{Node, Packet, Telemetry};

#[main]
async fn main(spawner: Spawner) {
    let bsp = Bsp::init(spawner).await;

    spawner.spawn(can_rx(bsp.can).unwrap());
    spawner.spawn(status(bsp.can).unwrap());
}

#[task]
async fn can_rx(can: Can) {
    loop {
        let envelope = can.read().await;

        let (frame, timestamp) = envelope.parts();

        let packet = match Packet::from_frame(&frame) {
            Ok(packet) => packet,
            Err(e) => {
                warn!("can: received invalid message: {}", e);
                continue;
            }
        };
        debug!("can: received {}", packet);
    }
}

/// Regularly send a status message on the CAN bus.
#[task]
async fn status(can: Can) {
    loop {
        let packet = Packet::Telemetry {
            msg: Telemetry::Status {
                uptime_ms: Instant::now().as_millis() as u32,
            },
            from: Node::Core,
        };
        can.write(packet.to_frame()).await;
        debug!("can: sent {}", packet);
        Timer::after_secs(1).await;
    }
}
