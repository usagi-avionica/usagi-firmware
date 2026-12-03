#![no_std]
#![no_main]

mod bsp;

use bsp::{Bsp, can::Can, usb::Usb};
use defmt::{debug, warn};
use defmt_rtt as _;
use embassy_executor::{Spawner, main, task};
use embassy_time::{Instant, Timer};
use panic_probe as _;
use protocol::can::{COBS_MAX_SIZE, Node, Packet, Telemetry};

#[main]
async fn main(spawner: Spawner) {
    let bsp = Bsp::init(spawner).await;

    spawner.spawn(bus_rx(bsp.can, bsp.usb).unwrap());
    spawner.spawn(status(bsp.can).unwrap());
}

#[task]
async fn bus_rx(can: Can, mut usb: Usb) {
    let mut buf = [0u8; COBS_MAX_SIZE];

    loop {
        let envelope = can.read().await;

        let (frame, _timestamp) = envelope.parts();

        let packet = match Packet::from_frame(&frame) {
            Ok(packet) => packet,
            Err(e) => {
                warn!("can: received invalid message: {}", e);
                continue;
            }
        };
        debug!("can: received {}", packet);

        // Relay the received packet over to USB.
        if usb.try_write(packet.to_cobs(&mut buf)).is_err() {
            debug!("usb: tx buffer full, dropping {}", packet);
        }
    }
}

/// Regularly send a status message on the CAN bus.
#[task]
async fn status(can: Can) {
    loop {
        let packet = Packet::Telemetry {
            msg: Telemetry::Status {
                uptime_ms: (Instant::now().as_millis() as u32).into(),
            },
            from: Node::Core,
        };
        can.write(packet.to_frame()).await;
        debug!("can: sent {}", packet);
        Timer::after_secs(1).await;
    }
}
