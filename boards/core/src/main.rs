#![no_std]
#![no_main]

mod bsp;

use bsp::{Bsp, can::Can};
use defmt::{debug, warn};
use defmt_rtt as _;
use embassy_executor::{Spawner, main, task};
use embassy_time::{Instant, Timer};
use panic_probe as _;
use protocol::can::{Message, Node};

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

        let (node, message) = match Message::from_frame(&frame) {
            Ok((node, message)) => (node, message),
            Err(e) => {
                warn!("can: received invalid message: {}", e);
                break;
            }
        };
        debug!("can: received {} from {}", message, node);
    }
}

/// Regularly send a status message on the CAN bus.
#[task]
async fn status(can: Can) {
    loop {
        let message = Message::Status {
            uptime_ms: Instant::now().as_millis() as u32,
        };
        can.write(message.to_frame(Node::Core)).await;
        debug!("can: sent {}", message);
        Timer::after_secs(1).await;
    }
}
