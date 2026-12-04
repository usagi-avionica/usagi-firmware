#![no_std]
#![no_main]

mod bsp;

use bsp::{
    Bsp,
    can::Can,
    rtc::{Clock, Rtc},
    usb::Usb,
};
use defmt::{debug, error, warn};
use defmt_rtt as _;
use embassy_executor::{Spawner, main, task};
use embassy_stm32::rtc::RtcError;
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, pubsub::PubSubChannel,
};
use embassy_time::{Instant, Timer};
use embedded_io_async::{Read, Write};
use panic_probe as _;
use protocol::packet::{COBS_MAX_SIZE, ErrorCode, Message, Node, Packet, Request, Response};

/// This board.
const NODE: Node = Node::Core;

// Messages published on the bus, by any node.
static MSG: PubSubChannel<CriticalSectionRawMutex, (Message, Node), 64, 4, 1> =
    PubSubChannel::new();
// Requests addressed to this board, with the node that made them.
static REQ: Channel<CriticalSectionRawMutex, (Request, Node), 8> = Channel::new();

#[main]
async fn main(spawner: Spawner) {
    let bsp = Bsp::init(spawner).await;

    spawner.spawn(can_rx_router(bsp.can, bsp.usb).unwrap());
    spawner.spawn(usb_rx_router(bsp.can, bsp.usb).unwrap());
    spawner.spawn(request_exec(bsp.can, bsp.rtc, bsp.clock).unwrap());
    spawner.spawn(heartbeat_tx(bsp.can).unwrap());
}

/// Dispatch every packet on the bus, including the ones this board sends
/// (the CAN driver echoes them back).
///
/// The core is the ground station's gateway: messages and anything addressed
/// to [`Node::Ground`] go out over USB.
#[task]
async fn can_rx_router(can: Can, mut usb: Usb) {
    let mut buf = [0u8; COBS_MAX_SIZE];
    let msg_tx = MSG.immediate_publisher();
    let req_tx = REQ.sender();

    loop {
        let (frame, timestamp) = can.read().await.parts();

        let packet = match Packet::from_frame(&frame) {
            Ok(packet) => {
                debug!("can rx router: received {} at {}", packet, timestamp);
                packet
            }
            Err(e) => {
                error!("can rx router: received invalid packet: {}", e);
                continue;
            }
        };

        if let Packet::Message { msg, from } = packet {
            msg_tx.publish_immediate((msg, from));
        }

        match packet.destination() {
            // `None` is a message: for everyone.
            None | Some(Node::Ground) => {
                if let Err(e) = usb.write_all(packet.to_cobs(&mut buf)).await {
                    error!("can rx router: failed to route {} to usb: {}", packet, e);
                }
            }
            Some(NODE) => match packet {
                Packet::Request { req, from, .. } => {
                    if req_tx.try_send((req, from)).is_err() {
                        // The requester is still owed an answer.
                        warn!("can rx router: request queue full, refusing {}", req);
                        let reply = Packet::reply(NODE, from, &req, Err(ErrorCode::Failed));
                        can.write(reply.to_frame()).await;
                    }
                }
                // The core makes no requests of its own yet.
                _ => warn!("can rx router: unexpected {}", packet),
            },
            // Traffic between other boards. Unreachable until there are any.
            #[allow(unreachable_patterns)]
            Some(_) => {}
        }
    }
}

/// Put the ground station's requests on the bus.
#[task]
async fn usb_rx_router(can: Can, mut usb: Usb) {
    // Raw bytes from one USB read. A read returns whatever bytes are available:
    // a frame can span several reads, and one read can hold several frames.
    let mut chunk = [0u8; 64];

    // The frame being assembled, and how many bytes of it are filled.
    let mut frame = [0u8; COBS_MAX_SIZE];
    let mut frame_len = 0;
    // Set when the frame doesn't fit in `frame`: it is dropped at its 0x00.
    let mut frame_overflowed = false;

    loop {
        let Ok(chunk_len) = usb.read(&mut chunk).await;

        for &byte in &chunk[..chunk_len] {
            // Not the COBS delimiter (0x00): add the byte to the frame and keep going.
            if byte != 0 {
                if frame_len < frame.len() {
                    frame[frame_len] = byte;
                    frame_len += 1;
                } else {
                    frame_overflowed = true;
                }
                continue;
            }

            // The delimiter: the frame is complete. Take it, and reset the
            // state so the next byte starts a new frame.
            let complete_len = frame_len;
            let overflowed = frame_overflowed;
            frame_len = 0;
            frame_overflowed = false;

            if overflowed {
                error!("usb rx router: frame longer than {} bytes", COBS_MAX_SIZE);
                continue;
            }
            // Empty frame, e.g. a lone 0x00 sent by the host to resync.
            if complete_len == 0 {
                continue;
            }

            let packet = match Packet::from_cobs(&mut frame[..complete_len]) {
                Ok(packet) => {
                    debug!("usb rx router: received {}", packet);
                    packet
                }
                Err(e) => {
                    error!("usb rx router: received invalid packet: {}", e);
                    continue;
                }
            };

            match packet {
                // Every request goes on the bus, even one for the core: the
                // echo brings it back to `can_rx_router`, the one place
                // requests are dispatched. Waiting for queue space
                // backpressures the host instead of dropping its requests.
                Packet::Request {
                    from: Node::Ground, ..
                } => can.write(packet.to_frame()).await,
                _ => error!(
                    "usb rx router: host may only send requests from ground: {}",
                    packet
                ),
            }
        }
    }
}

/// Carry out the requests addressed to the core and answer each one.
#[task]
async fn request_exec(can: Can, rtc: Rtc, clock: Clock) {
    let req_rx = REQ.receiver();

    loop {
        let (req, from) = req_rx.receive().await;

        let result = match req {
            Request::SetTime { unix_us } => match rtc.set_unix_us(*unix_us) {
                Ok(()) => Ok(Response::SetTime {}),
                Err(RtcError::InvalidDateTime(_)) => Err(ErrorCode::Rejected),
                Err(e) => {
                    error!("request exec: failed to set time: {}", e);
                    Err(ErrorCode::Failed)
                }
            },
            Request::GetTime {} => match clock.unix_us() {
                Some(unix_us) => Ok(Response::GetTime {
                    unix_us: unix_us.into(),
                }),
                None => Err(ErrorCode::Failed),
            },
        };

        let reply = Packet::reply(NODE, from, &req, result);
        debug!("request exec: {} -> {}", req, reply);
        can.write(reply.to_frame()).await;
    }
}

/// Regularly send a heartbeat on the CAN bus.
#[task]
async fn heartbeat_tx(can: Can) {
    loop {
        let packet = Packet::Message {
            msg: Message::Heartbeat {
                uptime_ms: (Instant::now().as_millis() as u32).into(),
            },
            from: NODE,
        };
        can.write(packet.to_frame()).await;
        debug!("can: sent {}", packet);
        Timer::after_secs(1).await;
    }
}
