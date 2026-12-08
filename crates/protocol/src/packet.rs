//! CAN wire format.
//!
//! Two kinds of traffic share the bus:
//!
//! - **Messages** are published by a node for anyone listening: telemetry,
//!   heartbeats, faults. Nobody answers them. They use standard 11-bit ids,
//!   which keeps the high-rate sensor streams as short as possible.
//! - **Services** are a [`Request`] from one node to another, answered by
//!   exactly one [`Response`] or [`ErrorCode`] sent back to the requester.
//!   Any node can make requests. They carry both nodes, so they use extended
//!   29-bit ids; they are rare, so the longer frames cost little.
//!
//! Standard id (11 bits), for messages:
//!
//! ```text
//! [1][msg:6][src:4]
//! ```
//!
//! Extended id (29 bits), for services:
//!
//! ```text
//! [0][msg:6][kind:2][dst:4][src:4][reserved:12, zero]
//! ```
//!
//! | kind | data           | `msg`                           |
//! |------|----------------|---------------------------------|
//! | 0    | [`Request`]    | [`Service`] index               |
//! | 1    | [`Response`]   | [`Service`] index of the request |
//! | 2    | [`ErrorCode`]  | [`Service`] index of the request |
//!
//! For messages, requests and responses, `msg` is the variant index of the
//! payload enum and the frame data is the rest of its encoding (at most 64
//! bytes). A request and its response share `msg`: both enums are generated
//! from the one [`services!`] list, so their variants line up.
//!
//! A CAN FD frame carries 0 to 8, 12, 16, 20, 24, 32, 48 or 64 bytes. Data
//! between those lengths is padded with [`PAD`] up to the next one, so every
//! payload of at most 8 bytes also fits a classic CAN frame unchanged.
//!
//! Arbitration compares the first 11 bits. The top bit is 0 for every
//! extended id and 1 for every standard one, so every service frame outranks
//! every message. After that lower `msg` wins (earlier enum variant), then for
//! services request before response before error, then lower node ids.
//! Every id includes its sender, so two nodes never send the same id.

use crate::fixint::FixU64;
use embedded_can::{ExtendedId, Frame, Id, StandardId};
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use strum::EnumCount;

const NODE_BITS: u32 = 4;
const MSG_BITS: u32 = 6;
const KIND_BITS: u32 = 2;
const RESERVED_BITS: u32 = 12;

const NODE_MASK: u32 = (1 << NODE_BITS) - 1;
const MSG_MASK: u32 = (1 << MSG_BITS) - 1;
const KIND_MASK: u32 = (1 << KIND_BITS) - 1;
const RESERVED_MASK: u32 = (1 << RESERVED_BITS) - 1;

// Standard id: [1][msg][src].
const STD_SRC_SHIFT: u32 = 0;
const STD_MSG_SHIFT: u32 = STD_SRC_SHIFT + NODE_BITS;
const STD_TOP_SHIFT: u32 = STD_MSG_SHIFT + MSG_BITS;

// Extended id: [0][msg][kind][dst][src][reserved].
const EXT_SRC_SHIFT: u32 = RESERVED_BITS;
const EXT_DST_SHIFT: u32 = EXT_SRC_SHIFT + NODE_BITS;
const EXT_KIND_SHIFT: u32 = EXT_DST_SHIFT + NODE_BITS;
const EXT_MSG_SHIFT: u32 = EXT_KIND_SHIFT + KIND_BITS;
const EXT_TOP_SHIFT: u32 = EXT_MSG_SHIFT + MSG_BITS;

/// Max CAN FD payload.
const DATA_LEN: usize = 64;

/// Fills a frame after its data up to the next length an FD frame can carry.
/// 0xCC, as in ISO 15765-2, needs no stuff bits.
const PAD: u8 = 0xCC;

/// Worst-case size of [`Packet::to_cobs`] output: postcard size, COBS
/// overhead (1 byte per 254) and the `0x00` terminator.
pub const COBS_MAX_SIZE: usize = Packet::POSTCARD_MAX_SIZE + Packet::POSTCARD_MAX_SIZE / 254 + 2;

const _: () = assert!(STD_TOP_SHIFT + 1 == 11);
const _: () = assert!(EXT_TOP_SHIFT + 1 == 29);

const _: () = assert!(Node::COUNT <= 1 << NODE_BITS);
const _: () = assert!(Message::COUNT <= 1 << MSG_BITS);
const _: () = assert!(Service::COUNT <= 1 << MSG_BITS);

const _: () = assert!(Node::POSTCARD_MAX_SIZE <= 1);
const _: () = assert!(Message::POSTCARD_MAX_SIZE <= 1 + DATA_LEN);
const _: () = assert!(Request::POSTCARD_MAX_SIZE <= 1 + DATA_LEN);
const _: () = assert!(Response::POSTCARD_MAX_SIZE <= 1 + DATA_LEN);
const _: () = assert!(ErrorCode::POSTCARD_MAX_SIZE <= DATA_LEN);

/// Why a CAN frame could not be decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum FrameError {
    Remote,
    /// Frame carries more than 64 data bytes.
    TooLong(usize),
    /// Id outside this layout: a standard id with top bit 0, an extended id
    /// with top bit 1, kind 3, or reserved bits set.
    InvalidId(u32),
    UnknownNode(u8),
    UnknownMessage {
        kind: Kind,
        id: u8,
    },
    Decode {
        kind: Kind,
        id: u8,
    },
}

/// What a packet carries.
///
/// The discriminant is the `kind` field of an extended id (services only) and
/// the first byte of the USB encoding of a [`Packet`] (all four).
#[derive(Debug, Clone, Copy, PartialEq, Eq, strum::FromRepr, defmt::Format)]
#[repr(u8)]
pub enum Kind {
    Request = 0,
    Response = 1,
    Error = 2,
    Message = 3,
}

#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Serialize,
    Deserialize,
    strum::FromRepr,
    strum::EnumCount,
    MaxSize,
    defmt::Format,
)]
#[repr(u8)]
/// Node ID (0..=15). Lower id is higher priority.
///
/// The id is the variant's position: add new boards at the end, so existing
/// ids (and the ground station's definitions) stay put.
pub enum Node {
    Core,
    /// The ground station. It is not on the bus: a gateway (the core's USB
    /// link or the radio) sends its requests and relays responses to it.
    Ground,
}

impl Node {
    pub fn to_id(&self) -> u8 {
        *self as u8
    }

    pub fn from_id(id: u8) -> Option<Self> {
        Self::from_repr(id)
    }
}

#[derive(
    Debug, Clone, Copy, PartialEq, Serialize, Deserialize, MaxSize, strum::EnumCount, defmt::Format,
)]
/// Published by a node for anyone listening (0..=63). Lower id is higher
/// priority.
///
/// When adding new variants remember that position is important:
///
/// higher in the enum means higher priority.
///
/// A sensor message's `ts` is the Unix time of the sample on the node's
/// clock, which the core's heartbeat sets (see [`crate::time`]); 0 while the
/// node has no time yet.
pub enum Message {
    Fault {},
    /// Sent by every node once a second.
    ///
    /// The core's carries the system's time, which every other node takes
    /// (see [`crate::time`]). Every other node's carries its own time back, so
    /// the core can check that it follows.
    Heartbeat {
        /// Uptime (μs).
        uptime: FixU64,
        /// Unix time (μs, UTC) at `uptime`; `None` while the node has no time.
        unix: Option<FixU64>,
    },
    HighGAccel {
        /// Unix timestamp (μs).
        ts: FixU64,
        /// X axis (m/s²).
        x: f32,
        /// Y axis (m/s²).
        y: f32,
        /// Z axis (m/s²).
        z: f32,
    },
    Accel {
        /// Unix timestamp (μs).
        ts: FixU64,
        /// X axis (m/s²).
        x: f32,
        /// Y axis (m/s²).
        y: f32,
        /// Z axis (m/s²).
        z: f32,
    },
    Gyro {
        /// Unix timestamp (μs).
        ts: FixU64,
        /// X axis (rad/s).
        x: f32,
        /// Y axis (rad/s).
        y: f32,
        /// Z axis (rad/s).
        z: f32,
    },
    Mag {
        /// Unix timestamp (μs).
        ts: FixU64,
        /// X axis (μT).
        x: f32,
        /// Y axis (μT).
        y: f32,
        /// Z axis (μT).
        z: f32,
    },
    Pres {
        /// Unix timestamp (μs).
        ts: FixU64,
        /// Pressure (Pa).
        pres: f32,
    },
}

/// Defines the services: for each one its [`Request`] fields and the
/// [`Response`] fields it is answered with. Generating the [`Service`],
/// [`Request`] and [`Response`] enums from one list keeps their variants in
/// the same order, so a request and its response share a `msg` id.
macro_rules! services {
    ($(
        $(#[$meta:meta])*
        $name:ident { $($(#[$req_meta:meta])* $req_field:ident: $req_ty:ty),* $(,)? }
            -> { $($(#[$resp_meta:meta])* $resp_field:ident: $resp_ty:ty),* $(,)? }
    ),* $(,)?) => {
        /// Service ID (0..=63): which request a [`Request`], [`Response`] or
        /// [`Packet::Error`] is about. Lower id is higher priority.
        #[derive(
            Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, MaxSize,
            strum::FromRepr, strum::EnumCount, defmt::Format,
        )]
        #[repr(u8)]
        pub enum Service {
            $($(#[$meta])* $name,)*
        }

        /// Asks one node to do something or to report something. The node
        /// answers with exactly one [`Response`] or [`Packet::Error`].
        #[derive(
            Debug, Clone, Copy, PartialEq, Serialize, Deserialize, MaxSize,
            defmt::Format,
        )]
        pub enum Request {
            $($(#[$meta])* $name { $($(#[$req_meta])* $req_field: $req_ty),* },)*
        }

        /// The successful answer to a [`Request`] of the same service.
        #[derive(
            Debug, Clone, Copy, PartialEq, Serialize, Deserialize, MaxSize,
            defmt::Format,
        )]
        pub enum Response {
            $($(#[$meta])* $name { $($(#[$resp_meta])* $resp_field: $resp_ty),* },)*
        }

        impl Request {
            pub fn service(&self) -> Service {
                match self {
                    $(Self::$name { .. } => Service::$name,)*
                }
            }
        }

        impl Response {
            pub fn service(&self) -> Service {
                match self {
                    $(Self::$name { .. } => Service::$name,)*
                }
            }
        }
    };
}

services! {
    /// Set the global time held by the core's RTC.
    ///
    /// Microseconds since the Unix epoch (UTC). The RTC only covers years
    /// 2000 to 2099: a time outside them is answered with
    /// [`ErrorCode::Rejected`].
    SetTime {
        /// Unix timestamp since Unix Epoch (UTC) (μs).
        ts: FixU64
    } -> {},
    /// Read the global time held by the core's RTC, in microseconds since the
    /// Unix epoch (UTC). [`ErrorCode::Failed`] if the RTC has not been set.
    GetTime {} -> {
        /// Unix timestamp since Unix Epoch (UTC) (μs).
        ts: FixU64
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, MaxSize, defmt::Format)]
#[repr(u8)]
/// Why a node did not carry out a [`Request`].
pub enum ErrorCode {
    /// The node does not handle this service.
    Unsupported,
    /// The request's arguments are invalid.
    Rejected,
    /// The request was valid but the node could not carry it out.
    Failed,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, MaxSize, defmt::Format)]
/// One packet on the bus or on the USB link.
///
/// The variant order is [`Kind`]'s: it is the first byte of the USB encoding.
pub enum Packet {
    /// `from` asks `to` to carry out `req`.
    Request { req: Request, from: Node, to: Node },
    /// `from` answers the request `to` made.
    Response {
        resp: Response,
        from: Node,
        to: Node,
    },
    /// `from` could not carry out the `service` request `to` made.
    Error {
        service: Service,
        code: ErrorCode,
        from: Node,
        to: Node,
    },
    /// `from` publishes `msg` to anyone listening.
    Message { msg: Message, from: Node },
}

impl Packet {
    pub fn kind(&self) -> Kind {
        match self {
            Packet::Request { .. } => Kind::Request,
            Packet::Response { .. } => Kind::Response,
            Packet::Error { .. } => Kind::Error,
            Packet::Message { .. } => Kind::Message,
        }
    }

    /// The node that sent this packet.
    pub fn source(&self) -> Node {
        match *self {
            Packet::Request { from, .. }
            | Packet::Response { from, .. }
            | Packet::Error { from, .. }
            | Packet::Message { from, .. } => from,
        }
    }

    /// The node this packet is addressed to; `None` for a message, which is
    /// for everyone.
    pub fn destination(&self) -> Option<Node> {
        match *self {
            Packet::Request { to, .. } | Packet::Response { to, .. } | Packet::Error { to, .. } => {
                Some(to)
            }
            Packet::Message { .. } => None,
        }
    }

    /// The answer to `req`, sent by `from` back to the requester `to`.
    pub fn reply(from: Node, to: Node, req: &Request, result: Result<Response, ErrorCode>) -> Self {
        match result {
            Ok(resp) => {
                debug_assert!(resp.service() == req.service());
                Packet::Response { resp, from, to }
            }
            Err(code) => Packet::Error {
                service: req.service(),
                code,
                from,
                to,
            },
        }
    }

    pub fn to_frame<F: Frame>(&self) -> F {
        let mut buf = [0u8; 1 + DATA_LEN];

        let (id, data): (Id, &[u8]) = match *self {
            Packet::Message { msg, from } => {
                let (msg_id, data) = encode(&msg, &mut buf);
                let raw = 1 << STD_TOP_SHIFT
                    | (msg_id as u32) << STD_MSG_SHIFT
                    | (from.to_id() as u32) << STD_SRC_SHIFT;
                // Cannot fail: raw < 2^11.
                (StandardId::new(raw as u16).unwrap().into(), data)
            }
            Packet::Request { req, from, to } => {
                let (msg_id, data) = encode(&req, &mut buf);
                (service_id(Kind::Request, msg_id, from, to), data)
            }
            Packet::Response { resp, from, to } => {
                let (msg_id, data) = encode(&resp, &mut buf);
                (service_id(Kind::Response, msg_id, from, to), data)
            }
            Packet::Error {
                service,
                code,
                from,
                to,
            } => {
                // Cannot fail: size bounded by POSTCARD_MAX_SIZE asserts.
                let data = postcard::to_slice(&code, &mut buf).unwrap();
                (service_id(Kind::Error, service as u8, from, to), data)
            }
        };

        new_frame(id, data)
    }

    pub fn from_frame<F: Frame>(frame: &F) -> Result<Self, FrameError> {
        if frame.is_remote_frame() {
            return Err(FrameError::Remote);
        }
        let data = frame.data();
        if data.len() > DATA_LEN {
            return Err(FrameError::TooLong(data.len()));
        }

        match frame.id() {
            Id::Standard(id) => Self::from_standard(id.as_raw() as u32, data),
            Id::Extended(id) => Self::from_extended(id.as_raw(), data),
        }
    }

    fn from_standard(raw: u32, data: &[u8]) -> Result<Self, FrameError> {
        if raw >> STD_TOP_SHIFT != 1 {
            return Err(FrameError::InvalidId(raw));
        }
        let from = node(raw >> STD_SRC_SHIFT)?;
        let msg_id = ((raw >> STD_MSG_SHIFT) & MSG_MASK) as u8;

        let msg = decode(Kind::Message, Message::COUNT, msg_id, data)?;
        Ok(Packet::Message { msg, from })
    }

    fn from_extended(raw: u32, data: &[u8]) -> Result<Self, FrameError> {
        if raw >> EXT_TOP_SHIFT != 0 || raw & RESERVED_MASK != 0 {
            return Err(FrameError::InvalidId(raw));
        }
        let kind = Kind::from_repr(((raw >> EXT_KIND_SHIFT) & KIND_MASK) as u8)
            .filter(|kind| *kind != Kind::Message)
            .ok_or(FrameError::InvalidId(raw))?;
        let from = node(raw >> EXT_SRC_SHIFT)?;
        let to = node(raw >> EXT_DST_SHIFT)?;
        let msg_id = ((raw >> EXT_MSG_SHIFT) & MSG_MASK) as u8;

        Ok(match kind {
            Kind::Request => Packet::Request {
                req: decode(kind, Service::COUNT, msg_id, data)?,
                from,
                to,
            },
            Kind::Response => Packet::Response {
                resp: decode(kind, Service::COUNT, msg_id, data)?,
                from,
                to,
            },
            Kind::Error => Packet::Error {
                service: Service::from_repr(msg_id)
                    .ok_or(FrameError::UnknownMessage { kind, id: msg_id })?,
                code: decode_exact(data, data.len())
                    .ok_or(FrameError::Decode { kind, id: msg_id })?,
                from,
                to,
            },
            Kind::Message => unreachable!(),
        })
    }

    /// Encode as a COBS frame (0x00 terminated)
    pub fn to_cobs<'a>(&self, buf: &'a mut [u8; COBS_MAX_SIZE]) -> &'a [u8] {
        // Cannot fail: buf is sized for the worst case.
        postcard::to_slice_cobs(self, buf).unwrap()
    }

    /// Decode one COBS frame (with or without its trailing 0x00) in place.
    pub fn from_cobs(frame: &mut [u8]) -> Result<Self, postcard::Error> {
        postcard::from_bytes_cobs(frame)
    }
}

fn service_id(kind: Kind, msg_id: u8, from: Node, to: Node) -> Id {
    let raw = (msg_id as u32) << EXT_MSG_SHIFT
        | (kind as u32) << EXT_KIND_SHIFT
        | (to.to_id() as u32) << EXT_DST_SHIFT
        | (from.to_id() as u32) << EXT_SRC_SHIFT;
    // Cannot fail: raw < 2^29.
    ExtendedId::new(raw).unwrap().into()
}

/// A frame carrying `data`, padded to a length an FD frame can carry.
fn new_frame<F: Frame>(id: Id, data: &[u8]) -> F {
    let mut padded = [PAD; DATA_LEN];
    padded[..data.len()].copy_from_slice(data);
    // Cannot fail for an FD frame: data.len() <= DATA_LEN, and fd_len gives a
    // valid length. Nor for a classic one while data.len() <= 8, as then
    // nothing is padded.
    F::new(id, &padded[..fd_len(data.len())]).unwrap()
}

/// The shortest length an FD frame can carry that holds `len` bytes.
const fn fd_len(len: usize) -> usize {
    match len {
        0..=8 => len,
        9..=12 => 12,
        13..=16 => 16,
        17..=20 => 20,
        21..=24 => 24,
        25..=32 => 32,
        33..=48 => 48,
        _ => 64,
    }
}

fn node(bits: u32) -> Result<Node, FrameError> {
    let id = (bits & NODE_MASK) as u8;
    Node::from_id(id).ok_or(FrameError::UnknownNode(id))
}

/// Split the postcard encoding of `value` into its variant index (the first
/// byte) and the rest.
fn encode<'a, T: Serialize>(value: &T, buf: &'a mut [u8; 1 + DATA_LEN]) -> (u8, &'a [u8]) {
    // Cannot fail: callers' POSTCARD_MAX_SIZE is asserted <= buf.len(), and
    // the variant index is a single byte as COUNT <= 64.
    let out = postcard::to_slice(value, buf).unwrap();
    let (&msg_id, data) = out.split_first().unwrap();
    (msg_id, data)
}

/// Decode a payload enum from its variant index and the frame data.
fn decode<T: DeserializeOwned>(
    kind: Kind,
    count: usize,
    id: u8,
    data: &[u8],
) -> Result<T, FrameError> {
    if id as usize >= count {
        return Err(FrameError::UnknownMessage { kind, id });
    }

    let mut buf = [0u8; 1 + DATA_LEN];
    buf[0] = id;
    buf[1..=data.len()].copy_from_slice(data);

    decode_exact(&buf[..=data.len()], data.len()).ok_or(FrameError::Decode { kind, id })
}

/// Decode `T` from `bytes`, whose last `data_len` bytes are the frame data.
///
/// After the encoding may come only the padding [`new_frame`] adds: exactly
/// what fills the data up to its FD length, all [`PAD`]. Anything else is an
/// error, so each packet has exactly one frame.
fn decode_exact<T: DeserializeOwned>(bytes: &[u8], data_len: usize) -> Option<T> {
    let (value, rest) = postcard::take_from_bytes(bytes).ok()?;
    // The encoding is at least one byte, the variant index, and in `decode`
    // that is the one byte before the data: so `rest` lies within the data.
    let payload_len = data_len.checked_sub(rest.len())?;
    let padded = fd_len(payload_len) == data_len && rest.iter().all(|&b| b == PAD);
    padded.then_some(value)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug)]
    struct TestFrame {
        id: Id,
        data: [u8; DATA_LEN],
        len: usize,
    }

    impl Frame for TestFrame {
        /// Like an FD frame: refuses lengths the DLC cannot express.
        fn new(id: impl Into<Id>, data: &[u8]) -> Option<Self> {
            if fd_len(data.len()) != data.len() {
                return None;
            }
            let mut buf = [0; DATA_LEN];
            buf.get_mut(..data.len())?.copy_from_slice(data);
            Some(Self {
                id: id.into(),
                data: buf,
                len: data.len(),
            })
        }
        fn new_remote(_: impl Into<Id>, _: usize) -> Option<Self> {
            None
        }
        fn is_extended(&self) -> bool {
            matches!(self.id, Id::Extended(_))
        }
        fn is_remote_frame(&self) -> bool {
            false
        }
        fn id(&self) -> Id {
            self.id
        }
        fn dlc(&self) -> usize {
            self.len
        }
        fn data(&self) -> &[u8] {
            &self.data[..self.len]
        }
    }

    fn raw(id: Id) -> u32 {
        match id {
            Id::Standard(id) => id.as_raw() as u32,
            Id::Extended(id) => id.as_raw(),
        }
    }

    /// Bits that go through arbitration first: all 11 of a standard id, the
    /// top 11 of an extended one.
    fn base(id: Id) -> u32 {
        match id {
            Id::Standard(id) => id.as_raw() as u32,
            Id::Extended(id) => id.as_raw() >> 18,
        }
    }

    fn samples() -> [Packet; 6] {
        let set = Request::SetTime {
            ts: u64::MAX.into(),
        };
        [
            Packet::Request {
                req: set,
                from: Node::Ground,
                to: Node::Core,
            },
            Packet::Request {
                req: Request::GetTime {},
                from: Node::Core,
                to: Node::Ground,
            },
            Packet::reply(Node::Core, Node::Ground, &set, Ok(Response::SetTime {})),
            Packet::reply(
                Node::Core,
                Node::Ground,
                &Request::GetTime {},
                Ok(Response::GetTime {
                    ts: 1_700_000_000_000_000.into(),
                }),
            ),
            Packet::reply(Node::Core, Node::Ground, &set, Err(ErrorCode::Rejected)),
            Packet::Message {
                msg: Message::Mag {
                    ts: u64::MAX.into(),
                    x: -1.0,
                    y: 2.5,
                    z: f32::MIN,
                },
                from: Node::Ground,
            },
        ]
    }

    #[test]
    fn frame_round_trip() {
        for packet in samples() {
            let frame: TestFrame = packet.to_frame();
            assert_eq!(
                frame.is_extended(),
                packet.kind() != Kind::Message,
                "{packet:?}"
            );
            assert_eq!(Packet::from_frame(&frame), Ok(packet));
        }
    }

    #[test]
    fn cobs_round_trip() {
        for packet in samples() {
            let mut plain = [0; COBS_MAX_SIZE];
            let plain = postcard::to_slice(&packet, &mut plain).unwrap();
            assert_eq!(plain[0], packet.kind() as u8, "first byte is the kind");

            let mut buf = [0; COBS_MAX_SIZE];
            let len = packet.to_cobs(&mut buf).len();
            assert_eq!(Packet::from_cobs(&mut buf[..len]), Ok(packet));
        }
    }

    /// The USB layout the COSMOS definitions in
    /// tools/cosmos/openc3-cosmos-usagi/targets/USAGI/cmd_tlm decode.
    #[test]
    fn usb_layout() {
        let mut buf = [0; COBS_MAX_SIZE];
        let mut bytes = |p: Packet| postcard::to_slice(&p, &mut buf).unwrap().to_vec();

        let set = Request::SetTime {
            ts: 0x0102_0304_0506_0708.into(),
        };
        assert_eq!(
            bytes(Packet::Request {
                req: set,
                from: Node::Ground,
                to: Node::Core
            }),
            [0, 0, 8, 7, 6, 5, 4, 3, 2, 1, 1, 0]
        );
        assert_eq!(
            bytes(Packet::reply(
                Node::Core,
                Node::Ground,
                &Request::GetTime {},
                Err(ErrorCode::Failed)
            )),
            [2, 1, 2, 0, 1]
        );
        assert_eq!(
            bytes(Packet::Message {
                msg: Message::Heartbeat {
                    uptime: 0x0102_0304_0506_0708.into(),
                    unix: None,
                },
                from: Node::Core
            }),
            [3, 1, 8, 7, 6, 5, 4, 3, 2, 1, 0, 0]
        );
        assert_eq!(
            bytes(Packet::Message {
                msg: Message::Heartbeat {
                    uptime: 0x0102_0304_0506_0708.into(),
                    unix: Some(0x1112_1314_1516_1718.into()),
                },
                from: Node::Core
            }),
            [
                3, 1, 8, 7, 6, 5, 4, 3, 2, 1, 1, 0x18, 0x17, 0x16, 0x15, 0x14, 0x13, 0x12, 0x11, 0
            ]
        );
        assert_eq!(
            bytes(Packet::Message {
                msg: Message::Pres {
                    ts: 0x0102_0304_0506_0708.into(),
                    pres: 1.0,
                },
                from: Node::Core
            }),
            [3, 6, 8, 7, 6, 5, 4, 3, 2, 1, 0x00, 0x00, 0x80, 0x3F, 0]
        );
    }

    #[test]
    fn id_layout() {
        let frame: TestFrame = Packet::Message {
            msg: Message::Heartbeat {
                uptime: 0.into(),
                unix: None,
            },
            from: Node::Ground,
        }
        .to_frame();
        assert_eq!(raw(frame.id()), 0b1_000001_0001);

        let frame: TestFrame = Packet::Error {
            service: Service::GetTime,
            code: ErrorCode::Failed,
            from: Node::Core,
            to: Node::Ground,
        }
        .to_frame();
        assert_eq!(raw(frame.id()), 0b0_000001_10_0001_0000 << 12);
        assert_eq!(frame.data(), [2]);
    }

    #[test]
    fn services_outrank_messages() {
        let fault: TestFrame = Packet::Message {
            msg: Message::Fault {},
            from: Node::Core,
        }
        .to_frame();
        for packet in samples().into_iter().filter(|p| p.kind() != Kind::Message) {
            let frame: TestFrame = packet.to_frame();
            assert!(base(frame.id()) < base(fault.id()), "{packet:?}");
        }
    }

    #[test]
    fn request_and_response_share_msg() {
        let [req, _, resp, ..] = samples();
        let (req, resp): (TestFrame, TestFrame) = (req.to_frame(), resp.to_frame());
        let msg = |f: &TestFrame| (raw(f.id()) >> EXT_MSG_SHIFT) & MSG_MASK;
        assert_eq!(msg(&req), msg(&resp));
        assert!(raw(req.id()) < raw(resp.id()), "request before response");
    }

    #[test]
    fn rejects_foreign_ids() {
        let reserved = TestFrame::new(ExtendedId::new(1).unwrap(), &[]).unwrap();
        assert_eq!(Packet::from_frame(&reserved), Err(FrameError::InvalidId(1)));

        let low = TestFrame::new(StandardId::new(0x001).unwrap(), &[]).unwrap();
        assert_eq!(Packet::from_frame(&low), Err(FrameError::InvalidId(1)));

        let kind3 = 3 << EXT_KIND_SHIFT;
        let kind3 = TestFrame::new(ExtendedId::new(kind3).unwrap(), &[]).unwrap();
        assert!(matches!(
            Packet::from_frame(&kind3),
            Err(FrameError::InvalidId(_))
        ));
    }

    #[test]
    fn rejects_trailing_bytes() {
        let frame: TestFrame = Packet::reply(
            Node::Core,
            Node::Ground,
            &Request::GetTime {},
            Err(ErrorCode::Failed),
        )
        .to_frame();
        let long = TestFrame::new(frame.id(), &[2, 0]).unwrap();
        assert!(matches!(
            Packet::from_frame(&long),
            Err(FrameError::Decode { .. })
        ));

        // Padding only belongs after data that needs it.
        let padded = TestFrame::new(frame.id(), &[2, PAD]).unwrap();
        assert!(matches!(
            Packet::from_frame(&padded),
            Err(FrameError::Decode { .. })
        ));
    }

    /// A heartbeat with a time is 17 bytes: the first packet to need padding.
    #[test]
    fn heartbeat_padding() {
        let packet = Packet::Message {
            msg: Message::Heartbeat {
                uptime: 1.into(),
                unix: Some(1_700_000_000_000_000.into()),
            },
            from: Node::Core,
        };
        let frame: TestFrame = packet.to_frame();
        assert_eq!(frame.data().len(), 20);
        assert_eq!(frame.data()[17..], [PAD; 3]);
        assert_eq!(Packet::from_frame(&frame), Ok(packet));
    }

    #[test]
    fn fd_lengths() {
        let valid = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];
        for len in 0..=DATA_LEN {
            let padded = fd_len(len);
            assert!(valid.contains(&padded), "{len} -> {padded}");
            assert!(padded >= len, "{len} -> {padded}");
            // The shortest: no valid length fits in between.
            assert!(!valid.iter().any(|&v| len <= v && v < padded), "{len}");
        }
    }

    /// Pads plain 9 to 13 byte values through the same helpers as packets,
    /// to cover every padded length around 12.
    #[test]
    fn padding_round_trip() {
        let id = StandardId::new(0x400).unwrap();
        let value: [u8; 13] = core::array::from_fn(|i| i as u8);

        for len in 9..=13 {
            let frame: TestFrame = new_frame(id.into(), &value[..len]);
            let expected = if len <= 12 { 12 } else { 16 };
            assert_eq!(frame.data().len(), expected);
            assert!(frame.data()[len..].iter().all(|&b| b == PAD));
        }

        let frame: TestFrame = new_frame(id.into(), &value[..10]);
        let data = frame.data();
        assert_eq!(
            decode_exact::<[u8; 10]>(data, data.len()),
            Some(core::array::from_fn(|i| i as u8))
        );

        // Only PAD may pad.
        let mut bad = [0; 12];
        bad.copy_from_slice(data);
        bad[11] = 0;
        assert_eq!(decode_exact::<[u8; 10]>(&bad, bad.len()), None);

        // No more padding than the next FD length needs.
        let mut long = [PAD; 16];
        long[..10].copy_from_slice(&value[..10]);
        assert_eq!(decode_exact::<[u8; 10]>(&long, long.len()), None);

        // A value that fits in 8 bytes is never padded.
        let mut short = [PAD; 12];
        short[..8].copy_from_slice(&value[..8]);
        assert_eq!(decode_exact::<[u8; 8]>(&short, short.len()), None);
    }
}
