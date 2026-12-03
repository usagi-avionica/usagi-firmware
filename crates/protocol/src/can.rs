//! CAN wire format.
//!
//! 11-bit standard id: `[kind:1][msg_id:6][node:4]`
//!
//! | kind | payload     | node        |
//! |------|-------------|-------------|
//! | 0    | [`Command`] | destination |
//! | 1    | [`Telemetry`] | source    |
//!
//! Lower id wins arbitration, so every command outranks every telemetry
//! message; within a kind, lower `msg_id` (earlier enum variant) wins, then
//! lower node id.
//!
//! `msg_id` is the variant index of the payload enum, the frame data
//! is the rest of the encoding (at most 8 bytes).

use crate::fixint::{FixI16, FixU32};
use embedded_can::{Frame, Id, StandardId};
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use strum::EnumCount;

const NODE_BITS: u16 = 4;
const MSG_BITS: u16 = 6;

const NODE_MASK: u16 = (1 << NODE_BITS) - 1;
const MSG_MASK: u16 = (1 << MSG_BITS) - 1;

const MSG_SHIFT: u16 = NODE_BITS;
const KIND_SHIFT: u16 = NODE_BITS + MSG_BITS;

/// Max classic CAN payload.
const DATA_LEN: usize = 8;

// The whole id must fit in a standard (11-bit) id.
const _: () = assert!(KIND_SHIFT + 1 == 11);

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum Error {
    Remote,
    ExtendedId,
    /// Frame carries more than 8 data bytes (CAN FD frame).
    TooLong(usize),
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

/// Top bit of the CAN id.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
#[repr(u8)]
pub enum Kind {
    Command = 0,
    Telemetry = 1,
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
/// When adding new variants remember that position is important:
///
/// higher in the enum means higher priority.
pub enum Node {
    Core,
}

const _: () = assert!(Node::COUNT <= 1 << NODE_BITS);
const _: () = assert!(Node::POSTCARD_MAX_SIZE <= 1);

impl Node {
    pub fn to_id(&self) -> u8 {
        *self as u8
    }

    pub fn from_id(id: u8) -> Option<Self> {
        Self::from_repr(id)
    }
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
    MaxSize,
    strum::EnumCount,
    defmt::Format,
)]
/// Command ID (0..=63). Lower id is higher priority.
///
/// When adding new variants remember that position is important:
///
/// higher in the enum means higher priority.
pub enum Command {}

// Variant index must fit in `msg_id` (and so is a single-byte varint).
const _: () = assert!(Command::COUNT <= 1 << MSG_BITS);
// 1 id byte + 8 data bytes.
const _: () = assert!(Command::POSTCARD_MAX_SIZE <= 1 + DATA_LEN);

impl Command {
    /// `msg_id` of this command on the wire, as carried back in [`Telemetry::Ack`].
    pub fn id(&self) -> u8 {
        msg_id(self)
    }
}

#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    PartialOrd,
    Serialize,
    Deserialize,
    MaxSize,
    strum::EnumCount,
    defmt::Format,
)]
/// Telemetry ID (0..=63). Lower id is higher priority.
///
/// When adding new variants remember that position is important:
///
/// higher in the enum means higher priority.
pub enum Telemetry {
    /// Reply to a [`Command`]. `cmd` is [`Command::id`].
    Ack {
        cmd: u8,
        status: AckStatus,
    },
    Status {
        uptime_ms: FixU32,
    },
    HighGAccel {
        x: FixI16,
        y: FixI16,
        z: FixI16,
    },
    /// 1mg / LSB
    Accel {
        x: FixI16,
        y: FixI16,
        z: FixI16,
    },
    /// 1 mrad/s / LSB
    Gyro {
        x: FixI16,
        y: FixI16,
        z: FixI16,
    },
    /// 0.1uT / LSB
    Mag {
        x: FixI16,
        y: FixI16,
        z: FixI16,
    },
    Pres(f32),
}

const _: () = assert!(Telemetry::COUNT <= 1 << MSG_BITS);
// 1 id byte + 8 data bytes.
const _: () = assert!(Telemetry::POSTCARD_MAX_SIZE <= 1 + DATA_LEN);

impl Telemetry {
    pub fn id(&self) -> u8 {
        msg_id(self)
    }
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
    MaxSize,
    defmt::Format,
)]
pub enum AckStatus {
    /// Command executed.
    Ok,
    /// Command understood but refused in the current state.
    Rejected,
    /// Command accepted but execution failed.
    Failed,
}

/// Worst-case size of [`Packet::to_cobs`] output: postcard size, COBS
/// overhead (1 byte per 254) and the `0x00` terminator.
pub const COBS_MAX_SIZE: usize = Packet::POSTCARD_MAX_SIZE + Packet::POSTCARD_MAX_SIZE / 254 + 2;

#[derive(
    Debug, Clone, Copy, PartialEq, PartialOrd, Serialize, Deserialize, MaxSize, defmt::Format,
)]
pub enum Packet {
    Command { cmd: Command, to: Node },
    Telemetry { msg: Telemetry, from: Node },
}

impl Packet {
    pub fn kind(&self) -> Kind {
        match self {
            Packet::Command { .. } => Kind::Command,
            Packet::Telemetry { .. } => Kind::Telemetry,
        }
    }

    /// Destination for commands, source for telemetry.
    pub fn node(&self) -> Node {
        match self {
            Packet::Command { to, .. } => *to,
            Packet::Telemetry { from, .. } => *from,
        }
    }

    pub fn to_frame<F: Frame>(&self) -> F {
        let mut buf = [0u8; 1 + DATA_LEN];
        // Cannot fail: size bounded by POSTCARD_MAX_SIZE asserts.
        let out = match self {
            Packet::Command { cmd, .. } => postcard::to_slice(cmd, &mut buf),
            Packet::Telemetry { msg, .. } => postcard::to_slice(msg, &mut buf),
        }
        .unwrap();
        let (&msg_id, data) = out.split_first().unwrap();

        let raw = (self.kind() as u16) << KIND_SHIFT
            | (msg_id as u16) << MSG_SHIFT
            | self.node().to_id() as u16;

        // Cannot fail: raw < 2^11 and data.len() <= 8.
        F::new(StandardId::new(raw).unwrap(), data).unwrap()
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

    pub fn from_frame<F: Frame>(frame: &F) -> Result<Self, Error> {
        if frame.is_remote_frame() {
            return Err(Error::Remote);
        }

        let Id::Standard(id) = frame.id() else {
            return Err(Error::ExtendedId);
        };
        let raw = id.as_raw();

        let node_id = (raw & NODE_MASK) as u8;
        let node = Node::from_id(node_id).ok_or(Error::UnknownNode(node_id))?;

        let msg_id = ((raw >> MSG_SHIFT) & MSG_MASK) as u8;
        let data = frame.data();

        if raw >> KIND_SHIFT == Kind::Command as u16 {
            let cmd = decode(Kind::Command, Command::COUNT, msg_id, data)?;
            Ok(Packet::Command { cmd, to: node })
        } else {
            let msg = decode(Kind::Telemetry, Telemetry::COUNT, msg_id, data)?;
            Ok(Packet::Telemetry { msg, from: node })
        }
    }
}

/// Postcard variant index, i.e. the first encoded byte.
fn msg_id<T: Serialize>(value: &T) -> u8 {
    let mut buf = [0u8; 1 + DATA_LEN];
    // Cannot fail: callers' POSTCARD_MAX_SIZE is asserted <= buf.len().
    postcard::to_slice(value, &mut buf).unwrap()[0]
}

fn decode<T: DeserializeOwned>(kind: Kind, count: usize, id: u8, data: &[u8]) -> Result<T, Error> {
    if id as usize >= count {
        return Err(Error::UnknownMessage { kind, id });
    }
    if data.len() > DATA_LEN {
        return Err(Error::TooLong(data.len()));
    }

    let mut buf = [0u8; 1 + DATA_LEN];
    buf[0] = id;
    buf[1..=data.len()].copy_from_slice(data);

    let (value, rest) =
        postcard::take_from_bytes(&buf[..=data.len()]).map_err(|_| Error::Decode { kind, id })?;
    if !rest.is_empty() {
        return Err(Error::Decode { kind, id });
    }

    Ok(value)
}
