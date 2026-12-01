use embedded_can::{Frame, Id, StandardId};
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};
use strum::EnumCount;

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum Error {
    Remote,
    ExtendedId,
    UnknownNode(u8),
    UnknownMessage(u8),
    Decode(u8),
}

#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    strum::FromRepr,
    strum::EnumCount,
    defmt::Format,
    MaxSize,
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

// Id must be a single-byte varint (4 bits).
const _: () = assert!(Node::COUNT <= 16);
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
/// Message ID (0..=127). Lower id is higher priority.
///
/// When adding new variants remember that position is important:
///
/// higher in the enum means higher priority.
pub enum Message {
    Status { uptime_ms: u32 },
}

// Id must be a single-byte varint (7 bits).
const _: () = assert!(Message::COUNT <= 128);
// 1 id byte + 8 data bytes.
const _: () = assert!(Message::POSTCARD_MAX_SIZE <= 9);

impl Message {
    pub fn to_frame<F: Frame>(&self, sender: Node) -> F {
        let mut buf = [0u8; 9];
        // Cannot fail: size bounded by POSTCARD_MAX_SIZE assert.
        let out = postcard::to_slice(self, &mut buf).unwrap();
        let (msg_id, data) = out.split_first().unwrap();

        let id = StandardId::new(((*msg_id as u16) << 4) | sender.to_id() as u16).unwrap();
        F::new(id, data).unwrap()
    }

    pub fn from_frame<F: Frame>(frame: &F) -> Result<(Node, Self), Error> {
        if frame.is_remote_frame() {
            return Err(Error::Remote);
        }

        let Id::Standard(id) = frame.id() else {
            return Err(Error::ExtendedId);
        };
        let id = id.as_raw();

        let node_id = (id & 0xF) as u8;
        let node = Node::from_id(node_id).ok_or(Error::UnknownNode(node_id))?;

        let msg_id = (id >> 4) as u8;
        if msg_id as usize >= Message::COUNT {
            return Err(Error::UnknownMessage(msg_id));
        }

        let data = frame.data();
        let mut buf = [0u8; 9];
        buf[0] = msg_id;
        buf[1..=data.len()].copy_from_slice(data);

        let (msg, rest) =
            postcard::take_from_bytes(&buf[..=data.len()]).map_err(|_| Error::Decode(msg_id))?;
        if !rest.is_empty() {
            return Err(Error::Decode(msg_id));
        }

        Ok((node, msg))
    }
}
