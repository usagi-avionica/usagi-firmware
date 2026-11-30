use embedded_can::{Frame, Id, StandardId};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum Error {
    Remote,
    ExtendedId,
    UnknownNode(u8),
    UnknownMessage(u8),
    BadLength {
        message: u8,
        expected: usize,
        got: usize,
    },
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
    Serialize,
    Deserialize,
    defmt::Format,
)]
#[repr(u8)]
/// Node ID (0..=15). Lower is higher priority.
pub enum Node {
    Core = 0,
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
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    strum::EnumDiscriminants,
    strum::FromRepr,
    Serialize,
    Deserialize,
    defmt::Format,
)]
#[strum_discriminants(name(MessageId), derive(strum::FromRepr))]
#[repr(u8)]
/// Message ID (0..=127). Lower is higher priority.
/// Maximum 8 bytes per message.
pub enum Message {
    Status { uptime_ms: u32 } = 0,
}

impl Message {
    pub fn to_id(&self) -> u8 {
        MessageId::from(*self) as u8
    }

    pub fn to_frame<F: Frame>(&self, sender: Node) -> F {
        let mut buf = [0u8; 8];

        let len = match self {
            Self::Status { uptime_ms } => {
                buf[..4].copy_from_slice(&uptime_ms.to_le_bytes());
                4
            }
        };

        let id = StandardId::new(((self.to_id() as u16) << 4) | sender.to_id() as u16).unwrap();
        F::new(id, &buf[..len]).unwrap()
    }

    pub fn from_frame<F: Frame>(frame: &F) -> Result<(Node, Self), Error> {
        if frame.is_remote_frame() {
            return Err(Error::Remote);
        }

        let Id::Standard(id) = frame.id() else {
            return Err(Error::ExtendedId);
        };

        let node = (id.as_raw() & 0xF) as u8;
        let node = Node::from_id(node).ok_or(Error::UnknownNode(node))?;

        let msg = (id.as_raw() >> 4) as u8;
        let mut msg = Message::from_repr(msg).ok_or(Error::UnknownMessage(msg))?;

        match &mut msg {
            Self::Status { uptime_ms } => *uptime_ms = u32::from_le_bytes(payload(frame)?),
        }

        Ok((node, msg))
    }
}

fn payload<F: Frame, const N: usize>(frame: &F) -> Result<[u8; N], Error> {
    let data = frame.data();
    data.try_into().map_err(|_| Error::BadLength {
        message: match frame.id() {
            Id::Standard(id) => (id.as_raw() >> 4) as u8,
            Id::Extended(_) => 0,
        },
        expected: N,
        got: data.len(),
    })
}
