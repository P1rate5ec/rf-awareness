//! Message Pack (type 0xF): `[0xF|ver][single message size = 25][count <= 9][count x 25]`.

use crate::message::{MessageType, header};
use crate::{Error, MAX_PACK_MESSAGES, MESSAGE_SIZE, Message, PROTOCOL_VERSION};

/// Up to nine decoded messages (no allocation).
pub type Messages = heapless::Vec<Message, MAX_PACK_MESSAGES>;

/// Borrowed, validated view of an encoded Message Pack.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MessagePack<'a> {
    body: &'a [u8],
    count: u8,
}

impl<'a> MessagePack<'a> {
    /// Validate a pack header. Bytes after the last message are ignored.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, Error> {
        let (ty, _ver) = header(bytes)?;
        if ty != MessageType::Pack {
            return Err(Error::WrongMessageType);
        }
        if bytes.len() < 3 {
            return Err(Error::Truncated);
        }
        let (size, count) = (bytes[1], bytes[2]);
        if usize::from(size) != MESSAGE_SIZE || usize::from(count) > MAX_PACK_MESSAGES {
            return Err(Error::BadPack);
        }
        let end = 3 + usize::from(count) * MESSAGE_SIZE;
        let body = bytes.get(3..end).ok_or(Error::Truncated)?;
        Ok(Self { body, count })
    }

    /// Number of messages in the pack.
    pub fn len(&self) -> usize {
        usize::from(self.count)
    }

    /// True if the pack holds no messages.
    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Total encoded size of the pack including its header.
    pub fn encoded_len(&self) -> usize {
        3 + self.body.len()
    }

    /// Raw 25-byte message `i`.
    pub fn raw(&self, i: usize) -> Option<&'a [u8]> {
        self.body.get(i * MESSAGE_SIZE..(i + 1) * MESSAGE_SIZE)
    }

    /// Parse each contained message. A nested pack yields `Err(Error::IsPack)`.
    pub fn iter(&self) -> impl Iterator<Item = Result<Message, Error>> + 'a {
        self.body.chunks_exact(MESSAGE_SIZE).map(Message::parse)
    }
}

/// Encode `msgs` (at most 9) as a Message Pack into `out`; returns bytes written.
pub fn encode_pack(msgs: &[Message], out: &mut [u8]) -> Result<usize, Error> {
    if msgs.len() > MAX_PACK_MESSAGES {
        return Err(Error::FieldOutOfRange);
    }
    let total = 3 + msgs.len() * MESSAGE_SIZE;
    let out = out.get_mut(..total).ok_or(Error::BufferTooSmall)?;
    out[0] = ((MessageType::Pack as u8) << 4) | PROTOCOL_VERSION;
    out[1] = MESSAGE_SIZE as u8;
    out[2] = msgs.len() as u8;
    for (m, chunk) in msgs.iter().zip(out[3..].chunks_exact_mut(MESSAGE_SIZE)) {
        chunk.copy_from_slice(&m.encode()?);
    }
    Ok(total)
}

/// Decode a transport payload that is either one 25-byte message or a Message Pack.
///
/// Messages inside a pack that fail to parse (unknown type, nested pack) are skipped;
/// if nothing usable remains the result is `Err(Error::Empty)`.
pub fn decode_payload(bytes: &[u8]) -> Result<Messages, Error> {
    let (ty, _) = header(bytes)?;
    let mut out = Messages::new();
    if ty == MessageType::Pack {
        for m in MessagePack::parse(bytes)?.iter().flatten() {
            // Capacity equals the pack maximum, so this cannot fail.
            let _ = out.push(m);
        }
    } else {
        let _ = out.push(Message::parse(bytes)?);
    }
    if out.is_empty() {
        Err(Error::Empty)
    } else {
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BasicId, IdType, Location, UaType};

    #[test]
    fn pack_roundtrip_and_errors() {
        let msgs = [
            Message::BasicId(BasicId::new(IdType::SerialNumber, UaType::Kite, b"ABC")),
            Message::Location(Location::unknown()),
        ];
        let mut buf = [0u8; 80];
        let n = encode_pack(&msgs, &mut buf).unwrap();
        assert_eq!(n, 53);
        assert_eq!(&buf[..3], &[0xF2, 25, 2]);
        let back = decode_payload(&buf[..n]).unwrap();
        assert_eq!(back.as_slice(), &msgs);
        assert_eq!(decode_payload(&buf[..n - 1]), Err(Error::Truncated));
        buf[1] = 24;
        assert_eq!(decode_payload(&buf[..n]), Err(Error::BadPack));
        assert_eq!(
            encode_pack(&msgs, &mut [0u8; 52]),
            Err(Error::BufferTooSmall)
        );
        assert_eq!(decode_payload(&[0xF2, 25, 0]), Err(Error::Empty));
    }
}
