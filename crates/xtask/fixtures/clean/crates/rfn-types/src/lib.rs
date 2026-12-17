//! Clean wire types: only allow-listed byte buffers.
pub struct NodeId(pub [u8; 16]);

pub struct Envelope {
    pub v: u8,
    pub node: NodeId,
    pub payload: heapless::Vec<u8, 512>,
    pub sig: [u8; 64],
}

pub struct SignedPart<'a> {
    pub payload: &'a [u8],
}

pub struct Detection {
    pub center_hz: u64,
    pub power_cdb: i16,
    pub label: heapless::String<16>,
    pub bins: heapless::Vec<u16, 32>,
}

pub enum Event {
    Detection(Detection),
    Health { uptime_s: u32 },
}

#[cfg(test)]
mod tests {
    struct Scratch {
        buf: Vec<u8>,
    }
}
