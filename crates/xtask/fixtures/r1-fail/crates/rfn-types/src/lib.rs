//! Failing wire types: three byte buffers that are not on the allow-list.
pub struct NodeId(pub [u8; 16]);

pub struct Envelope {
    pub node: NodeId,
    pub payload: heapless::Vec<u8, 512>,
    pub sig: [u8; 64],
}

pub struct Detection {
    pub center_hz: u64,
    /// Raw IQ samples: forbidden (R1/R7).
    pub iq: heapless::Vec<u8, 256>,
}

pub struct ChannelStats {
    pub channel: u8,
    /// A copy of the last frame seen: forbidden (R1).
    pub last_frame: Option<FrameBytes>,
}

pub type FrameBytes = [u8; 64];

pub enum Event {
    Detection(Detection),
    RawFrame(heapless::Vec<u8, 512>),
}
