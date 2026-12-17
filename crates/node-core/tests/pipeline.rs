//! End-to-end node pipeline on the host: frames -> pre-filter/counters -> events ->
//! envelopes -> serial frames -> deframer, as the firmware tasks chain them.

use node_core::filter::{NullRidFilter, RidFilter};
use node_core::{
    ChannelCounters, Deframer, EnvelopeBuilder, EventQueue, FrameClass, HopConfig, HopScheduler,
    MAX_FRAME, encode_frame, prefilter,
};
use rfn_types::{Event, NodeId, TimeQuality, Timestamp};

fn beacon_with_rid() -> Vec<u8> {
    let mut f = vec![0x80, 0x00, 0, 0];
    f.extend_from_slice(&[0xFF; 6]);
    f.extend_from_slice(&[0x02, 1, 2, 3, 4, 5]);
    f.extend_from_slice(&[0x02, 1, 2, 3, 4, 5]);
    f.extend_from_slice(&[0, 0]);
    f.extend_from_slice(&[0u8; 12]);
    f.extend_from_slice(&[221, 7, 0xFA, 0x0B, 0xBC, 0x0D, 0x01, 0xF0, 0x00]);
    f
}

#[test]
fn simulated_node_minute() {
    let mut hop = HopScheduler::new(HopConfig::default_rid(), 0);
    let mut counters = ChannelCounters::new(0);
    let mut rid_q: EventQueue<node_core::RidCandidate, 4> = EventQueue::new();
    let mut filter = NullRidFilter;
    let data_frame = [
        0x08u8, 0x01, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20,
        21, 22,
    ];
    let rid = beacon_with_rid();

    for t in 0..60_000u64 {
        hop.poll(t);
        let ch = hop.current();
        // One data frame per ms on every channel; a RID beacon every 100 ms on channel 6.
        let frames: &[&[u8]] = if ch == 6 && t % 100 == 0 {
            &[&data_frame, &rid]
        } else {
            &[&data_frame]
        };
        for f in frames {
            let class = prefilter(f, ch, -60);
            counters.record(ch, -60, class.is_mgmt());
            if let FrameClass::Rid(c) = class {
                rid_q.push(c);
            }
        }
    }
    // Nobody drained the RID queue: drops are accounted, not silent.
    assert_eq!(rid_q.len(), 4);
    assert_eq!(rid_q.dropped() as usize + 4, 60_000 / 500 * 3); // 3 beacons per 500 ms cycle on ch 6
    while let Some(c) = rid_q.pop() {
        assert_eq!(filter.decode(&c), None);
    }

    let windows = counters.take_window(60_000);
    assert_eq!(
        windows.iter().map(|w| w.channel).collect::<Vec<_>>(),
        vec![1, 6, 11]
    );
    assert_eq!(windows.iter().map(|w| w.frames).sum::<u32>(), 60_000 + 360);
    assert_eq!(windows[1].mgmt_frames, 360);

    let mut builder = EnvelopeBuilder::new(NodeId([7; 16]), 0);
    let mut wire = Vec::new();
    for w in &windows {
        let env = builder
            .build(
                &Event::ChannelStats(w.clone()),
                Timestamp {
                    unix_ns: 60_000_000_000,
                    quality: TimeQuality::Free,
                },
            )
            .unwrap();
        let mut out = [0u8; MAX_FRAME];
        let n = encode_frame(&env, &mut out).unwrap();
        wire.extend_from_slice(&out[..n]);
    }
    let mut d: Deframer = Deframer::new();
    let mut got = Vec::new();
    d.feed(&wire, |r| got.push(r.unwrap().event().unwrap()));
    assert_eq!(
        got,
        windows
            .iter()
            .cloned()
            .map(Event::ChannelStats)
            .collect::<Vec<_>>()
    );
}
