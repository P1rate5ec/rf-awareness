//! Runtime writer over loopback UDP and TCP (no TAK server involved).

mod common;

use std::io::Read as _;
use std::net::{TcpListener, UdpSocket};
use std::time::Duration;

use cottak::core::Event;
use sink_std::cot::{self, CotConfig};
use sink_std::{CotWriter, Transport};

fn sample() -> Event {
    cot::track_event(&common::rid_track("SIMRID0001"), &CotConfig::default())
        .unwrap()
        .unwrap()
}

#[test]
fn udp_unicast_one_event_per_datagram() {
    let rx = UdpSocket::bind("127.0.0.1:0").unwrap();
    rx.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    let mut w = CotWriter::open(Transport::Udp {
        target: rx.local_addr().unwrap(),
        multicast_ttl: None,
    })
    .unwrap();
    let ev = sample();
    w.send(&ev).unwrap();
    w.send(&ev).unwrap();
    assert_eq!(w.sent(), 2);
    let mut buf = [0u8; 65_536];
    for _ in 0..2 {
        let n = rx.recv(&mut buf).unwrap();
        let doc = std::str::from_utf8(&buf[..n]).unwrap();
        assert!(doc.starts_with(cot::XML_DECLARATION));
        let back = Event::from_xml_str(&doc[cot::XML_DECLARATION.len()..]).unwrap();
        assert_eq!(back.uid, ev.uid);
    }
}

#[test]
fn udp_multicast_writer_opens() {
    // Only checks socket set-up; delivery depends on the host's multicast routing.
    let w = CotWriter::udp("239.2.3.1:6969".parse().unwrap(), Some(1));
    assert!(w.is_ok(), "{w:?}");
}

#[test]
fn tcp_stream_back_to_back_documents() {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = l.local_addr().unwrap();
    let reader = std::thread::spawn(move || {
        let (mut s, _) = l.accept().unwrap();
        let mut out = String::new();
        s.read_to_string(&mut out).unwrap();
        out
    });
    let ev = sample();
    {
        let mut w = CotWriter::open(Transport::Tcp {
            target: addr,
            connect_timeout: Duration::from_secs(5),
        })
        .unwrap();
        for _ in 0..3 {
            w.send(&ev).unwrap();
        }
    }
    let got = reader.join().unwrap();
    let docs: Vec<&str> = got
        .split(cot::XML_DECLARATION)
        .filter(|s| !s.is_empty())
        .collect();
    assert_eq!(docs.len(), 3);
    for d in docs {
        assert_eq!(Event::from_xml_str(d).unwrap().uid, ev.uid);
    }
}
