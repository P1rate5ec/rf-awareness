//! End-to-end tests with real in-process zenoh sessions over localhost.
//!
//! 1. Peer mode over TCP: publish N, receive all, ack empties the offline queue; then stop the
//!    receiver, publish N more (queued), restart the receiver and check nothing is lost.
//! 2. Router + client over mTLS with a generated private CA and the generated deny-by-default
//!    ACL: the hub's own keys get through and get acked; a key for a node the hub does not
//!    own is refused by the router.

use bus::pki::{CA_VALIDITY, Ca, LEAF_VALIDITY};
use bus::{
    Acker, AclConfig, BusConfig, EnvelopeSubscriber, HubAcl, Ingest, Publisher, PublisherConfig,
    Received, Stream, TlsConfig,
};
use rfn_envelope::Signer;
use rfn_types::{
    Band, ChannelStats, Detection, EmitterClass, Event, Health, NodeId, TimeQuality, Timestamp,
};
use std::collections::BTreeSet;
use std::time::Duration;
use tokio::sync::mpsc;
use tokio::time::{Instant, sleep, timeout};

const SITE: &str = "test-site";

fn free_port() -> u16 {
    std::net::TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port()
}

fn event(i: u64) -> Event {
    match i % 3 {
        0 => Event::RfDetection(Detection {
            band: Band::Ism2400,
            center_hz: 2_437_000_000,
            bandwidth_hz: 20_000_000,
            power_cdb: -500,
            snr_cdb: 120,
            duration_us: 1000,
            burst_rate_x100: 500,
            hopping: true,
            class: EmitterClass::DroneControl,
            confidence_milli: 900,
        }),
        1 => Event::Health(Health {
            uptime_s: i as u32,
            temp_cdeg: Some(4200),
            free_heap: None,
            dropped_events: 0,
            fw_version: heapless::String::try_from("0.1.0").unwrap(),
        }),
        _ => Event::ChannelStats(ChannelStats {
            channel: 6,
            window_ms: 1000,
            frames: 10,
            mgmt_frames: 3,
            mean_rssi_dbm: -70,
            max_rssi_dbm: -40,
        }),
    }
}

fn ts(i: u64) -> Timestamp {
    Timestamp {
        unix_ns: 1_766_000_000_000_000_000 + i,
        quality: TimeQuality::Ntp,
    }
}

fn fast_pub_cfg(queue: std::path::PathBuf) -> PublisherConfig {
    let mut c = PublisherConfig::new(SITE, Some(queue));
    c.ack_timeout = Duration::from_millis(500);
    c.poll_interval = Duration::from_millis(50);
    c
}

/// Server side: subscriber + verifier + acker; returns the set of accepted (node, seq).
struct Receiver {
    _sub: EnvelopeSubscriber,
    acker: Acker,
    rx: mpsc::Receiver<Received>,
    ingest: Ingest,
    session: zenoh::Session,
}

impl Receiver {
    async fn start(session: zenoh::Session, keys: &[(NodeId, &Signer)]) -> Self {
        let (sub, rx) = EnvelopeSubscriber::declare(&session, SITE, 64)
            .await
            .unwrap();
        let acker = Acker::start(session.clone(), SITE, Duration::from_millis(100)).unwrap();
        let mut ingest = Ingest::new();
        for (n, s) in keys {
            ingest.register(*n, s.verifying_key());
        }
        Self {
            _sub: sub,
            acker,
            rx,
            ingest,
            session,
        }
    }

    /// Receive until every (node, seq) in `want` has been accepted.
    async fn collect(&mut self, want: &BTreeSet<(NodeId, u64)>, got: &mut BTreeSet<(NodeId, u64)>) {
        let deadline = Instant::now() + Duration::from_secs(20);
        while !want.is_subset(got) {
            let r = timeout(deadline - Instant::now(), self.rx.recv())
                .await
                .unwrap_or_else(|_| {
                    panic!(
                        "timed out; missing {:?}",
                        want.difference(got).collect::<Vec<_>>()
                    )
                })
                .expect("subscriber closed");
            assert_eq!(r.stream, Stream::for_event(&r.envelope.event().unwrap()));
            match self.ingest.process(&r, Some(&self.acker)) {
                Ok(ev) => {
                    assert_eq!(ev, event(r.envelope.seq));
                    assert!(got.insert((r.node, r.envelope.seq)), "duplicate accepted");
                }
                Err(bus::IngestError::Replay(_)) => {} // re-send of something already accepted
                Err(e) => panic!("ingest failed: {e}"),
            }
        }
    }

    async fn stop(self) {
        drop(self._sub);
        drop(self.acker);
        self.session.close().await.unwrap();
    }
}

async fn wait_drained(p: &Publisher) {
    let deadline = Instant::now() + Duration::from_secs(20);
    while p.pending().unwrap() > 0 {
        assert!(
            Instant::now() < deadline,
            "offline queue not drained: {} left",
            p.pending().unwrap()
        );
        sleep(Duration::from_millis(20)).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn peer_publish_ack_and_no_loss_across_receiver_restart() {
    let port = free_port();
    let ep = format!("tcp/127.0.0.1:{port}");
    let dir = tempfile::tempdir().unwrap();
    let node = NodeId([0x42; 16]);
    let signer = Signer::from_seed([3; 32]);
    const N: u64 = 60;

    let recv_cfg = || BusConfig::peer(vec![ep.clone()], vec![], None);
    let mut pub_cfg = BusConfig::peer(vec![], vec![ep.clone()], None);
    pub_cfg.retry_init_ms = 50;
    pub_cfg.retry_max_ms = 200;

    let mut recv = Receiver::start(bus::open(&recv_cfg()).await.unwrap(), &[(node, &signer)]).await;
    let pub_session = bus::open(&pub_cfg).await.unwrap();
    let publisher = Publisher::new(
        pub_session.clone(),
        fast_pub_cfg(dir.path().join("q.sqlite")),
    )
    .await
    .unwrap();

    // Phase 1: online.
    for seq in 1..=N {
        publisher
            .publish(&signer.seal(node, seq, ts(seq), &event(seq)).unwrap())
            .await
            .unwrap();
    }
    let want: BTreeSet<_> = (1..=N).map(|s| (node, s)).collect();
    let mut got = BTreeSet::new();
    recv.collect(&want, &mut got).await;
    wait_drained(&publisher).await;
    assert_eq!(recv.acker.highest(&node), Some(N));

    // Phase 2: receiver down; everything is held in the queue.
    recv.stop().await;
    for seq in N + 1..=2 * N {
        publisher
            .publish(&signer.seal(node, seq, ts(seq), &event(seq)).unwrap())
            .await
            .unwrap();
    }
    sleep(Duration::from_millis(300)).await;
    assert_eq!(
        publisher.pending().unwrap(),
        N,
        "nothing may be acked while the receiver is down"
    );

    // Phase 3: receiver restarts (fresh process state); queued envelopes are re-sent.
    let mut recv = Receiver::start(bus::open(&recv_cfg()).await.unwrap(), &[(node, &signer)]).await;
    let want2: BTreeSet<_> = (N + 1..=2 * N).map(|s| (node, s)).collect();
    let mut got2 = BTreeSet::new();
    recv.collect(&want2, &mut got2).await;
    wait_drained(&publisher).await;
    assert_eq!(got.len() + got2.len(), 2 * N as usize, "no loss");
    let stats = publisher.stats();
    assert!(
        stats.rewinds >= 1,
        "reconnect must trigger a re-send: {stats:?}"
    );
    assert_eq!(stats.acked_rows, 2 * N);

    publisher.close().await;
    recv.stop().await;
    pub_session.close().await.unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn queue_survives_publisher_restart() {
    // Publisher process dies with unacked rows; a new publisher on the same file re-sends them.
    let port = free_port();
    let ep = format!("tcp/127.0.0.1:{port}");
    let dir = tempfile::tempdir().unwrap();
    let qpath = dir.path().join("q.sqlite");
    let node = NodeId([0x43; 16]);
    let signer = Signer::from_seed([4; 32]);
    {
        // No receiver anywhere: rows stay queued.
        let s = bus::open(&BusConfig::peer(vec![], vec![], None))
            .await
            .unwrap();
        let p = Publisher::new(s.clone(), fast_pub_cfg(qpath.clone()))
            .await
            .unwrap();
        for seq in 1..=10 {
            p.publish(&signer.seal(node, seq, ts(seq), &event(seq)).unwrap())
                .await
                .unwrap();
        }
        assert_eq!(p.pending().unwrap(), 10);
        p.close().await;
        s.close().await.unwrap();
    }
    let mut recv = Receiver::start(
        bus::open(&BusConfig::peer(vec![ep.clone()], vec![], None))
            .await
            .unwrap(),
        &[(node, &signer)],
    )
    .await;
    let mut cfg = BusConfig::peer(vec![], vec![ep], None);
    cfg.retry_init_ms = 50;
    let s = bus::open(&cfg).await.unwrap();
    let p = Publisher::new(s.clone(), fast_pub_cfg(qpath))
        .await
        .unwrap();
    let want: BTreeSet<_> = (1..=10).map(|s| (node, s)).collect();
    recv.collect(&want, &mut BTreeSet::new()).await;
    wait_drained(&p).await;
    p.close().await;
    recv.stop().await;
    s.close().await.unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mtls_router_client_with_acl() {
    let dir = tempfile::tempdir().unwrap();
    let pki = dir.path().join("pki");
    let server_id = NodeId([0x5e; 16]);
    let hub = NodeId([0x11; 16]);
    let esp = NodeId([0x22; 16]);
    let other = NodeId([0x33; 16]);

    let ca = Ca::generate("rfn test CA", CA_VALIDITY).unwrap();
    let ca_path = ca.write(&pki, false).unwrap();
    let srv = ca
        .issue_server(&server_id, &["localhost", "127.0.0.1"], LEAF_VALIDITY)
        .unwrap()
        .write(&pki, "server")
        .unwrap();
    let hubc = ca
        .issue_node(&hub, LEAF_VALIDITY)
        .unwrap()
        .write(&pki, "hub")
        .unwrap();

    let port = free_port();
    let acl = AclConfig {
        site: SITE.into(),
        hubs: vec![HubAcl::for_node(hub, &[esp])],
        readers: vec![],
        servers: vec![],
    };
    let server_cfg = BusConfig::server(
        format!("tls/127.0.0.1:{port}"),
        Some(TlsConfig::mtls(&ca_path).with_listen(&srv.cert, &srv.key)),
        Some(acl),
    );
    let mut hub_cfg = BusConfig::hub(
        format!("tls/localhost:{port}"),
        Some(TlsConfig::mtls(&ca_path).with_connect(&hubc.cert, &hubc.key)),
    );
    hub_cfg.retry_init_ms = 50;
    hub_cfg.retry_max_ms = 200;

    let s_hub = Signer::from_seed([1; 32]);
    let s_esp = Signer::from_seed([2; 32]);
    let s_other = Signer::from_seed([3; 32]);
    let server = bus::open(&server_cfg).await.unwrap();
    let mut recv = Receiver::start(
        server.clone(),
        &[(hub, &s_hub), (esp, &s_esp), (other, &s_other)],
    )
    .await;

    let hub_session = bus::open(&hub_cfg).await.unwrap();
    // The hub is connected to the router over mTLS.
    let deadline = Instant::now() + Duration::from_secs(10);
    while hub_session.info().routers_zid().await.next().is_none() {
        assert!(Instant::now() < deadline, "hub never connected over mTLS");
        sleep(Duration::from_millis(20)).await;
    }
    let p = Publisher::new(
        hub_session.clone(),
        fast_pub_cfg(dir.path().join("hub.sqlite")),
    )
    .await
    .unwrap();
    for seq in 1..=10 {
        p.publish(&s_hub.seal(hub, seq, ts(seq), &event(seq)).unwrap())
            .await
            .unwrap();
        p.publish(&s_esp.seal(esp, seq, ts(seq), &event(seq)).unwrap())
            .await
            .unwrap();
    }
    let want: BTreeSet<_> = (1..=10).flat_map(|s| [(hub, s), (esp, s)]).collect();
    let mut got = BTreeSet::new();
    recv.collect(&want, &mut got).await;
    // Acks travel back through the router (egress put on the hub's ack keys is allowed).
    wait_drained(&p).await;

    // A put on a node the hub does not own is denied by the router ACL.
    let forged = s_other.seal(other, 1, ts(1), &event(1)).unwrap();
    hub_session
        .put(
            bus::keys::key(SITE, &other, Stream::Det),
            rfn_envelope::encode(&forged).unwrap().to_vec(),
        )
        .await
        .unwrap();
    // A later allowed put proves the link still works and orders after the denied ones.
    p.publish(&s_hub.seal(hub, 11, ts(11), &event(11)).unwrap())
        .await
        .unwrap();
    let r = timeout(Duration::from_secs(10), recv.rx.recv())
        .await
        .unwrap()
        .unwrap();
    assert_eq!(
        (r.node, r.envelope.seq),
        (hub, 11),
        "denied put leaked through the ACL"
    );
    assert_eq!(recv.acker.highest(&other), None);
    sleep(Duration::from_millis(200)).await;
    assert!(recv.rx.try_recv().is_err());

    p.close().await;
    hub_session.close().await.unwrap();
    recv.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mtls_rejects_cert_from_unknown_ca() {
    let dir = tempfile::tempdir().unwrap();
    let pki = dir.path().join("pki");
    let rogue_dir = dir.path().join("rogue");
    let ca = Ca::generate("rfn test CA", CA_VALIDITY).unwrap();
    let rogue = Ca::generate("rogue CA", CA_VALIDITY).unwrap();
    let ca_path = ca.write(&pki, false).unwrap();
    let srv = ca
        .issue_server(&NodeId([9; 16]), &["localhost"], LEAF_VALIDITY)
        .unwrap()
        .write(&pki, "server")
        .unwrap();
    let bad = rogue
        .issue_node(&NodeId([0x11; 16]), LEAF_VALIDITY)
        .unwrap()
        .write(&rogue_dir, "hub")
        .unwrap();
    let port = free_port();
    let server = bus::open(&BusConfig::server(
        format!("tls/127.0.0.1:{port}"),
        Some(TlsConfig::mtls(&ca_path).with_listen(&srv.cert, &srv.key)),
        None,
    ))
    .await
    .unwrap();
    let mut cfg = BusConfig::hub(
        format!("tls/localhost:{port}"),
        Some(TlsConfig::mtls(&ca_path).with_connect(&bad.cert, &bad.key)),
    );
    cfg.retry_init_ms = 50;
    // Either open fails or the session never gets a router.
    if let Ok(s) = bus::open(&cfg).await {
        sleep(Duration::from_millis(500)).await;
        assert!(
            s.info().routers_zid().await.next().is_none(),
            "client with a rogue cert connected"
        );
        s.close().await.unwrap();
    }
    server.close().await.unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn hub_client_starts_offline_then_router_appears() {
    // Deployment shape (client -> router), plain TCP: the hub must open and buffer while the
    // server is down, then deliver everything once the router comes up.
    let port = free_port();
    let dir = tempfile::tempdir().unwrap();
    let node = NodeId([0x44; 16]);
    let signer = Signer::from_seed([5; 32]);
    let mut hub_cfg = BusConfig::hub(format!("tcp/127.0.0.1:{port}"), None);
    hub_cfg.retry_init_ms = 50;
    hub_cfg.retry_max_ms = 200;
    // zenoh client mode cannot open a session while the router is down...
    assert!(bus::open(&hub_cfg).await.is_err());
    // ...so the hub publisher opens it in the background and queues meanwhile.
    let p = Publisher::connect(hub_cfg, fast_pub_cfg(dir.path().join("q.sqlite"))).unwrap();
    assert!(p.session().is_none());
    for seq in 1..=20 {
        p.publish(&signer.seal(node, seq, ts(seq), &event(seq)).unwrap())
            .await
            .unwrap();
    }
    sleep(Duration::from_millis(200)).await;
    assert_eq!(p.pending().unwrap(), 20);

    let server = bus::open(&BusConfig::server(
        format!("tcp/127.0.0.1:{port}"),
        None,
        None,
    ))
    .await
    .unwrap();
    let mut recv = Receiver::start(server, &[(node, &signer)]).await;
    let want: BTreeSet<_> = (1..=20).map(|s| (node, s)).collect();
    recv.collect(&want, &mut BTreeSet::new()).await;
    wait_drained(&p).await;
    let hub_session = p.session().unwrap().clone();
    p.close().await;
    hub_session.close().await.unwrap();
    recv.stop().await;
}
