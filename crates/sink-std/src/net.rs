//! Optional runtime writer: CoT XML to a TAK server or TAK clients over IP.
//!
//! - **UDP unicast or multicast** (TAK "mesh" SA, commonly `239.2.3.1:6969`): one
//!   event document per datagram. For a multicast group the TTL is set (default 1, so
//!   it stays on the local network segment).
//! - **TCP stream** (TAK server plain CoT input, commonly port 8087): event documents
//!   written back to back on one connection, as TAK servers expect.
//!
//! TLS (TAK server port 8089) is not implemented here; put a TLS terminator in front,
//! or use `cottak`'s `net` feature later.
//!
//! This is ordinary data networking through the host's IP stack (Ethernet, Wi-Fi or
//! LTE module). It never touches an SDR and has nothing to do with the RF receive
//! path (R4).

use std::io::Write as _;
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, TcpStream, UdpSocket};
use std::time::Duration;

use cottak::core::Event;

use crate::Result;
use crate::cot::to_document;

/// Where CoT goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Transport {
    /// UDP to a unicast address or a multicast group.
    Udp {
        target: SocketAddr,
        /// Multicast TTL / hop limit (ignored for unicast). `None`: 1.
        multicast_ttl: Option<u32>,
    },
    /// TCP stream to a TAK server's plain CoT input.
    Tcp {
        target: SocketAddr,
        connect_timeout: Duration,
    },
}

enum Conn {
    Udp(UdpSocket, SocketAddr),
    Tcp(TcpStream),
}

/// Sends CoT event documents over UDP or TCP.
pub struct CotWriter {
    conn: Conn,
    sent: u64,
}

impl std::fmt::Debug for CotWriter {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let kind = match &self.conn {
            Conn::Udp(_, t) => format!("udp {t}"),
            Conn::Tcp(s) => format!("tcp {:?}", s.peer_addr().ok()),
        };
        f.debug_struct("CotWriter")
            .field("conn", &kind)
            .field("sent", &self.sent)
            .finish()
    }
}

impl CotWriter {
    /// Open a writer for `transport`.
    pub fn open(transport: Transport) -> Result<Self> {
        match transport {
            Transport::Udp {
                target,
                multicast_ttl,
            } => Self::udp(target, multicast_ttl),
            Transport::Tcp {
                target,
                connect_timeout,
            } => Self::tcp(target, connect_timeout),
        }
    }

    /// UDP writer. Binds an ephemeral local port of the target's address family.
    pub fn udp(target: SocketAddr, multicast_ttl: Option<u32>) -> Result<Self> {
        let local: SocketAddr = match target.ip() {
            IpAddr::V4(_) => (Ipv4Addr::UNSPECIFIED, 0).into(),
            IpAddr::V6(_) => (Ipv6Addr::UNSPECIFIED, 0).into(),
        };
        let sock = UdpSocket::bind(local)?;
        if target.ip().is_multicast() {
            let ttl = multicast_ttl.unwrap_or(1);
            match target.ip() {
                IpAddr::V4(_) => sock.set_multicast_ttl_v4(ttl)?,
                // std has no hop-limit setter for IPv6 multicast; the OS default
                // (normally 1) applies.
                IpAddr::V6(_) => {}
            }
        }
        Ok(Self {
            conn: Conn::Udp(sock, target),
            sent: 0,
        })
    }

    /// TCP writer connected to `target`.
    pub fn tcp(target: SocketAddr, connect_timeout: Duration) -> Result<Self> {
        let s = TcpStream::connect_timeout(&target, connect_timeout)?;
        s.set_nodelay(true)?;
        s.set_write_timeout(Some(Duration::from_secs(5)))?;
        Ok(Self {
            conn: Conn::Tcp(s),
            sent: 0,
        })
    }

    /// Send one event (XML declaration + `<event>`).
    pub fn send(&mut self, ev: &Event) -> Result<()> {
        let doc = to_document(ev)?;
        self.send_document(&doc)
    }

    /// Send an already-serialised event document.
    pub fn send_document(&mut self, doc: &str) -> Result<()> {
        match &mut self.conn {
            Conn::Udp(sock, target) => {
                sock.send_to(doc.as_bytes(), *target)?;
            }
            Conn::Tcp(s) => {
                s.write_all(doc.as_bytes())?;
                s.flush()?;
            }
        }
        self.sent += 1;
        Ok(())
    }

    /// Events sent so far.
    pub fn sent(&self) -> u64 {
        self.sent
    }
}
