//! Simple data-layer model for a one-way block broadcast.
//!
//! The real Blockstream Satellite system carries Bitcoin blocks and transactions as UDP
//! multicast (MPE over DVB-S2) from Bitcoin Satellite, a Bitcoin Core fork using the
//! FIBRE protocol: blocks are cut into chunks protected by forward error correction, so
//! a receiver can rebuild a block from any sufficiently large set of chunks, and old
//! blocks are re-broadcast continuously in the background. None of that is reimplemented
//! here. This module only answers: at a given link bit rate and availability, how long
//! does a block of a given size take to arrive, and what does an outage do.

use crate::SatError;
use serde::{Deserialize, Serialize};

/// Delivery time estimate for one block.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BlockDelivery {
    /// Time on a clear link, s: `8 size (1 + overhead) / (bit_rate share)`.
    pub clear_s: f64,
    /// Time when an outage of the given length falls inside the transfer, s.
    pub with_outage_s: f64,
    /// Long-run mean time at the given availability, s: `clear_s / availability`.
    pub mean_s: f64,
}

/// Estimate block delivery.
///
/// - `block_bytes`: block size (a full Bitcoin block is at most about 4 MB serialised
///   with witness data; 1 to 2 MB is typical).
/// - `link_bit_rate_bps`: useful bit rate of the link (see `ModCod::bit_rate_bps`).
/// - `stream_share`: fraction of the link carrying new-block data (the rest carries
///   transactions and the historic-block repeat), 0 to 1.
/// - `overhead`: fractional overhead of encapsulation plus the FEC surplus the receiver
///   needs (for example 0.1).
/// - `outage_s`: one outage inside the transfer. Simplification: the sender keeps
///   emitting coded chunks of the block and every chunk is equally useful (ideal
///   erasure code), so the outage only adds its own length.
/// - `availability`: long-run fraction of time the link is up, (0, 1].
pub fn block_delivery(
    block_bytes: f64,
    link_bit_rate_bps: f64,
    stream_share: f64,
    overhead: f64,
    outage_s: f64,
    availability: f64,
) -> Result<BlockDelivery, SatError> {
    if !(block_bytes >= 0.0 && link_bit_rate_bps > 0.0 && overhead >= 0.0 && outage_s >= 0.0) {
        return Err(SatError::Invalid(
            "sizes, rates and durations must be non-negative",
        ));
    }
    if !(stream_share > 0.0 && stream_share <= 1.0 && availability > 0.0 && availability <= 1.0) {
        return Err(SatError::Invalid(
            "stream_share and availability must be in (0, 1]",
        ));
    }
    let clear = 8.0 * block_bytes * (1.0 + overhead) / (link_bit_rate_bps * stream_share);
    Ok(BlockDelivery {
        clear_s: clear,
        with_outage_s: clear + outage_s,
        mean_s: clear / availability,
    })
}
