//! Remote ID decoding on the node.
//!
//! TODO(phase0-integration): implement `node_core::RidFilter` with `rid-codec` (written in
//! parallel; only `rid-codec` may parse Remote ID payloads, R2). Until then the node
//! forwards nothing decoded and the candidate count shows up only via drops/health.

use node_core::filter::NullRidFilter;

/// The filter used by the encoder task.
pub type NodeRidFilter = NullRidFilter;

pub fn filter() -> NodeRidFilter {
    NullRidFilter
}
