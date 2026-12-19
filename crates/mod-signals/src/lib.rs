//! Module kinds for the general signal layer of the simulation platform
//! (docs/sim-platform.md): terrestrial point-to-point links, LoRa networks, HF, GNSS,
//! satellite broadcast, deep space, and network transfers over those links.
//!
//! Each kind is thin: settings in, calls into the model crates, a frame out. Everything
//! is a receiver-side number; nothing is transmitted and no waveform is produced.
//! `README.md` documents every setting of every kind.

mod common;
mod deepspace;
mod gnss;
mod hf;
mod lora;
mod net;
mod p2p;
mod satcom;

use simkit::Registry;

/// Registers every module kind of this crate: `p2p-link`, `lora-network`, `hf-link`,
/// `gnss`, `satcom`, `deep-space` and `net-transfer`.
pub fn register(reg: &mut Registry) {
    reg.register(p2p::KIND, p2p::SUMMARY, p2p::build);
    reg.register(lora::KIND, lora::SUMMARY, lora::build);
    reg.register(hf::KIND, hf::SUMMARY, hf::build);
    reg.register(gnss::KIND, gnss::SUMMARY, gnss::build);
    reg.register(satcom::KIND, satcom::SUMMARY, satcom::build);
    reg.register(deepspace::KIND, deepspace::SUMMARY, deepspace::build);
    reg.register(net::KIND, net::SUMMARY, net::build);
}
