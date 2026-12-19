//! The IQ block type consumed by the pipeline.

use num_complex::Complex32;

/// A block of complex baseband samples.
///
/// Identical in shape to the struct produced by the `sdr-source` crate (to be unified
/// later). Samples are normalised to full scale 1.0 (a complex tone of amplitude 1.0
/// is 0 dBFS).
#[derive(Clone, Debug, PartialEq)]
pub struct IqBlock {
    /// RF centre frequency in Hz (frequency of baseband 0 Hz).
    pub center_hz: u64,
    /// Complex sample rate in samples/s.
    pub sample_rate: f64,
    /// Timestamp of `samples[0]`, ns since the Unix epoch.
    pub t0_ns: u64,
    pub samples: Vec<Complex32>,
}

impl IqBlock {
    /// Duration of the block in nanoseconds.
    pub fn duration_ns(&self) -> u64 {
        (self.samples.len() as f64 * 1e9 / self.sample_rate).round() as u64
    }

    /// Splits a long sample vector into consecutive blocks of `block_len` samples with
    /// contiguous timestamps (handy for tests and file replay).
    pub fn chunked(
        center_hz: u64,
        sample_rate: f64,
        t0_ns: u64,
        samples: &[Complex32],
        block_len: usize,
    ) -> Vec<IqBlock> {
        let block_len = block_len.max(1);
        samples
            .chunks(block_len)
            .enumerate()
            .map(|(i, c)| IqBlock {
                center_hz,
                sample_rate,
                t0_ns: t0_ns + ((i * block_len) as f64 * 1e9 / sample_rate).round() as u64,
                samples: c.to_vec(),
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chunking_keeps_time() {
        let s = vec![Complex32::new(0.0, 0.0); 2500];
        let blocks = IqBlock::chunked(915_000_000, 1e6, 1_000, &s, 1000);
        assert_eq!(blocks.len(), 3);
        assert_eq!(blocks[1].t0_ns, 1_000 + 1_000_000);
        assert_eq!(blocks[2].samples.len(), 500);
        assert_eq!(blocks[0].duration_ns(), 1_000_000);
    }
}
