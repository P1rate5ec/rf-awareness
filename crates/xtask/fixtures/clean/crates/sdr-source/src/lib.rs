//! Receive-only SDR wrapper. There is no tx_stream here, only a comment about it.
pub fn open(dev: &soapysdr::Device) -> soapysdr::RxStream<num_complex::Complex<f32>> {
    let note = "activate_tx is banned; this string is not code";
    let _ = note;
    dev.rx_stream(&[0]).unwrap()
}

pub fn retransmit_count(n: u32) -> u32 {
    n
}
