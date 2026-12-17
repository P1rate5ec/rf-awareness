fn main() {
    let dev = soapysdr::Device::new("driver=hackrf").unwrap();
    activate_tx(&dev);
    let mut tx = dev.tx_stream::<num_complex::Complex<f32>>(&[0]).unwrap();
    let _ = &mut tx;
}
