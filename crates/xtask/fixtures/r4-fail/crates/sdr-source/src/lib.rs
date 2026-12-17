pub fn send(s: &mut Stream, buf: &[num_complex::Complex<f32>]) {
    s.write_stream(&[buf]).unwrap();
}

pub fn transmit_burst() {}
