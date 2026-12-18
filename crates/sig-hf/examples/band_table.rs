//! Prints a small day/night table for one path. Run with
//! `cargo run -p sig-hf --example band_table`.

use sig_hf::{Environment, HfLink, IonoParams, Site, muf_luf_curve};

fn main() -> Result<(), sig_hf::HfError> {
    // 2024-03-20 00:00 UTC, Ottawa to Chicago (about 1030 km), 100 W, R12 = 100.
    let start = 1_710_892_800.0;
    let rx = Site::new(41.9, -87.6);
    let link = HfLink {
        tx: Site::new(45.4, -75.7),
        frequency_hz: 7.1e6,
        tx_power_dbm: 50.0,
        tx_antenna_gain_dbi: 2.0,
        rx_antenna_gain_dbi: 2.0,
        bandwidth_hz: 3000.0,
        required_snr_db: 10.0,
        environment: Environment::Residential,
        ground: None,
        iono: IonoParams {
            r12: 100.0,
            ..IonoParams::default()
        },
    };
    println!("UTC  MUF MHz  LUF MHz   SNR dB at 3.6 / 7.1 / 14.2 / 21.2 MHz (mode)");
    for p in muf_luf_curve(&link, rx, start, 2.0 * 3600.0, 13)? {
        let hour = (p.unix_s - start) / 3600.0;
        let luf = p
            .luf_hz
            .map_or_else(|| "  -- ".to_string(), |f| format!("{:5.1}", f / 1e6));
        let mut cells = String::new();
        for f in [3.6e6, 7.1e6, 14.2e6, 21.2e6] {
            let q = link.predict_at(rx, p.unix_s, f)?;
            let mark = if q.open { ' ' } else { 'x' };
            cells.push_str(&format!(" {:6.1}{mark}({:?})", q.snr_db, q.mode));
        }
        println!("{hour:4.0}  {:6.1}  {luf}  {cells}", p.muf_hz / 1e6);
    }
    Ok(())
}
