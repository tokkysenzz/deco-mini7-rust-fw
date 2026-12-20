//! Offline A/B test. Input is a stream of little-endian pairs of u16 (raw X,Y).
//! (65535,65535) is a pen leave/reset marker. Each output row is a pair of pairs
//! (v36 x,y, v37 x,y), optionally followed by v35 for older logs. The test builds the same Rust module as the firmware.
#![allow(dead_code)]
#[path = "../tests/previous.rs"]
mod legacy;
#[path = "../src/motion.rs"]
mod motion;
#[path = "../tests/v35.rs"]
mod v35;
use std::io::{self, Read, Write};
fn main() -> io::Result<()> {
    let mut buffer = Vec::new();
    io::stdin().read_to_end(&mut buffer)?;
    assert_eq!(buffer.len() % 4, 0);
    let mut old = std::env::args()
        .nth(1)
        .filter(|a| a == "--v35")
        .map(|_| v35::CoordFilter::new());
    let mut prev = legacy::CoordFilter::new();
    let mut curr = motion::CoordFilter::new();
    let mut out = io::BufWriter::new(io::stdout().lock());
    for bytes in buffer.chunks_exact(4) {
        let x = u16::from_le_bytes([bytes[0], bytes[1]]);
        let y = u16::from_le_bytes([bytes[2], bytes[3]]);
        if (x, y) == (65535, 65535) {
            prev = legacy::CoordFilter::new();
            curr.reset();
            out.write_all(&[255; 8])?;
            if let Some(f) = old.as_mut() {
                *f = v35::CoordFilter::new();
                out.write_all(&[255; 4])?;
            }
            continue;
        }
        assert!(x <= 35560 && y <= 22219);
        let (a, b) = prev.filter(x, y);
        let (c, d) = curr.filter(x, y);
        for v in [a, b, c, d] {
            out.write_all(&v.to_le_bytes())?;
        }
        if let Some(f) = old.as_mut() {
            let (x35, y35) = f.filter(x, y);
            out.write_all(&x35.to_le_bytes())?;
            out.write_all(&y35.to_le_bytes())?;
        }
    }
    out.flush()
}
