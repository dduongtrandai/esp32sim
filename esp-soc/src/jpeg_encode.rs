//! A small baseline JPEG encoder (4:2:0, the tables of ITU-T T.81 Annex K), for a camera board
//! whose sketch asks for JPEG and whose host gave a plain picture.

/// Where each coefficient of the zigzag sits in the 8 x 8 block.
const ZIGZAG: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];
const LUMA_Q: [u16; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56, 14, 17, 22, 29, 51, 87, 80, 62,
    18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113, 92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
];
const CHROMA_Q: [u16; 64] = [
    17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99, 24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
];
/// Huffman tables as a DHT segment holds them: codes per length 1..16, then the symbols.
const DC_LUMA: ([u8; 16], &[u8]) = ([0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0], &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]);
const DC_CHROMA: ([u8; 16], &[u8]) = ([0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0], &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]);
const AC_LUMA: ([u8; 16], &[u8]) = ([0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 125], &[
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91,
    0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a,
    0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53,
    0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79,
    0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9,
    0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2,
    0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa,
]);
const AC_CHROMA: ([u8; 16], &[u8]) = ([0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 119], &[
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71, 0x13, 0x22, 0x32, 0x81, 0x08, 0x14,
    0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0, 0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17,
    0x18, 0x19, 0x1a, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a,
    0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78,
    0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3,
    0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7,
    0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2,
    0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa,
]);

/// The code and its length for each symbol, in canonical order.
fn codes((counts, symbols): ([u8; 16], &[u8])) -> [(u16, u8); 256] {
    let mut out = [(0, 0); 256];
    let (mut code, mut at) = (0u16, 0);
    for (len, &n) in counts.iter().enumerate() {
        for _ in 0..n {
            out[symbols[at] as usize] = (code, len as u8 + 1);
            code += 1;
            at += 1;
        }
        code <<= 1;
    }
    out
}

struct Bits { out: Vec<u8>, acc: u32, n: u32 }

impl Bits {
    fn put(&mut self, code: u16, len: u8) {
        self.acc = (self.acc << len) | (code as u32 & ((1u32 << len) - 1));
        self.n += len as u32;
        while self.n >= 8 {
            let b = (self.acc >> (self.n - 8)) as u8;
            self.out.push(b);
            if b == 0xff { self.out.push(0); }
            self.n -= 8;
        }
    }
    fn end(&mut self) {
        if self.n > 0 { let pad = 8 - self.n as u8; self.put((1 << pad) - 1, pad); }
    }
}

/// The bits a signed value takes and the bits that say it.
fn magnitude(v: i32) -> (u8, u16) {
    let size = (32 - v.unsigned_abs().leading_zeros()) as u8;
    let bits = if v < 0 { v - 1 } else { v };
    (size, (bits as u32 & ((1u32 << size) - 1)) as u16)
}

struct Coder { cos: [[f32; 8]; 8] }

impl Coder {
    fn new() -> Self {
        let mut cos = [[0.0; 8]; 8];
        for (u, row) in cos.iter_mut().enumerate() {
            let c = if u == 0 { std::f32::consts::FRAC_1_SQRT_2 } else { 1.0 };
            for (x, v) in row.iter_mut().enumerate() { *v = 0.5 * c * ((2 * x + 1) as f32 * u as f32 * std::f32::consts::PI / 16.0).cos(); }
        }
        Coder { cos }
    }

    /// DCT, quantisation and Huffman coding of one block; returns its DC value.
    fn block(&self, bits: &mut Bits, samples: &[f32; 64], q: &[u16; 64], dc: &[(u16, u8); 256], ac: &[(u16, u8); 256], before: i32) -> i32 {
        let mut rows = [0.0f32; 64];
        for y in 0..8 {
            for u in 0..8 { rows[y * 8 + u] = (0..8).map(|x| samples[y * 8 + x] * self.cos[u][x]).sum(); }
        }
        let mut quantised = [0i32; 64];
        for v in 0..8 {
            for u in 0..8 {
                let f: f32 = (0..8).map(|y| rows[y * 8 + u] * self.cos[v][y]).sum();
                quantised[v * 8 + u] = (f / q[v * 8 + u] as f32).round() as i32;
            }
        }
        let (size, value) = magnitude(quantised[0] - before);
        bits.put(dc[size as usize].0, dc[size as usize].1);
        if size > 0 { bits.put(value, size); }
        let mut zeros = 0;
        for &at in &ZIGZAG[1..] {
            let v = quantised[at];
            if v == 0 { zeros += 1; continue; }
            while zeros > 15 { bits.put(ac[0xf0].0, ac[0xf0].1); zeros -= 16; }
            let (size, value) = magnitude(v);
            let symbol = (zeros << 4) | size as usize;
            bits.put(ac[symbol].0, ac[symbol].1);
            bits.put(value, size);
            zeros = 0;
        }
        if zeros > 0 { bits.put(ac[0].0, ac[0].1); }
        quantised[0]
    }
}

/// `rgb` (`w` x `h`, three bytes a pixel) as a JFIF file; `quality` 1 to 100 as libjpeg scales it.
pub fn encode(rgb: &[u8], w: u32, h: u32, quality: u8) -> Option<Vec<u8>> {
    let (w, h) = (w as usize, h as usize);
    if w == 0 || h == 0 || w > 0xffff || h > 0xffff || rgb.len() < w * h * 3 { return None; }
    let quality = quality.clamp(1, 100) as u32;
    let scale = if quality < 50 { 5000 / quality } else { 200 - quality * 2 };
    let table = |base: &[u16; 64]| -> [u16; 64] { std::array::from_fn(|i| ((base[i] as u32 * scale + 50) / 100).clamp(1, 255) as u16) };
    let (lq, cq) = (table(&LUMA_Q), table(&CHROMA_Q));

    let mut out = vec![0xff, 0xd8, 0xff, 0xe0, 0, 16, b'J', b'F', b'I', b'F', 0, 1, 1, 0, 0, 1, 0, 1, 0, 0];
    let segment = |out: &mut Vec<u8>, marker: u8, body: &[u8]| {
        out.extend_from_slice(&[0xff, marker, ((body.len() + 2) >> 8) as u8, (body.len() + 2) as u8]);
        out.extend_from_slice(body);
    };
    for (id, q) in [(0u8, &lq), (1, &cq)] {
        let mut body = vec![id];
        body.extend(ZIGZAG.iter().map(|&at| q[at] as u8));
        segment(&mut out, 0xdb, &body);
    }
    segment(&mut out, 0xc0, &[8, (h >> 8) as u8, h as u8, (w >> 8) as u8, w as u8, 3, 1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1]);
    for (class, (counts, symbols)) in [(0x00u8, DC_LUMA), (0x10, AC_LUMA), (0x01, DC_CHROMA), (0x11, AC_CHROMA)] {
        let mut body = vec![class];
        body.extend_from_slice(&counts);
        body.extend_from_slice(symbols);
        segment(&mut out, 0xc4, &body);
    }
    segment(&mut out, 0xda, &[3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0]);

    let (dcl, acl, dcc, acc) = (codes(DC_LUMA), codes(AC_LUMA), codes(DC_CHROMA), codes(AC_CHROMA));
    let coder = Coder::new();
    let mut bits = Bits { out, acc: 0, n: 0 };
    let mut last = [0i32; 3];
    // the pixel at (x, y), the edge repeated past the picture
    let ycc = |x: usize, y: usize| -> [f32; 3] {
        let o = (y.min(h - 1) * w + x.min(w - 1)) * 3;
        let (r, g, b) = (rgb[o] as f32, rgb[o + 1] as f32, rgb[o + 2] as f32);
        [0.299 * r + 0.587 * g + 0.114 * b - 128.0, -0.168_736 * r - 0.331_264 * g + 0.5 * b, 0.5 * r - 0.418_688 * g - 0.081_312 * b]
    };
    for top in (0..h).step_by(16) {
        for left in (0..w).step_by(16) {
            let mut luma = [[0.0f32; 64]; 4];
            let mut chroma = [[0.0f32; 64]; 2];
            for y in 0..16 {
                for x in 0..16 {
                    let [yy, cb, cr] = ycc(left + x, top + y);
                    luma[y / 8 * 2 + x / 8][(y % 8) * 8 + x % 8] = yy;
                    chroma[0][(y / 2) * 8 + x / 2] += cb / 4.0;
                    chroma[1][(y / 2) * 8 + x / 2] += cr / 4.0;
                }
            }
            for block in &luma { last[0] = coder.block(&mut bits, block, &lq, &dcl, &acl, last[0]); }
            for (i, block) in chroma.iter().enumerate() { last[i + 1] = coder.block(&mut bits, block, &cq, &dcc, &acc, last[i + 1]); }
        }
    }
    bits.end();
    let mut out = bits.out;
    out.extend_from_slice(&[0xff, 0xd9]);
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_a_jpeg_of_the_asked_size_that_parses() {
        let (w, h) = (40u32, 24u32);
        let rgb: Vec<u8> = (0..w * h).flat_map(|i| [(i % 256) as u8, (i / 7 % 256) as u8, 90]).collect();
        let file = encode(&rgb, w, h, 70).unwrap();
        assert_eq!(&file[..2], &[0xff, 0xd8]);
        assert_eq!(&file[file.len() - 2..], &[0xff, 0xd9]);
        let parsed = crate::picture::Jpeg::parse(file).unwrap();
        assert_eq!((parsed.w, parsed.h), (w, h));
    }
}
