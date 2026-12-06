//! tag36h11 patterns for the 16 BIOBUZZ ids (30..=45) and the decoder tables.

use crate::tagdata::{BIT_X, BIT_Y, CODES};

/// Per tag: 8x8 module pattern (1 = white, 0 = black), row-major (my * 8 + mx); border modules are black.
#[derive(Clone)]
pub struct TagDb {
    pub ids: [u8; 16],
    pub pat: [[u8; 64]; 16],
    /// 36-bit code as sampled (bit i = (code >> (35 - i)) & 1, i-th data cell), per rotation 0..3 of the printed tag.
    pub rot_code: [[u64; 4]; 16],
}

impl TagDb {
    pub fn new() -> TagDb {
        let mut ids = [0u8; 16];
        let mut pat = [[0u8; 64]; 16];
        let mut rot_code = [[0u64; 4]; 16];
        for (k, (id, code)) in CODES.iter().enumerate() {
            ids[k] = *id;
            for i in 0..36 {
                let bit = ((code >> (35 - i)) & 1) as u8;
                pat[k][BIT_Y[i] as usize * 8 + BIT_X[i] as usize] = bit;
            }
            // the code a decoder reads when the tag is seen rotated by r quarter turns (clockwise as displayed)
            for r in 0..4 {
                let mut c = 0u64;
                for i in 0..36 {
                    let (mx, my) = (BIT_X[i] as usize, BIT_Y[i] as usize);
                    // sample position in the rotated view -> source module
                    let (sx, sy) = rotate_module(mx, my, r);
                    c = (c << 1) | pat[k][sy * 8 + sx] as u64;
                }
                rot_code[k][r] = c;
            }
        }
        TagDb { ids, pat, rot_code }
    }
    pub fn index(&self, id: u8) -> Option<usize> {
        self.ids.iter().position(|&x| x == id)
    }
}

/// Module (mx, my) of the view rotated r quarter turns clockwise -> the module of the unrotated tag it shows.
#[inline]
pub fn rotate_module(mx: usize, my: usize, r: usize) -> (usize, usize) {
    match r & 3 {
        0 => (mx, my),
        1 => (my, 7 - mx), // view = tag turned 90 deg clockwise: view(x, y) = tag(y, 7 - x)
        2 => (7 - mx, 7 - my),
        _ => (7 - my, mx),
    }
}

pub fn hamming(a: u64, b: u64) -> u32 {
    (a ^ b).count_ones()
}
