//! Per-camera static tables: the gravity-aligned azimuth / elevation work grid and everything that depends only on the
//! mount (not on the frame). Built once. The grid columns are azimuth (robot-frame direction, decreasing with the column
//! index = turning right), the rows elevation (row 0 = highest), so every vertical world line is a grid column and a
//! floor point's row depends only on its range: the 45 deg camera roll disappears, and every per-row scale (ground
//! range, expected ball size) is a 1-D table.

use crate::geom::*;

pub const NONE: u32 = u32::MAX;

pub struct Plan {
    pub cam: Cam,
    pub w: usize, // source image size
    pub h: usize,
    pub d: f64, // grid step [rad] (both axes)
    pub gw: usize,
    pub gh: usize,
    pub az0: f64, // azimuth of column 0 [rad, robot frame, unwrapped around the camera yaw]
    pub el0: f64, // elevation of row 0
    /// Source pixel index (y * w + x) of the top-left of the 2 x 2 block averaged into each cell; NONE = outside the
    /// image or the own robot.
    pub lut: Vec<u32>,
    /// first / last valid column per row (gw / 0 when the row has none)
    pub row_lo: Vec<u16>,
    pub row_hi: Vec<u16>,
    pub cam_h: f64,
    /// horizontal ground range from the camera [in] of a floor point seen at each row (inf at / above the horizon)
    pub floor_range: Vec<f32>,
    /// expected radius of a floor ball [grid cells] along elevation (rad_el) and along azimuth (rad_az) per row
    pub ball_rad_el: Vec<f32>,
    pub ball_rad_az: Vec<f32>,
    /// sin / cos of the azimuth of each column
    pub col_sin: Vec<f32>,
    pub col_cos: Vec<f32>,
}

impl Plan {
    /// `selfmask`: 160 x 120 block mask of the own robot (1 = blocked), blocks of 8 px of a 1280 x 960 frame.
    pub fn new(cam: &Cam, selfmask: &[u8], step_deg: f64, el_min_deg: f64, el_max_deg: f64) -> Plan {
        let (w, h) = (cam.lens.w, cam.lens.h);
        let d = step_deg.to_radians();
        // azimuth extent of the image around the camera yaw
        let (mut amin, mut amax) = (f64::INFINITY, f64::NEG_INFINITY);
        let n = 48;
        for iy in 0..=n {
            for ix in 0..=n {
                let r = cam.ray(ix as f64 / n as f64 * (w - 1) as f64, iy as f64 / n as f64 * (h - 1) as f64);
                let el = r[2].asin();
                if el < el_min_deg.to_radians() || el > el_max_deg.to_radians() {
                    continue;
                }
                let a = wrap_pi(r[1].atan2(r[0]) - cam.yaw) + cam.yaw;
                amin = amin.min(a);
                amax = amax.max(a);
            }
        }
        let az0 = amax + 2.0 * d;
        let gw = (((amax - amin) / d).ceil() as usize + 4).max(8);
        let el0 = el_max_deg.to_radians();
        let gh = (((el_max_deg - el_min_deg).to_radians() / d).ceil() as usize).max(8);
        let mut lut = vec![NONE; gw * gh];
        let mut row_lo = vec![gw as u16; gh];
        let mut row_hi = vec![0u16; gh];
        let sx = w as f64 / 1280.0;
        for r in 0..gh {
            let el = el0 - (r as f64 + 0.5) * d;
            let (se, ce) = el.sin_cos();
            for c in 0..gw {
                let az = az0 - (c as f64 + 0.5) * d;
                let dir = [ce * az.cos(), ce * az.sin(), se];
                if let Some((u, v)) = cam.project_dir(dir) {
                    let (iu, iv) = ((u - 0.5).floor() as i64, (v - 0.5).floor() as i64);
                    if iu < 0 || iv < 0 || iu + 1 >= w as i64 || iv + 1 >= h as i64 {
                        continue;
                    }
                    if !selfmask.is_empty() {
                        let bx = ((u / sx) as usize / 8).min(159);
                        let by = ((v / sx) as usize / 8).min(119);
                        if selfmask[by * 160 + bx] != 0 {
                            continue;
                        }
                    }
                    lut[r * gw + c] = ((iv as u32) << 12) | iu as u32; // y << 12 | x (images up to 4095 px)
                    row_lo[r] = row_lo[r].min(c as u16);
                    row_hi[r] = row_hi[r].max(c as u16);
                }
            }
        }
        let cam_h = cam.pos[2];
        let mut floor_range = vec![f32::INFINITY; gh];
        let mut ball_rad_el = vec![0f32; gh];
        let mut ball_rad_az = vec![0f32; gh];
        for r in 0..gh {
            let el = el0 - (r as f64 + 0.5) * d;
            if el < -1e-3 {
                let hz = cam_h - BALL_R;
                let range_floor = cam_h / (-el).tan();
                floor_range[r] = range_floor as f32;
                // ball centre seen at this elevation: height above the camera -(h - r)
                let dist = hz / (-el).sin();
                let alpha = (BALL_R / dist).clamp(0.0, 0.99).asin();
                ball_rad_el[r] = (alpha / d) as f32;
                ball_rad_az[r] = (alpha / d / el.cos().max(0.05)) as f32;
            }
        }
        let col_sin = (0..gw).map(|c| (az0 - (c as f64 + 0.5) * d).sin() as f32).collect();
        let col_cos = (0..gw).map(|c| (az0 - (c as f64 + 0.5) * d).cos() as f32).collect();
        Plan { cam: cam.clone(), w, h, d, gw, gh, az0, el0, lut, row_lo, row_hi, cam_h, floor_range, ball_rad_el, ball_rad_az, col_sin, col_cos }
    }

    #[inline]
    pub fn el_of_row(&self, r: f64) -> f64 {
        self.el0 - (r + 0.5) * self.d
    }
    #[inline]
    pub fn row_of_el(&self, el: f64) -> f64 {
        (self.el0 - el) / self.d - 0.5
    }
    #[inline]
    pub fn az_of_col(&self, c: f64) -> f64 {
        self.az0 - (c + 0.5) * self.d
    }
    #[inline]
    pub fn col_of_az(&self, az: f64) -> f64 {
        // unwrap around the grid centre
        let mid = self.az0 - 0.5 * self.gw as f64 * self.d;
        let a = wrap_pi(az - mid) + mid;
        (self.az0 - a) / self.d - 0.5
    }
    /// Source pixel of a grid position (cell units), for overlays.
    pub fn grid_to_pixel(&self, c: f64, r: f64) -> Option<(f64, f64)> {
        let az = self.az_of_col(c);
        let el = self.el_of_row(r);
        let ce = el.cos();
        self.cam.project_dir([ce * az.cos(), ce * az.sin(), el.sin()])
    }
}
