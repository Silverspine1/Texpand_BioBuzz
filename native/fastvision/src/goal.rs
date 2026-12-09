//! Goal (our HIVE rocker) tilt from its alliance-coloured outline, and the TIP detector on top of it (2026-12-08).
//!
//! Why not the AprilTags: the tag clusters sit on the bottom faces of the CELLs and face +-y, so from the alliance sides of
//! the field (where the robot shoots) they are not visible. The CELLs themselves are red / blue (rules 9.6.2: "either both
//! red or both blue") and big (21 x 14 x 12 in each, 50 in tip to tip), so their silhouette is visible from almost anywhere.
//!
//! Per frame (`GoalDetector::measure`):
//! 1. From the pose prior (odometry) the window of the picture where our rocker can be (both stops, +-36 deg, grown by the
//!    pose uncertainty) is laid out as a gravity-aligned azimuth / elevation grid (robot frame; the robot is level, so
//!    "up" in the grid is up in the world and the 45 deg camera roll disappears). The grid step adapts so the window
//!    has at most `max_cells` cells (0.25 deg minimum).
//! 2. Every grid cell is read once (2 x 2 pixel average through the lens model) and classified: OUR colour, the OTHER
//!    alliance's colour (= an occluder: the other rocker, an opponent's plate -> ignored), background. Cells outside the
//!    picture, on the own robot (CAD mask), or behind a known static occluder in front of the rocker (HIVE frame tubes,
//!    the A-frame panels) are ignored too.
//! 3. The model silhouette (the two CELL prisms, projected with subdivided edges, convex hull per CELL, area-sampled
//!    coverage) is compared with the observed mask for rocker angles -36..36 deg: cost = sum (obs - pred)^2 / sum max(obs,
//!    pred) over the cells that can be seen (1 - soft IoU). The prediction is shifted to the observed centroid (clamped to
//!    what the pose uncertainty allows), so odometry errors move the silhouette, not the angle. Coarse 4 deg scan, hill
//!    climb to 0.25 deg, parabola through the last three.
//! 4. Valid when enough of our colour is seen, enough of the silhouette is visible, the fit is good, and the view tells the
//!    two stops apart.
//!
//! The angle is the rocker's angle about the field +x axis, as the physics' `hive_angle_deg` (red rests at -30, blue at
//! +30). Robot motion is removed by construction: every frame is an absolute angle in the field frame from that frame's
//! pose, so driving and turning only matter through the pose error (absorbed by the shift) and the frame time stamp.
//!
//! `GoalFilter` turns the per-frame angles of both cameras into a swing rate and TIP events (see its doc).

use crate::geom::*;

#[derive(Clone, Debug)]
pub struct GoalConfig {
    /// whose rocker is ours: 0 red, 1 blue
    pub hive: usize,
    /// colour windows, OpenCV HSV (H 0-179). Red wraps: h >= red_h_lo or h <= red_h_hi.
    pub red_h_lo: i32,
    pub red_h_hi: i32,
    pub blue_h_lo: i32,
    pub blue_h_hi: i32,
    pub s_min: i32,
    pub v_min: i32,
    /// grid size limit (cells) and the finest step (deg)
    pub max_cells: usize,
    pub min_step_deg: f64,
    /// validity
    pub min_ours: usize,
    pub min_visible: f64,
    pub max_cost: f64,
    pub min_contrast: f64,
    pub max_range_in: f64,
    pub min_range_in: f64,
}

impl Default for GoalConfig {
    fn default() -> GoalConfig {
        GoalConfig {
            hive: 0,
            red_h_lo: 165,
            red_h_hi: 10,
            blue_h_lo: 95,
            blue_h_hi: 130,
            s_min: 90,
            v_min: 45,
            max_cells: 2500,
            min_step_deg: 0.25,
            min_ours: 25,
            min_visible: 0.30,
            max_cost: 0.30,
            min_contrast: 0.05,
            max_range_in: 150.0,
            min_range_in: 14.0,
        }
    }
}

/// Why a frame gave no angle.
pub const R_OK: u8 = 0;
pub const R_NO_PRIOR: u8 = 1;
pub const R_OUT_OF_VIEW: u8 = 2;
pub const R_FEW_PIXELS: u8 = 3;
pub const R_POOR_FIT: u8 = 4;
pub const R_AMBIGUOUS: u8 = 5;
pub const R_RANGE: u8 = 6;
pub const R_OFF: u8 = 7;

/// One frame's measurement.
#[derive(Clone, Copy, Debug)]
pub struct GoalMeas {
    pub ran: bool,
    pub valid: bool,
    /// rocker angle about the field +x axis, deg
    pub tilt_deg: f64,
    pub cost: f64,
    /// min(cost at angle -+ 8 deg) - cost: how sharply this view pins the angle down
    pub contrast: f64,
    pub n_ours: u32,
    /// share of the predicted silhouette that could be seen
    pub visible: f64,
    pub reason: u8,
    pub us: f32,
    pub step_deg: f32,
    /// alignment shift applied to the model (deg, azimuth / elevation)
    pub shift_deg: [f32; 2],
    /// time (us): known-occluder masks, reading + classifying the window, the fit
    pub prof: [f32; 3],
    /// the fitted silhouette outline (source pixels, both CELLs, up to 12 points each; NaN-padded) for overlays
    pub outline: [[[f32; 2]; 12]; 2],
}

impl Default for GoalMeas {
    fn default() -> GoalMeas {
        GoalMeas {
            ran: false,
            valid: false,
            tilt_deg: f64::NAN,
            cost: f64::NAN,
            contrast: 0.0,
            n_ours: 0,
            visible: 0.0,
            reason: R_OFF,
            us: 0.0,
            step_deg: 0.0,
            shift_deg: [0.0; 2],
            prof: [0.0; 3],
            outline: [[[f32::NAN; 2]; 12]; 2],
        }
    }
}

/// What a frame result carries: this frame's measurement and the filter state after it.
#[derive(Clone, Copy, Debug, Default)]
pub struct GoalOut {
    pub meas: GoalMeas,
    pub filt: FilterState,
}

const OBS_BG: u8 = 0;
const OBS_OURS: u8 = 1;
const OBS_DC: u8 = 2; // seen, but not ours to judge (other colour / known occluder)
const OBS_OUT: u8 = 3; // not in the picture / own robot

pub struct GoalDetector {
    cam: Cam,
    selfmask: Vec<u8>,
    obs: Vec<u8>,
    pred: Vec<f32>,
    tmp: Vec<f32>,
    gw: usize,
    gh: usize,
    az0: f64,
    el0: f64,
    d: f64,
    frame: Vec<Capsule>,
    panels: [[V3; 3]; 2],
    /// the white tag plate on the bottom face of each CELL at the rest angle [hive][cell]: not alliance-coloured, so the
    /// cells it covers are not judged
    plates: [[[V3; 4]; 2]; 2],
    ign: Vec<f32>,
    /// bounding boxes (row0, row1, col0, col1; exclusive ends) of the observed our-colour cells and of the last prediction
    obox: [usize; 4],
    pbox: [usize; 4],
    /// this frame's pose: (sin, cos of the heading, x, y, azimuth reference)
    sc: (f64, f64, f64, f64, f64),
    raw: [Vec<(f64, f64)>; 2],
    raw_pl: [Vec<(f64, f64)>; 2],
    pts: Vec<(f64, f64)>,
    /// known static occluders in front of the rocker (from the prior pose): moved with the model's shift when judged
    occ: Vec<u8>,
    /// the shift of the last fill (whole cells, for `occ`)
    ishift: (i64, i64),
}

/// Soft (area-sampled) fill of a convex polygon (grid coordinates: x = column, y = row, cell (c, r) spans [c, c+1) x
/// [r, r+1)) into `buf` with max().
fn fill_convex(poly: &[(f64, f64)], gw: usize, gh: usize, buf: &mut [f32], row: &mut [f32]) {
    if poly.len() < 3 {
        return;
    }
    const SUB: usize = 4;
    let (mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in poly {
        y0 = y0.min(p.1);
        y1 = y1.max(p.1);
    }
    let ra = y0.floor().max(0.0) as i64;
    let rb = (y1.ceil() as i64).min(gh as i64);
    let n = poly.len();
    for r in ra..rb {
        let r = r as usize;
        let (mut lo, mut hi) = (usize::MAX, 0usize);
        for s in 0..SUB {
            let yc = r as f64 + (s as f64 + 0.5) / SUB as f64;
            let (mut xa, mut xb) = (f64::INFINITY, f64::NEG_INFINITY);
            for k in 0..n {
                let (a, b) = (poly[k], poly[(k + 1) % n]);
                if (a.1 <= yc && b.1 > yc) || (b.1 <= yc && a.1 > yc) {
                    let x = a.0 + (yc - a.1) / (b.1 - a.1) * (b.0 - a.0);
                    xa = xa.min(x);
                    xb = xb.max(x);
                }
            }
            if xa >= xb {
                continue;
            }
            let xa = xa.max(0.0);
            let xb = xb.min(gw as f64);
            if xa >= xb {
                continue;
            }
            let (ca, cb) = (xa.floor() as usize, ((xb.ceil() as usize).min(gw)).max(1) - 1);
            for c in ca..=cb {
                let cov = (xb.min(c as f64 + 1.0) - xa.max(c as f64)).max(0.0);
                row[c] += (cov / SUB as f64) as f32;
            }
            lo = lo.min(ca);
            hi = hi.max(cb);
        }
        if lo <= hi && lo != usize::MAX {
            for c in lo..=hi {
                let v = row[c].min(1.0);
                let o = r * gw + c;
                if v > buf[o] {
                    buf[o] = v;
                }
                row[c] = 0.0;
            }
        }
    }
}

fn convex_hull(p: &mut Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    p.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    p.dedup();
    if p.len() < 3 {
        return p.clone();
    }
    let cr = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0);
    let mut h: Vec<(f64, f64)> = Vec::with_capacity(2 * p.len());
    for &q in p.iter() {
        while h.len() >= 2 && cr(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
            h.pop();
        }
        h.push(q);
    }
    let lo = h.len() + 1;
    for &q in p.iter().rev().skip(1) {
        while h.len() >= lo && cr(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
            h.pop();
        }
        h.push(q);
    }
    h.pop();
    h
}

/// Hue (OpenCV scale 0-179) / saturation / value of an RGB triple; None when the saturation is 0.
#[inline]
fn hsv(r: i32, g: i32, b: i32) -> (i32, i32, i32) {
    let mx = r.max(g).max(b);
    let mn = r.min(g).min(b);
    let dl = mx - mn;
    if dl == 0 || mx == 0 {
        return (0, 0, mx);
    }
    let mut h = if mx == r {
        30 * (g - b) / dl
    } else if mx == g {
        60 + 30 * (b - r) / dl
    } else {
        120 + 30 * (r - g) / dl
    };
    if h < 0 {
        h += 180;
    }
    (h, dl * 255 / mx, mx)
}

#[inline]
fn in_hue(h: i32, lo: i32, hi: i32) -> bool {
    if lo <= hi {
        h >= lo && h <= hi
    } else {
        h >= lo || h <= hi
    }
}

const EDGE_SUB: usize = 3;

/// Tag plate corners (17.6 x 5.2 in around each tag cluster, on the CELL's bottom face) at the rest angle, [hive][cell].
fn tag_plates_rest() -> [[[V3; 4]; 2]; 2] {
    let tg = tags_at(HIVE_REST_DEG);
    let mut out = [[[[0.0; 3]; 4]; 2]; 2];
    for h in 0..2 {
        for c in 0..2 {
            let cl = [[0usize, 1], [3, 2]][h][c];
            let (t0, t3) = (&tg[cl * 4], &tg[cl * 4 + 3]);
            let cc = mul(add(t0.c, t3.c), 0.5);
            let (r, u) = (mul(t0.right, 8.8), mul(t0.up, 2.6));
            out[h][c] = [add(add(cc, r), u), sub(add(cc, r), u), sub(sub(cc, r), u), add(sub(cc, r), u)];
        }
    }
    out
}

impl GoalDetector {
    pub fn new(cam: &Cam, selfmask: &[u8]) -> GoalDetector {
        GoalDetector {
            cam: cam.clone(),
            selfmask: selfmask.to_vec(),
            obs: Vec::new(),
            pred: Vec::new(),
            tmp: Vec::new(),
            gw: 0,
            gh: 0,
            az0: 0.0,
            el0: 0.0,
            d: 0.01,
            frame: hive_frame(),
            panels: frame_panels(),
            plates: tag_plates_rest(),
            ign: Vec::new(),
            obox: [0; 4],
            pbox: [0; 4],
            sc: (0.0, 1.0, 0.0, 0.0, 0.0),
            raw: [Vec::new(), Vec::new()],
            raw_pl: [Vec::new(), Vec::new()],
            pts: Vec::new(),
            occ: Vec::new(),
            ishift: (0, 0),
        }
    }

    /// (azimuth, elevation) in the robot frame of a field point seen from the camera, azimuth unwrapped around `az_ref`.
    #[inline]
    fn azel(&self, prior: &Pose, p: V3, az_ref: f64) -> (f64, f64) {
        let rb = prior.to_robot(p);
        let d = sub(rb, self.cam.pos);
        let az = d[1].atan2(d[0]);
        (az_ref + wrap_pi(az - az_ref), d[2].atan2(d[0].hypot(d[1])))
    }

    /// Grid coordinates of a field point (fast path: the frame's pose sin / cos cached in `self.sc`).
    #[inline]
    fn gxy(&self, p: V3) -> (f64, f64) {
        let (s, c, px, py, az_ref) = self.sc;
        let (dx, dy) = (p[0] - px, p[1] - py);
        let d = [c * dx + s * dy - self.cam.pos[0], -s * dx + c * dy - self.cam.pos[1], p[2] - self.cam.pos[2]];
        let az = d[1].atan2(d[0]);
        let az = az_ref + wrap_pi(az - az_ref);
        let el = d[2].atan2(d[0].hypot(d[1]));
        ((self.az0 - az) / self.d, (self.el0 - el) / self.d)
    }

    #[inline]
    fn grid_xy(&self, az: f64, el: f64) -> (f64, f64) {
        ((self.az0 - az) / self.d, (self.el0 - el) / self.d)
    }

    /// Project the model at rocker angle `ang` (grid coordinates, no shift): per CELL the convex hull of the prism's
    /// vertices plus EDGE_SUB points inside every edge (az / el images of straight 3-D edges are curved), and the hull of
    /// its tag plate.
    fn project(&mut self, hive: usize, ang: f64) {
        let cells = rocker_cells(hive, ang);
        let a = (ang - HIVE_REST_DEG[hive]).to_radians();
        let pv = HIVE_PIVOT[hive];
        let mut pts = std::mem::take(&mut self.pts);
        for (k, pr) in cells.iter().enumerate() {
            pts.clear();
            for q in pr.iter() {
                pts.push(self.gxy(*q));
            }
            for f in PRISM_FACES.iter() {
                for j in 0..f.len() {
                    let (p0, p1) = (pr[f[j]], pr[f[(j + 1) % f.len()]]);
                    for s in 1..=EDGE_SUB {
                        pts.push(self.gxy(add(p0, mul(sub(p1, p0), s as f64 / (EDGE_SUB + 1) as f64))));
                    }
                }
            }
            self.raw[k] = convex_hull(&mut pts);
            pts.clear();
            let pl = self.plates[hive][k];
            for j in 0..4 {
                let (p0, p1) = (pl[j], pl[(j + 1) % 4]);
                for s in 0..2 {
                    pts.push(self.gxy(rot_x_about(add(p0, mul(sub(p1, p0), s as f64 / 2.0)), pv, a)));
                }
            }
            self.raw_pl[k] = convex_hull(&mut pts);
        }
        self.pts = pts;
    }

    /// Fill pred (silhouette) and ign (tag plates) from the projected hulls shifted by (sx, sy) cells.
    fn fill(&mut self, sx: f64, sy: f64) {
        let (gw, gh) = (self.gw, self.gh);
        self.ishift = (sx.round() as i64, sy.round() as i64);
        let [r0, r1, c0, c1] = self.pbox;
        for r in r0..r1 {
            self.pred[r * gw + c0..r * gw + c1].iter_mut().for_each(|v| *v = 0.0);
            self.ign[r * gw + c0..r * gw + c1].iter_mut().for_each(|v| *v = 0.0);
        }
        let (mut y0, mut y1, mut x0, mut x1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        for k in 0..2 {
            for p in self.raw[k].iter_mut().chain(self.raw_pl[k].iter_mut()) {
                p.0 += sx;
                p.1 += sy;
                x0 = x0.min(p.0);
                x1 = x1.max(p.0);
                y0 = y0.min(p.1);
                y1 = y1.max(p.1);
            }
        }
        let cl = |v: f64, n: usize| (v.max(0.0) as usize).min(n);
        self.pbox = if x1 >= x0 {
            [cl(y0.floor() - 1.0, gh), cl(y1.ceil() + 1.0, gh), cl(x0.floor() - 1.0, gw), cl(x1.ceil() + 1.0, gw)]
        } else {
            [0; 4]
        };
        let mut row = std::mem::take(&mut self.tmp);
        row.resize(gw, 0.0);
        for k in 0..2 {
            fill_convex(&self.raw[k], gw, gh, &mut self.pred, &mut row);
            fill_convex(&self.raw_pl[k], gw, gh, &mut self.ign, &mut row);
        }
        self.tmp = row;
        // undo the shift (the projection is kept unshifted)
        for k in 0..2 {
            for p in self.raw[k].iter_mut().chain(self.raw_pl[k].iter_mut()) {
                p.0 -= sx;
                p.1 -= sy;
            }
        }
    }

    /// cost (1 - soft IoU over the judged cells), centroid of pred over judged cells, predicted area judged / total
    fn score(&self) -> (f64, (f64, f64), f64, f64) {
        let (mut num, mut den, mut sp, mut cx, mut cy, mut tot) = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64);
        let (o, p) = (self.obox, self.pbox);
        let (r0, r1, c0, c1) = (o[0].min(p[0]), o[1].max(p[1]), o[2].min(p[2]), o[3].max(p[3]));
        let (gw, gh) = (self.gw as i64, self.gh as i64);
        let (isx, isy) = self.ishift;
        for r in r0..r1 {
            let ro = r as i64 - isy;
            for c in c0..c1 {
                let i = r * self.gw + c;
                if self.ign[i] > 0.5 {
                    continue;
                }
                let co = c as i64 - isx;
                if ro >= 0 && ro < gh && co >= 0 && co < gw && self.occ[(ro * gw + co) as usize] != 0 {
                    continue;
                }
                let p = self.pred[i] as f64;
                tot += p;
                let o = self.obs[i];
                if o >= OBS_DC {
                    continue;
                }
                let ov = if o == OBS_OURS { 1.0 } else { 0.0 };
                num += (ov - p) * (ov - p);
                den += ov.max(p);
                sp += p;
                cx += p * (c as f64 + 0.5);
                cy += p * (r as f64 + 0.5);
            }
        }
        let cost = if den > 0.0 { num / den } else { 1.0 };
        let cen = if sp > 1e-9 { (cx / sp, cy / sp) } else { (f64::NAN, f64::NAN) };
        (cost, cen, sp, tot)
    }

    /// Measure our rocker's angle in one frame. `px`: w x h image, B bytes per pixel (3 RGB / 4 RGBA), `stride` bytes per row.
    pub fn measure<const B: usize>(&mut self, px: &[u8], stride: usize, prior: Pose, sigma_in: f64, cfg: &GoalConfig) -> GoalMeas {
        let t0 = std::time::Instant::now();
        let mut m = GoalMeas { ran: true, reason: R_OK, ..GoalMeas::default() };
        let hive = cfg.hive.min(1);
        let pivot = HIVE_PIVOT[hive];
        let o = prior.to_field(self.cam.pos);
        let range = (pivot[0] - o[0]).hypot(pivot[1] - o[1]);
        if range > cfg.max_range_in || range < cfg.min_range_in {
            m.reason = R_RANGE;
            m.us = t0.elapsed().as_secs_f32() * 1e6;
            return m;
        }
        let dist3 = norm(sub(pivot, o));
        let (az_ref, _) = self.azel(&prior, pivot, 0.0);
        let (sth, cth) = prior.th.sin_cos();
        self.sc = (sth, cth, prior.x, prior.y, az_ref);
        // window over all angles
        let (mut a0, mut a1, mut e0, mut e1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        for k in 0..=6 {
            let ang = -36.0 + 12.0 * k as f64;
            for c in rocker_cells(hive, ang).iter() {
                for q in c.iter() {
                    let (az, el) = self.azel(&prior, *q, az_ref);
                    a0 = a0.min(az);
                    a1 = a1.max(az);
                    e0 = e0.min(el);
                    e1 = e1.max(el);
                }
            }
        }
        let margin = (1.5 * sigma_in.max(0.5) / range).atan() + 1.5f64.to_radians();
        a0 -= margin;
        a1 += margin;
        e0 -= margin;
        e1 = (e1 + margin).min(1.45);
        let span = ((a1 - a0) * (e1 - e0)).max(1e-6);
        let d = (span / cfg.max_cells as f64).sqrt().max(cfg.min_step_deg.to_radians());
        self.d = d;
        self.az0 = a1;
        self.el0 = e1;
        self.gw = (((a1 - a0) / d).ceil() as usize).max(4);
        self.gh = (((e1 - e0) / d).ceil() as usize).max(4);
        m.step_deg = d.to_degrees() as f32;
        let (gw, gh) = (self.gw, self.gh);
        self.obs.clear();
        self.obs.resize(gw * gh, OBS_BG);
        self.pred.clear();
        self.pred.resize(gw * gh, 0.0);
        self.ign.clear();
        self.ign.resize(gw * gh, 0.0);
        self.occ.clear();
        self.occ.resize(gw * gh, 0);
        self.pbox = [0; 4];
        self.ishift = (0, 0);
        let t_occ = std::time::Instant::now();
        // known static occluders in front of the rocker: A-frame panels, frame tubes
        for pn in self.panels.iter() {
            let cen = mul(add(add(pn[0], pn[1]), pn[2]), 1.0 / 3.0);
            if norm(sub(cen, o)) >= dist3 {
                continue;
            }
            let mut pts = Vec::with_capacity(24);
            for k in 0..3 {
                let (a, b) = (pn[k], pn[(k + 1) % 3]);
                for s in 0..8 {
                    let p = add(a, mul(sub(b, a), s as f64 / 8.0));
                    let (az, el) = self.azel(&prior, p, az_ref);
                    pts.push(self.grid_xy(az, el));
                }
            }
            let hull = convex_hull(&mut pts);
            let mut tmp = vec![0f32; gw * gh];
            let mut row = vec![0f32; gw];
            fill_convex(&hull, gw, gh, &mut tmp, &mut row);
            for (i, v) in tmp.iter().enumerate() {
                if *v > 0.3 {
                    self.occ[i] = 1;
                }
            }
        }
        for cap in self.frame.iter() {
            let len = norm(sub(cap.b, cap.a));
            let n = (len / 1.0).ceil() as usize + 1;
            for s in 0..=n {
                let p = add(cap.a, mul(sub(cap.b, cap.a), s as f64 / n as f64));
                let dp = norm(sub(p, o));
                if dp >= dist3 + 2.0 || dp < 1.0 {
                    continue;
                }
                let (az, el) = self.azel(&prior, p, az_ref);
                let (gx, gy) = self.grid_xy(az, el);
                let rad = ((cap.r + 0.4) / dp) / d + 0.5;
                let (xa, xb) = ((gx - rad).floor().max(0.0) as i64, ((gx + rad).ceil() as i64).min(gw as i64 - 1));
                let (ya, yb) = ((gy - rad).floor().max(0.0) as i64, ((gy + rad).ceil() as i64).min(gh as i64 - 1));
                for y in ya..=yb {
                    for x in xa..=xb {
                        let (dx, dy) = (x as f64 + 0.5 - gx, y as f64 + 0.5 - gy);
                        if dx * dx + dy * dy <= rad * rad {
                            self.occ[y as usize * gw + x as usize] = 1;
                        }
                    }
                }
            }
        }
        let t_read = std::time::Instant::now();
        let (w, h) = (self.cam.lens.w, self.cam.lens.h);
        let sx = w as f64 / 1280.0;
        // quick view check before reading anything: how many model points (stops and level) land in the picture, off the
        // own robot? None -> out of view (most frames of an AUTO: the camera looks elsewhere)
        {
            let (mut n_in, mut n_all) = (0usize, 0usize);
            for ang in [-HIVE_STOP_DEG, 0.0, HIVE_STOP_DEG] {
                for c in rocker_cells(hive, ang).iter() {
                    for q in c.iter() {
                        n_all += 1;
                        let rb = prior.to_robot(*q);
                        if let Some((u, v)) = self.cam.project(rb) {
                            if u >= 1.0 && v >= 1.0 && u < w as f64 - 2.0 && v < h as f64 - 2.0 {
                                let bx = ((u / sx) as usize / 8).min(159);
                                let by = ((v / sx) as usize / 8).min(119);
                                if self.selfmask.is_empty() || self.selfmask[by * 160 + bx] == 0 {
                                    n_in += 1;
                                }
                            }
                        }
                    }
                }
            }
            if (n_in as f64) < 0.15 * n_all as f64 {
                m.reason = R_OUT_OF_VIEW;
                m.us = t0.elapsed().as_secs_f32() * 1e6;
                return m;
            }
        }
        // read and classify the window
        let mut n_ours = 0usize;
        let mut n_seen = 0usize;
        for r in 0..gh {
            let el = e1 - (r as f64 + 0.5) * d;
            let (se, ce) = el.sin_cos();
            for c in 0..gw {
                let i = r * gw + c;
                let az = a1 - (c as f64 + 0.5) * d;
                let dir = [ce * az.cos(), ce * az.sin(), se];
                let (u, v) = match self.cam.project_dir(dir) {
                    Some(q) => q,
                    None => {
                        self.obs[i] = OBS_OUT;
                        continue;
                    }
                };
                let (iu, iv) = ((u - 0.5).floor() as i64, (v - 0.5).floor() as i64);
                if iu < 0 || iv < 0 || iu + 1 >= w as i64 || iv + 1 >= h as i64 {
                    self.obs[i] = OBS_OUT;
                    continue;
                }
                if !self.selfmask.is_empty() {
                    let bx = ((u / sx) as usize / 8).min(159);
                    let by = ((v / sx) as usize / 8).min(119);
                    if self.selfmask[by * 160 + bx] != 0 {
                        self.obs[i] = OBS_OUT;
                        continue;
                    }
                }
                let a = iv as usize * stride + iu as usize * B;
                let b = a + stride;
                let rr = (px[a] as i32 + px[a + B] as i32 + px[b] as i32 + px[b + B] as i32) >> 2;
                let gg = (px[a + 1] as i32 + px[a + B + 1] as i32 + px[b + 1] as i32 + px[b + B + 1] as i32) >> 2;
                let bb = (px[a + 2] as i32 + px[a + B + 2] as i32 + px[b + 2] as i32 + px[b + B + 2] as i32) >> 2;
                let (hh, ss, vv) = hsv(rr, gg, bb);
                n_seen += 1;
                if ss >= cfg.s_min && vv >= cfg.v_min {
                    let red = in_hue(hh, cfg.red_h_lo, cfg.red_h_hi);
                    let blue = in_hue(hh, cfg.blue_h_lo, cfg.blue_h_hi);
                    let ours = if hive == 0 { red } else { blue };
                    let other = if hive == 0 { blue } else { red };
                    if ours {
                        self.obs[i] = OBS_OURS;
                        n_ours += 1;
                    } else if other {
                        self.obs[i] = OBS_DC;
                    }
                }
            }
        }
        m.n_ours = n_ours as u32;
        if n_seen == 0 || n_ours < cfg.min_ours {
            m.reason = if n_seen == 0 { R_OUT_OF_VIEW } else { R_FEW_PIXELS };
            m.us = t0.elapsed().as_secs_f32() * 1e6;
            return m;
        }
        let t_fit = std::time::Instant::now();
        m.prof = [(t_read - t_occ).as_secs_f32() * 1e6, (t_fit - t_read).as_secs_f32() * 1e6, 0.0];
        // observed centroid
        let (mut ox, mut oy) = (0.0, 0.0);
        let mut ob = [gh, 0, gw, 0];
        for r in 0..gh {
            for c in 0..gw {
                if self.obs[r * gw + c] == OBS_OURS {
                    ox += c as f64 + 0.5;
                    oy += r as f64 + 0.5;
                    ob = [ob[0].min(r), ob[1].max(r + 1), ob[2].min(c), ob[3].max(c + 1)];
                }
            }
        }
        self.obox = if ob[1] > ob[0] { ob } else { [0; 4] };
        let have_obs = n_ours > 0;
        if have_obs {
            ox /= n_ours as f64;
            oy /= n_ours as f64;
        }
        let max_shift = ((2.0 * sigma_in.max(0.5) + 1.0) / range).atan() / d + 1.0;
        // cost of angle `ang`: shift = the given one, or aligned to the observed centroid (clamped)
        let eval = |me: &mut GoalDetector, ang: f64, shift: Option<(f64, f64)>| -> (f64, (f64, f64), f64, f64) {
            me.project(hive, ang);
            let s = match shift {
                Some(s) => s,
                None => {
                    me.fill(0.0, 0.0);
                    let (_c, cen, _sp, _t) = me.score();
                    if have_obs && cen.0.is_finite() {
                        ((ox - cen.0).clamp(-max_shift, max_shift), (oy - cen.1).clamp(-max_shift, max_shift))
                    } else {
                        (0.0, 0.0)
                    }
                }
            };
            me.fill(s.0, s.1);
            let (c, _cen, sp, tot) = me.score();
            (c, s, sp, tot)
        };
        // coarse scan (6 deg), each angle aligned to the observed centroid
        let (mut best_a, mut best_c) = (0.0, f64::INFINITY);
        let mut k = -36.0;
        while k <= 36.0 + 1e-9 {
            let (c, _s, _, _) = eval(self, k, None);
            if c < best_c {
                best_c = c;
                best_a = k;
            }
            k += 6.0;
        }
        // refine: the shift by a pattern search on the cost itself (the centroid is biased when the rocker is cut by the
        // picture edge or an occluder), then the angle with the shift fixed, then the shift once more
        let (c0, s0, _, _) = eval(self, best_a, None);
        best_c = c0;
        let mut best_s = s0;
        let shift_search = |me: &mut GoalDetector, ang: f64, s: &mut (f64, f64), c: &mut f64, mut st: f64| {
            me.project(hive, ang);
            while st >= 0.25 - 1e-9 {
                let mut moved = false;
                for (dx, dy) in [(st, 0.0), (-st, 0.0), (0.0, st), (0.0, -st)] {
                    let q = ((s.0 + dx).clamp(-max_shift, max_shift), (s.1 + dy).clamp(-max_shift, max_shift));
                    me.fill(q.0, q.1);
                    let cq = me.score().0;
                    if cq < *c - 1e-12 {
                        *c = cq;
                        *s = q;
                        moved = true;
                        break;
                    }
                }
                if !moved {
                    st *= 0.5;
                }
            }
        };
        shift_search(self, best_a, &mut best_s, &mut best_c, 1.0);
        let mut step = 3.0;
        while step >= 0.375 - 1e-9 {
            let (cm, _, _, _) = eval(self, (best_a - step).max(-38.0), Some(best_s));
            let (cp, _, _, _) = eval(self, (best_a + step).min(38.0), Some(best_s));
            if cm < best_c && cm <= cp {
                best_a -= step;
                best_c = cm;
            } else if cp < best_c {
                best_a += step;
                best_c = cp;
            } else {
                step *= 0.5;
            }
        }
        shift_search(self, best_a, &mut best_s, &mut best_c, 0.5);
        // parabola through best +- 0.375
        let hstep = 0.375;
        let cl = eval(self, best_a - hstep, Some(best_s)).0;
        let cr = eval(self, best_a + hstep, Some(best_s)).0;
        let den = cl - 2.0 * best_c + cr;
        let mut tilt = best_a;
        if den > 1e-9 {
            tilt += (0.5 * (cl - cr) / den).clamp(-1.0, 1.0) * hstep;
        }
        // how sharply the fit rises 8 deg away (same shift): a view that cannot tell the angle has a flat cost
        // (each with its own best shift: a rotation that a shift can imitate does not count)
        let mut c_lo = eval(self, tilt - 8.0, Some(best_s)).0;
        let mut s_lo = best_s;
        shift_search(self, tilt - 8.0, &mut s_lo, &mut c_lo, 1.0);
        let mut c_hi = eval(self, tilt + 8.0, Some(best_s)).0;
        let mut s_hi = best_s;
        shift_search(self, tilt + 8.0, &mut s_hi, &mut c_hi, 1.0);
        // final silhouette (also for the outline / overlay)
        let (cost, _, sp, tot) = eval(self, tilt, Some(best_s));
        for k in 0..2 {
            let hl = &self.raw[k];
            let n = hl.len();
            let mm = n.min(12);
            for j in 0..mm {
                let q = hl[j * n / mm];
                let az = self.az0 - (q.0 + best_s.0) * d;
                let el = self.el0 - (q.1 + best_s.1) * d;
                let ce = el.cos();
                if let Some((u, v)) = self.cam.project_dir([ce * az.cos(), ce * az.sin(), el.sin()]) {
                    m.outline[k][j] = [u as f32, v as f32];
                }
            }
        }
        m.tilt_deg = tilt;
        m.cost = cost;
        m.contrast = c_lo.min(c_hi) - cost;
        m.visible = if tot > 1e-9 { sp / tot } else { 0.0 };
        m.shift_deg = [(best_s.0 * d).to_degrees() as f32, (best_s.1 * d).to_degrees() as f32];
        m.reason = if m.visible < cfg.min_visible && n_ours < cfg.min_ours {
            R_OUT_OF_VIEW
        } else if n_ours < cfg.min_ours {
            R_FEW_PIXELS
        } else if m.visible < cfg.min_visible {
            R_OUT_OF_VIEW
        } else if cost > cfg.max_cost {
            R_POOR_FIT
        } else if m.contrast < cfg.min_contrast {
            R_AMBIGUOUS
        } else {
            R_OK
        };
        m.valid = m.reason == R_OK;
        m.us = t0.elapsed().as_secs_f32() * 1e6;
        m.prof[2] = t_fit.elapsed().as_secs_f32() * 1e6;
        m
    }

    /// The observed classes of the last frame (for debugging): grid size, step (rad), window origin (az0, el0), classes.
    pub fn debug_obs(&self) -> (usize, usize, f64, f64, f64, &[u8], &[f32]) {
        (self.gw, self.gh, self.d, self.az0, self.el0, &self.obs, &self.pred)
    }
}

// ------------------------------------------------------------------------------------------------ the filter
#[derive(Clone, Debug)]
pub struct FilterConfig {
    /// a frame votes for a side when |angle| >= this (deg); `side_frames` votes in a row (valid frames, any camera) confirm it
    pub side_deg: f64,
    pub side_frames: u32,
    /// swing-rate rule: |rate| toward the other side >= rate_dps on `rate_frames` estimates in a row, the rocker already
    /// `rate_off_stop_deg` off its stop -> a TIP before the crossing is confirmed (0 frames = rule off)
    pub rate_dps: f64,
    pub rate_frames: u32,
    pub rate_off_stop_deg: f64,
    /// least-squares rate over the valid angles of the last `rate_win_s`
    pub rate_win_s: f64,
    /// a rate-rule TIP whose crossing is not confirmed within this time is not undone (counted as a false TIP in `false_tips`)
    pub pending_s: f64,
}

impl Default for FilterConfig {
    fn default() -> FilterConfig {
        FilterConfig { side_deg: 10.0, side_frames: 2, rate_dps: 60.0, rate_frames: 0, rate_off_stop_deg: 8.0, rate_win_s: 0.15, pending_s: 1.0 }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct FilterState {
    /// time (frame clock, s) of the newest frame / the newest valid angle
    pub t: f64,
    pub t_valid: f64,
    pub tilt_deg: f64,
    pub rate_dps: f64,
    pub rate_ok: bool,
    /// confirmed side: -1 / +1 (sign of the angle), 0 unknown
    pub side: i8,
    pub tips: u32,
    pub t_tip: f64,
    pub false_tips: u32,
}

impl Default for FilterState {
    fn default() -> FilterState {
        FilterState { t: f64::NAN, t_valid: f64::NAN, tilt_deg: f64::NAN, rate_dps: f64::NAN, rate_ok: false, side: 0, tips: 0, t_tip: f64::NAN, false_tips: 0 }
    }
}

/// Fuses the per-frame angles of both cameras (by frame time) into the swing rate and TIP events.
///
/// TIP rule (default): the rocker is bistable and a TIP swings it from one stop (+-30) to the other, so a TIP = the
/// confirmed side flips: `side_frames` (2) valid frames in a row at |angle| >= `side_deg` (10) on the other side. Bumps and
/// ball hits move it a few degrees and cannot flip it. Optional rate rule (`rate_frames` > 0): an earlier TIP when the
/// least-squares rate toward the other side passes `rate_dps`. Blind spells do not count anything; when the view comes back
/// on the other side, the flip is counted then (the TIPs in between are unknown: an odd number, counted as one).
pub struct GoalFilter {
    pub cfg: FilterConfig,
    pub st: FilterState,
    buf: Vec<(f64, f64)>,
    vote_side: i8,
    votes: u32,
    rate_hits: u32,
    pending: Option<(i8, f64)>,
}

impl GoalFilter {
    pub fn new(cfg: FilterConfig) -> GoalFilter {
        GoalFilter { cfg, st: FilterState::default(), buf: Vec::new(), vote_side: 0, votes: 0, rate_hits: 0, pending: None }
    }

    /// Start of a match: the rocker's known start side (-1 / +1, 0 = unknown); clears the count.
    pub fn reset(&mut self, side: i8) {
        let cfg = self.cfg.clone();
        *self = GoalFilter::new(cfg);
        self.st.side = side.signum();
    }

    /// One frame at time `t` (s): `tilt` = Some(angle deg) when the frame measured it. Returns true on a TIP.
    pub fn push(&mut self, t: f64, tilt: Option<f64>) -> bool {
        if !(self.st.t >= t) {
            self.st.t = t;
        }
        let a = match tilt {
            Some(a) if a.is_finite() => a,
            _ => return false,
        };
        // keep the last second, time-ordered (two cameras may arrive slightly out of order)
        let pos = self.buf.partition_point(|q| q.0 <= t);
        self.buf.insert(pos, (t, a));
        let newest = self.buf.last().map(|q| q.0).unwrap_or(t);
        self.buf.retain(|q| q.0 >= newest - 1.0);
        if self.st.t_valid.is_finite() && t < self.st.t_valid - 0.25 {
            return false; // a late frame: kept for the rate only
        }
        if !(self.st.t_valid > t) {
            self.st.t_valid = t;
            self.st.tilt_deg = a;
        }
        // rate: least squares over the window
        let t1 = self.st.t_valid;
        let win: Vec<(f64, f64)> = self.buf.iter().copied().filter(|q| q.0 >= t1 - self.cfg.rate_win_s - 1e-9).collect();
        self.st.rate_ok = false;
        if win.len() >= 3 && win[win.len() - 1].0 - win[0].0 >= 0.5 * self.cfg.rate_win_s {
            let n = win.len() as f64;
            let mt = win.iter().map(|q| q.0).sum::<f64>() / n;
            let ma = win.iter().map(|q| q.1).sum::<f64>() / n;
            let sxx: f64 = win.iter().map(|q| (q.0 - mt) * (q.0 - mt)).sum();
            let sxy: f64 = win.iter().map(|q| (q.0 - mt) * (q.1 - ma)).sum();
            if sxx > 1e-9 {
                self.st.rate_dps = sxy / sxx;
                self.st.rate_ok = true;
            }
        }
        if !self.st.rate_ok {
            self.st.rate_dps = f64::NAN;
        }
        let mut tip = false;
        // side votes
        let v: i8 = if a >= self.cfg.side_deg {
            1
        } else if a <= -self.cfg.side_deg {
            -1
        } else {
            0
        };
        if v != 0 {
            if v == self.vote_side {
                self.votes += 1;
            } else {
                self.vote_side = v;
                self.votes = 1;
            }
            if self.votes >= self.cfg.side_frames && v != self.st.side {
                let old = self.st.side;
                self.st.side = v;
                self.rate_hits = 0;
                match self.pending {
                    Some((s, _)) if s == v => {
                        self.pending = None; // already counted by the rate rule
                    }
                    _ => {
                        self.pending = None;
                        if old != 0 {
                            self.st.tips += 1;
                            self.st.t_tip = t;
                            tip = true;
                        }
                    }
                }
            }
        }
        // pending rate-rule TIP that never crossed
        if let Some((s, tp)) = self.pending {
            if t - tp > self.cfg.pending_s && self.st.side != s {
                self.pending = None;
                self.st.false_tips += 1;
            }
        }
        // optional rate rule
        if self.cfg.rate_frames > 0 && self.st.side != 0 && self.pending.is_none() && !tip {
            let s = self.st.side as f64;
            let off = HIVE_STOP_DEG - a * s;
            if self.st.rate_ok && -self.st.rate_dps * s >= self.cfg.rate_dps && off >= self.cfg.rate_off_stop_deg {
                self.rate_hits += 1;
                if self.rate_hits >= self.cfg.rate_frames {
                    self.rate_hits = 0;
                    self.pending = Some((-self.st.side, t));
                    self.st.tips += 1;
                    self.st.t_tip = t;
                    tip = true;
                }
            } else {
                self.rate_hits = 0;
            }
        }
        tip
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rocker_cells_turn_about_the_pivot_and_mirror_between_stops() {
        // red at its start (-30): audience CELL (y < 0) up
        let r0 = rocker_cells(0, -30.0);
        assert!(r0[0][3][2] > 60.0 && r0[0][3][1] < 0.0);
        // at +30 the whole rocker is the y-mirror of the start state (the CELLs swap places)
        let r1 = rocker_cells(0, 30.0);
        for i in 0..10 {
            let a = r0[0][i];
            let b = r1[1][i];
            assert!((a[0] - b[0]).abs() < 1e-6 && (a[1] + b[1]).abs() < 0.05 && (a[2] - b[2]).abs() < 0.05, "{:?} {:?}", a, b);
        }
        // blue start (+30) = red start turned 180 deg about z: scoring CELL (y > 0) up
        let b0 = rocker_cells(1, 30.0);
        assert!(b0[0][3][1] > 0.0 && b0[0][3][2] > 60.0);
    }

    #[test]
    fn tag_clusters_lie_on_the_cell_bottom_faces_at_any_angle() {
        for ang in [-30.0, -10.0, 12.0, 30.0] {
            let tg = tags_at([ang, -ang]);
            for h in 0..2 {
                let cells = rocker_cells(h, if h == 0 { ang } else { -ang });
                for c in 0..2 {
                    let cl = [[0usize, 1], [3, 2]][h][c];
                    let cc = mul(add(tg[cl * 4].c, tg[cl * 4 + 3].c), 0.5);
                    let pl = prism_planes(&cells[c]);
                    // the bottom face (0, 1, 6, 5) plane contains the cluster centre
                    let (n, off) = pl[2];
                    assert!((dot(n, cc) - off).abs() < 0.15, "angle {} hive {} cell {}: {}", ang, h, c, dot(n, cc) - off);
                    assert!(dot(n, tg[cl * 4].n) > 0.999);
                }
            }
        }
    }

    #[test]
    fn tipped_tags_keep_their_cell() {
        // tag 34 (red audience CELL, y < 0) stays on the audience side when the red rocker tips
        let t = tags([true, false]);
        let t34 = t.iter().find(|q| q.id == 34).unwrap();
        assert!(t34.c[1] < 0.0 && t34.c[2] < 40.0);
        let t30 = t.iter().find(|q| q.id == 30).unwrap();
        assert!(t30.c[1] > 0.0 && t30.c[2] > 45.0);
    }

    /// The detector on simulated frames (sim.rs renderer, JPEG round trip): the BACK camera facing the red HIVE from the
    /// red side, a 1.5 in / 1 deg odometry error; and a pose where the camera looks away.
    #[cfg(not(target_os = "android"))]
    #[test]
    fn detector_measures_the_rendered_rocker_angle() {
        use crate::mountdata::MOUNTS;
        use crate::sim::{jpeg_roundtrip, Renderer, Scene};
        let rend = Renderer::new();
        let lens = Lens::new(1280, 960);
        let m = &MOUNTS[0];
        let cam = Cam::new(m.name, lens, m.pos_mm, m.yaw_deg, m.pitch_down_deg, m.roll_deg);
        let mut det = GoalDetector::new(&cam, m.selfmask);
        let cfg = GoalConfig::default();
        for (ang, th) in [(-30.0, 17.0), (12.0, 17.0), (30.0, 60.0)] {
            let own = Pose { x: if th > 30.0 { -35.0 } else { -50.0 }, y: if th > 30.0 { -55.0 } else { -40.0 }, th: f64::to_radians(th) };
            let sc = Scene { tipped: [false; 2], hive_deg: [ang, 30.0], balls: vec![], bots: vec![], gain: 1.0, seed: 3 };
            let img = rend.render(&cam, own, m.selfmask, &sc);
            let (_j, px) = jpeg_roundtrip(&img, 1280, 960, 80);
            let prior = Pose { x: own.x + 1.5, y: own.y - 1.0, th: own.th + 1f64.to_radians() };
            let r = det.measure::<3>(&px, 1280 * 3, prior, 2.5, &cfg);
            assert!(r.valid && (r.tilt_deg - ang).abs() < 3.0, "angle {}: {:?}", ang, (r.valid, r.tilt_deg, r.reason, r.cost, r.contrast));
        }
        // turned away: out of view, nothing read
        let own = Pose { x: -50.0, y: -40.0, th: f64::to_radians(197.0) };
        let sc = Scene { tipped: [false; 2], hive_deg: [-30.0, 30.0], balls: vec![], bots: vec![], gain: 1.0, seed: 3 };
        let img = rend.render(&cam, own, m.selfmask, &sc);
        let r = det.measure::<3>(&img, 1280 * 3, own, 2.5, &cfg);
        assert!(!r.valid && r.reason == R_OUT_OF_VIEW);
    }

    #[test]
    fn filter_counts_side_flips_not_bumps() {
        let mut f = GoalFilter::new(FilterConfig::default());
        f.reset(-1);
        let mut t = 0.0;
        let mut tips = 0;
        // bumps at the stop, a blind spell
        for k in 0..60 {
            let a = -30.0 + 4.0 * ((k as f64) * 0.7).sin().abs();
            tips += f.push(t, if k % 7 == 3 { None } else { Some(a) }) as u32;
            t += 1.0 / 15.0;
        }
        assert_eq!(tips, 0);
        // a TIP: -30 -> +30 in 0.65 s
        for k in 0..30 {
            let s = (k as f64 / 10.0).min(1.0);
            let a = -30.0 + 60.0 * (0.5 - 0.5 * (std::f64::consts::PI * s).cos());
            tips += f.push(t, Some(a)) as u32;
            t += 1.0 / 15.0;
        }
        assert_eq!(tips, 1);
        assert_eq!(f.st.side, 1);
        // blind through the next TIP, seen again on the other side: counted once
        for _ in 0..20 {
            tips += f.push(t, None) as u32;
            t += 1.0 / 15.0;
        }
        for _ in 0..3 {
            tips += f.push(t, Some(-29.0)) as u32;
            t += 1.0 / 15.0;
        }
        assert_eq!(tips, 2);
    }

    #[test]
    fn rate_rule_fires_early_and_is_not_double_counted() {
        let mut f = GoalFilter::new(FilterConfig { rate_frames: 2, ..FilterConfig::default() });
        f.reset(-1);
        let mut t = 0.0;
        let mut first = None;
        let mut tips = 0;
        for k in 0..40 {
            let s = ((k as f64 - 5.0) / 20.0).clamp(0.0, 1.0);
            let a = -30.0 + 60.0 * (0.5 - 0.5 * (std::f64::consts::PI * s).cos());
            if f.push(t, Some(a)) {
                tips += 1;
                if first.is_none() {
                    first = Some(a);
                }
            }
            t += 1.0 / 30.0;
        }
        assert_eq!(tips, 1);
        assert!(first.unwrap() < -10.0, "rate rule should fire before the crossing: {:?}", first);
    }
}
