//! One frame: field-aware pruning -> a single gather into the az/el grid -> ball detection (colour mask + components) ->
//! robot detection (floor segmentation that treats the ball mask as floor, so the ball work is reused) -> AprilTags.

use crate::geom::*;
use crate::plan::*;
use std::sync::Arc;
use std::time::Instant;

#[derive(Clone)]
pub struct Config {
    pub max_range_in: f64,
    pub wall_margin_in: f64,
    pub above_far_rows: usize,
    pub ball_min_area: f32,
    pub ball_hole: f32,
    pub robot_min_width_in: f64,
    pub robot_max_width_in: f64,
    pub robot_min_height_in: f64,
    /// pose uncertainty (1 sigma, inches): grows the known-element masks. The caller updates it from the last fix.
    pub pose_sigma_in: f64,
    /// ball colour window, OpenCV HSV (H 0-179, S / V 0-255); S and V are minimums
    pub ball_h_lo: i32,
    pub ball_h_hi: i32,
    pub ball_s_min: i32,
    pub ball_v_min: i32,
    /// lighting-adaptive ball gates (see fetch): V threshold relative to the local background, capped by ball_v_min; dark-hue and
    /// bright-saturation relaxation. ball_v_floor = the lowest V that still counts (sensor noise below it).
    pub ball_adaptive: bool,
    pub ball_v_floor: i32,
    /// size / fill gates of a ball component: found area over the area the lens model expects (perforated balls and an assumed
    /// lens both make it small), and found area over its bounding box
    pub ball_nest_min: f32,
    pub ball_fill_min: f32,
    /// V gate = this percent of the local background V (capped by ball_v_min); in a region darker than ball_dark_bg the hue window
    /// opens down to 0 (a camera's dark-level crush turns yellow into red); gap_frac = hole / shading gap bridged when linking runs
    pub ball_v_ratio_pct: i32,
    pub ball_dark_bg: i32,
    pub ball_gap_frac: f32,
    /// join fragments of one ball (lit / shaded sides) into one component
    pub ball_merge: bool,
    /// no pose prior (nothing knows where the robot is): no wall pruning, no field filters
    pub no_prior: bool,
    /// no odometry at all: the pose comes from the AprilTags only (global tag search)
    pub no_odom: bool,
    /// 0 AUTO (predict from the pose when it is known, otherwise / when lost search the whole picture), 1 always search the
    /// whole picture, 2 only predict from the pose
    pub tag_mode: u8,
    /// the field that exists [x0, x1, y0, y1] in inches: the full field, or a partial field with a wall along one side
    pub field: [f64; 4],
    /// benchmark switch: never back off a tag cluster that does not decode
    pub tag_no_backoff: bool,
    /// kept for the gather probe command of fvtest (unused)
    pub gather_probe: u8,
    pub floor_tol_y: i32,
    pub floor_tol_c: i32,
    pub do_balls: bool,
    pub do_robots: bool,
    pub do_tags: bool,
    /// our HIVE rocker's angle from its colour outline (goal.rs), in the vision job
    pub do_goal: bool,
    pub goal: crate::goal::GoalConfig,
}

impl Default for Config {
    fn default() -> Config {
        Config {
            max_range_in: 120.0,
            wall_margin_in: 3.5,
            above_far_rows: 4,
            ball_min_area: 5.0,
            ball_hole: 0.80,
            robot_min_width_in: 7.0,
            robot_max_width_in: 45.0,
            robot_min_height_in: 2.2,
            pose_sigma_in: 2.0,
            ball_h_lo: 14,
            ball_h_hi: 34,
            ball_s_min: 120,
            ball_v_min: 115,
            ball_adaptive: true,
            ball_v_floor: 24,
            ball_nest_min: 0.25,
            ball_fill_min: 0.30,
            ball_v_ratio_pct: 140,
            ball_dark_bg: 25,
            ball_gap_frac: 0.30,
            ball_merge: true,
            no_prior: false,
            no_odom: false,
            tag_mode: 0,
            field: [-HALF_IN, HALF_IN, -HALF_IN, HALF_IN],
            tag_no_backoff: false,
            gather_probe: 0,
            floor_tol_y: 26,
            floor_tol_c: 18,
            do_balls: true,
            do_robots: true,
            do_tags: true,
            do_goal: false,
            goal: crate::goal::GoalConfig::default(),
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct BallDet {
    pub c: f32,
    pub r: f32,
    pub u: f32,
    pub v: f32,
    pub rad_px: f32,
    pub range: f32,
    pub rx: f32,
    pub ry: f32,
    pub fx: f32,
    pub fy: f32,
    pub n_cluster: u8,
    pub area: f32,
}

#[derive(Clone, Debug, Default)]
pub struct Contact {
    pub c: f32,
    pub r: f32,
    pub az: f32,
    pub range: f32,
    pub rx: f32,
    pub ry: f32,
    pub u: f32,
    pub v: f32,
}

#[derive(Clone, Debug, Default)]
pub struct RobotDet {
    pub contacts: Vec<Contact>,
    pub bearing: f32,
    pub range: f32,
    pub width_in: f32,
    pub fx: f32,
    pub fy: f32,
    /// estimated centre in the ROBOT frame (inches)
    pub rx: f32,
    pub ry: f32,
    pub yaw: f32,
    pub alliance: i8, // +1 red plate, -1 blue plate, 0 unknown
    pub conf: f32,
    pub box_px: [[f32; 2]; 8], // 18 x 18 x 14 in box at the estimated pose, source pixels (NaN = off image)
}

/// Names of the profiler slots (microseconds per frame unless noted).
pub const PROF_NAMES: [&str; 24] = [
    "spans", "balls: seed lattice", "balls: window fetch", "balls: runs", "balls: link", "balls: components+out", "robots: coarse", "robots: HIVE hull mask",
    "robots: frame mask", "robots: floor model", "robots: classify", "robots: column scan", "robots: group+box", "tags: lattice", "tags: resample",
    "tags: threshold+components", "tags: decode", "tags: pose solve", "tags: clusters tried (n)", "tags: patch pixels (n)", "balls: runs (n)",
    "robots: contacts (n)", "image cells read (n)", "unused",
];

#[derive(Clone, Debug, Default)]
pub struct Timing {
    pub prof: [f32; 24],
    pub total_us: f32,
    pub spans_us: f32,
    pub gather_us: f32,
    pub balls_us: f32,
    pub robots_us: f32,
    pub tags_us: f32,
    pub active_cells: u32,
    pub grid_cells: u32,
}

#[derive(Clone, Debug, Default)]
pub struct FrameResult {
    /// every blob the tag search tried (debug), which tag method produced the tags (0 none, 1 predicted, 2 whole-picture search),
    /// and whether this frame's pose prior was valid (field coordinates of balls / robots are meaningful)
    pub cands: Vec<crate::tagsearch::Cand>,
    pub tag_method: u8,
    pub tag_blobs: u32,
    pub prior_valid: bool,
    pub balls: Vec<BallDet>,
    pub robots: Vec<RobotDet>,
    pub tags: Vec<crate::tags::TagDet>,
    pub pose: Option<crate::tags::PoseEst>,
    pub timing: Timing,
    /// goal (our HIVE rocker) measurement of this frame and the TIP filter after it (vision job, `do_goal`)
    pub goal: crate::goal::GoalOut,
}

const NB: usize = 6;
/// column segments of the floor model
const NSEG: usize = 3;
const CLS_NONE: u8 = 0;
const CLS_FLOOR: u8 = 1;
const CLS_NOT: u8 = 2;
const CLS_KNOWN: u8 = 3;
/// the robot detector works on a coarse lattice: one grid cell in every CS x CS
const CS: usize = 3;
/// host debugging: print every ball component and its size test
pub static BALL_DEBUG: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
/// block size (grid cells) of the local-background brightness map
const BS: usize = 12;
const CSF: f64 = CS as f64;

pub struct Pipeline {
    pub plan: Arc<Plan>,
    // lazy source access: cells are read from the image only when something asks for them
    stamp: Vec<u16>,
    frame_id: u16,
    src_ptr: *const u8,
    src_stride: usize,
    src_b: usize,
    fetched: u32,
    ball_cover: Vec<u8>,
    // local background brightness (V), one value per BS x BS block of the grid, rebuilt every frame
    bg: Vec<u8>,
    bgw: usize,
    bgh: usize,
    wins: Vec<[u32; 4]>,
    pub cfg: Config,
    // grid, 4 bytes per cell: luma, chroma, red-blue (+128), flags (bit0 ball, bit1 active)
    cells: Vec<u8>,
    top: Vec<u16>, // first active row per column
    pub prof: [f32; 24],
    rfar: Vec<f32>, // far limit of the floor per column [in]
    off: Vec<u32>,  // byte offsets of the gather blocks
    off_key: (usize, usize),
    frame_caps: Vec<Capsule>,
    // coarse lattice (CS x CS cells)
    cw: usize,
    ch: usize,
    cy: Vec<u8>,
    cc: Vec<u8>,
    crb: Vec<u8>,
    cls: Vec<u8>,
    known: Vec<u8>, // per coarse cell: elevated field element (HIVE cells)
    hive_pts: Vec<[V3; 8]>,
    pub result: FrameResult,
    // ball scratch
    runs: Vec<[u32; 3]>, // row, c0, c1
    parent: Vec<u32>,
}

#[inline]
fn find(p: &mut [u32], mut x: u32) -> u32 {
    while p[x as usize] != x {
        p[x as usize] = p[p[x as usize] as usize];
        x = p[x as usize];
    }
    x
}

impl Pipeline {
    pub fn new(cam: &Cam, selfmask: &[u8], cfg: Config) -> Pipeline {
        let plan = Plan::new(cam, selfmask, 0.45, -58.0, 35.0);
        let (gw, gh) = (plan.gw, plan.gh);
        let (cw, ch) = (gw / CS, gh / CS);
        Pipeline {
            stamp: vec![0; gw * gh],
            frame_id: 0,
            src_ptr: std::ptr::null(),
            src_stride: 0,
            src_b: 4,
            fetched: 0,
            ball_cover: vec![0; cw * ch],
            bg: vec![60; ((gw + BS - 1) / BS) * ((gh + BS - 1) / BS)],
            bgw: (gw + BS - 1) / BS,
            bgh: (gh + BS - 1) / BS,
            wins: Vec::new(),
            cells: vec![0; gw * gh * 4],
            top: vec![0; gw],
            prof: [0.0; 24],
            rfar: vec![0.0; gw],
            off: Vec::new(),
            off_key: (0, 0),
            frame_caps: hive_frame(),
            cw,
            ch,
            cy: vec![0; cw * ch],
            cc: vec![0; cw * ch],
            crb: vec![0; cw * ch],
            cls: vec![0; cw * ch],
            known: vec![0; cw * ch],
            hive_pts: hive_cell_hulls(),
            result: FrameResult::default(),
            runs: Vec::with_capacity(4096),
            parent: Vec::with_capacity(4096),
            plan: Arc::new(plan),
            cfg,
        }
    }

    pub fn cam(&self) -> &Cam {
        &self.plan.cam
    }

    /// `px`: w x h image, B = 3 (RGB) or 4 (RGBA) bytes per pixel, `stride` bytes per row. `prior`: the robot's pose
    /// estimate (odometry), used to prune the work to the field and to predict the tags.
    pub fn process<const B: usize>(&mut self, px: &[u8], stride: usize, prior: Pose, tipped: [bool; 2]) -> &FrameResult {
        let t0 = Instant::now();
        self.prof = [0.0; 24];
        let mut res = std::mem::take(&mut self.result);
        res.balls.clear();
        res.robots.clear();
        res.tags.clear();
        res.pose = None;
        let t_a = Instant::now();
        self.spans(prior);
        let spans_us = t_a.elapsed().as_secs_f32() * 1e6;
        // lazy source access: nothing is read until a stage asks for a cell
        assert!(px.len() >= stride * (self.plan.h - 1) + self.plan.w * B);
        if self.off_key != (stride, B) {
            self.off_key = (stride, B);
            let lut = &self.plan.lut;
            self.off.clear();
            self.off.extend(lut.iter().map(|&i| if i == NONE { NONE } else { ((i >> 12) as usize * stride + (i & 0xfff) as usize * B) as u32 }));
        }
        self.src_ptr = px.as_ptr();
        self.src_stride = stride;
        self.src_b = B;
        self.frame_id = self.frame_id.wrapping_add(1);
        if self.frame_id == 0 {
            self.stamp.iter_mut().for_each(|s| *s = 0);
            self.frame_id = 1;
        }
        self.fetched = 0;
        self.ball_cover.iter_mut().for_each(|v| *v = 0);
        if self.cfg.ball_adaptive {
            self.build_bg();
        }
        let t_c = Instant::now();
        if self.cfg.do_balls {
            self.balls(prior, &mut res.balls);
        }
        let balls_us = t_c.elapsed().as_secs_f32() * 1e6;
        let t_d = Instant::now();
        if self.cfg.do_robots {
            let mut tm = Instant::now();
            self.coarse();
            self.prof[6] = tm.elapsed().as_secs_f32() * 1e6;
            tm = Instant::now();
            if !self.cfg.no_prior {
                self.mark_known(prior);
            } else {
                self.known.iter_mut().for_each(|k| *k = 0);
            }
            self.prof[7] = tm.elapsed().as_secs_f32() * 1e6;
            tm = Instant::now();
            if !self.cfg.no_prior {
                self.mark_frame(prior);
            }
            self.prof[8] = tm.elapsed().as_secs_f32() * 1e6;
            self.robots(prior, &mut res.robots);
        }
        let robots_us = t_d.elapsed().as_secs_f32() * 1e6;
        // AprilTags are a separate job (system.rs): they can run on another core at the same time
        let tags_us = 0.0f32;
        let _ = tipped;
        let active = self.fetched;
        let gather_us = self.prof[1] + self.prof[2];
        let mut prof = self.prof;
        prof[0] = spans_us;
        prof[5] = (balls_us - prof[1] - prof[2] - prof[3] - prof[4]).max(0.0);
        prof[12] = (robots_us - prof[6] - prof[7] - prof[8] - prof[9] - prof[10] - prof[11]).max(0.0);
        prof[22] = active as f32;
        res.timing = Timing {
            prof,
            total_us: t0.elapsed().as_secs_f32() * 1e6,
            spans_us,
            gather_us,
            balls_us,
            robots_us,
            tags_us,
            active_cells: active as u32,
            grid_cells: (self.plan.gw * self.plan.gh) as u32,
        };
        self.result = res;
        &self.result
    }

    // ------------------------------------------------------------------ field-aware pruning
    /// First row to process in every column: the floor ends at the perimeter wall, nothing above it can be a ball or a
    /// robot's contact, so the part of the picture that is wall / venue / sky is never read.
    fn spans(&mut self, prior: Pose) {
        let p = &self.plan;
        let o = prior.to_field(p.cam.pos);
        let (st, ct) = prior.th.sin_cos();
        let fld = self.cfg.field;
        let inside = !self.cfg.no_prior && o[0] > fld[0] && o[0] < fld[1] && o[1] > fld[2] && o[1] < fld[3];
        for c in 0..p.gw {
            let (sa, ca) = (p.col_sin[c] as f64, p.col_cos[c] as f64);
            let dx = ca * ct - sa * st;
            let dy = sa * ct + ca * st;
            let mut rfar = self.cfg.max_range_in;
            if inside {
                let mut t = f64::INFINITY;
                if dx > 1e-9 {
                    t = t.min((fld[1] - o[0]) / dx);
                } else if dx < -1e-9 {
                    t = t.min((fld[0] - o[0]) / dx);
                }
                if dy > 1e-9 {
                    t = t.min((fld[3] - o[1]) / dy);
                } else if dy < -1e-9 {
                    t = t.min((fld[2] - o[1]) / dy);
                }
                rfar = rfar.min(t - self.cfg.wall_margin_in);
            }
            self.rfar[c] = rfar as f32;
            self.top[c] = if rfar <= 1.0 {
                p.gh as u16
            } else {
                let el = -(p.cam_h / rfar).atan();
                let row = p.row_of_el(el).floor() as i64 - self.cfg.above_far_rows as i64;
                row.clamp(0, p.gh as i64) as u16
            };
        }
    }

    /// Brightness (max channel) of the background in every block: the median of 3 x 3 pixel samples. Balls, tags and robot parts
    /// are a minority of a block, so the median is the floor (or the wall) there; blocks with no usable sample take the picture median.
    fn build_bg(&mut self) {
        let (gw, gh) = (self.plan.gw, self.plan.gh);
        let mut all: Vec<u8> = Vec::with_capacity(self.bg.len());
        let mut have = vec![false; self.bg.len()];
        for by in 0..self.bgh {
            for bx in 0..self.bgw {
                let mut s = [0u8; 9];
                let mut n = 0;
                for sy in 0..3 {
                    for sx in 0..3 {
                        let r = by * BS + BS * (2 * sy + 1) / 6;
                        let c = bx * BS + BS * (2 * sx + 1) / 6;
                        if r >= gh || c >= gw || (r as u16) < self.top[c] {
                            continue;
                        }
                        let ofs = self.off[r * gw + c];
                        if ofs == NONE {
                            continue;
                        }
                        // SAFETY: same offsets and bounds as fetch()
                        let v = unsafe {
                            let a = self.src_ptr.add(ofs as usize);
                            (*a).max(*a.add(1)).max(*a.add(2))
                        };
                        s[n] = v;
                        n += 1;
                    }
                }
                if n >= 3 {
                    let sl = &mut s[..n];
                    sl.sort_unstable();
                    // lower third, not the median: a ball close to the camera covers most of a block, and its own brightness would
                    // then become the 'background' it has to stand out from
                    let m = sl[n / 3];
                    self.bg[by * self.bgw + bx] = m;
                    have[by * self.bgw + bx] = true;
                    all.push(m);
                }
            }
        }
        let g = if all.is_empty() {
            60
        } else {
            all.sort_unstable();
            all[all.len() / 2]
        };
        for (i, h) in have.iter().enumerate() {
            if !h {
                self.bg[i] = g;
            }
        }
    }

    // ------------------------------------------------------------------ gather + colour classes
    /// Read one grid cell from the source image on demand (2 x 2 pixel average), at most once per frame.
    #[inline]
    fn fetch(&mut self, r: usize, c: usize) -> bool {
        let idx = r * self.plan.gw + c;
        let o = idx * 4;
        if self.stamp[idx] == self.frame_id {
            return self.cells[o + 3] & 2 != 0;
        }
        self.stamp[idx] = self.frame_id;
        let ofs = self.off[idx];
        if ofs == NONE || (r as u16) < self.top[c] {
            self.cells[o + 3] = 0;
            return false;
        }
        let bpp = self.src_b;
        // SAFETY: every offset was built from a lut entry with x + 1 < w and y + 1 < h, and process() asserted that the
        // buffer covers (h - 1) rows of stride plus w pixels.
        let (r4, g4, b4) = unsafe {
            let a = self.src_ptr.add(ofs as usize);
            let b = a.add(self.src_stride);
            if bpp == 4 {
                let (ra, rb) = (std::ptr::read_unaligned(a as *const u64), std::ptr::read_unaligned(b as *const u64));
                let s = |v: u64, sh: u32| ((v >> sh) & 0xff) as u32;
                (s(ra, 0) + s(ra, 32) + s(rb, 0) + s(rb, 32), s(ra, 8) + s(ra, 40) + s(rb, 8) + s(rb, 40), s(ra, 16) + s(ra, 48) + s(rb, 16) + s(rb, 48))
            } else {
                let g = |p: *const u8, k: usize| *p.add(k) as u32;
                (g(a, 0) + g(a, 3) + g(b, 0) + g(b, 3), g(a, 1) + g(a, 4) + g(b, 1) + g(b, 4), g(a, 2) + g(a, 5) + g(b, 2) + g(b, 5))
            }
        };
        let (rr, gg, bb) = ((r4 >> 2) as i32, (g4 >> 2) as i32, (b4 >> 2) as i32);
        // HSV window (OpenCV scale). S and V gate first so the hue division only runs for candidate cells.
        let mx = rr.max(gg).max(bb);
        let dlt = mx - rr.min(gg).min(bb);
        // Lighting-adaptive gates (cfg.ball_adaptive): the brightness a ball must reach is relative to the LOCAL background (the
        // median of the block this cell is in), so a dim corner, a dark room and a beam of light each use their own threshold;
        // ball_v_min is the cap. In the dark the hue of a yellow ball slides toward red, so the low edge of the window opens;
        // in a very bright spot the saturation of everything drops, so its minimum relaxes.
        let (v_gate, s_min, h_lo) = if self.cfg.ball_adaptive {
            let bg = self.bg[(r / BS).min(self.bgh - 1) * self.bgw + (c / BS).min(self.bgw - 1)] as i32;
            let cap = self.cfg.ball_v_min.max(self.cfg.ball_v_floor);
            let vg = (bg * self.cfg.ball_v_ratio_pct / 100).max(self.cfg.ball_v_floor).min(cap);
            let sm = if mx >= 200 { self.cfg.ball_s_min * 65 / 100 } else { self.cfg.ball_s_min };
            let hl = if self.cfg.ball_h_lo <= self.cfg.ball_h_hi {
                if bg < self.cfg.ball_dark_bg && mx < 100 {
                    0
                } else if mx < 70 {
                    (self.cfg.ball_h_lo - 8).max(0)
                } else {
                    self.cfg.ball_h_lo
                }
            } else {
                self.cfg.ball_h_lo
            };
            (vg, sm, hl)
        } else {
            (self.cfg.ball_v_min, self.cfg.ball_s_min, self.cfg.ball_h_lo)
        };
        let ball = (mx >= v_gate && dlt > 0 && dlt * 255 >= s_min * mx && {
            let mut h = if mx == rr {
                30 * (gg - bb) / dlt
            } else if mx == gg {
                60 + 30 * (bb - rr) / dlt
            } else {
                120 + 30 * (rr - gg) / dlt
            };
            if h < 0 {
                h += 180;
            }
            if h_lo <= self.cfg.ball_h_hi {
                h >= h_lo && h <= self.cfg.ball_h_hi
            } else {
                h >= h_lo || h <= self.cfg.ball_h_hi
            }
        }) as u8;
        self.cells[o] = rr as u8;
        self.cells[o + 1] = gg as u8;
        self.cells[o + 2] = bb as u8;
        self.cells[o + 3] = 2 | ball;
        self.fetched += 1;
        true
    }

    // ------------------------------------------------------------------ balls
    /// Coarse-to-fine: a ball of a known size at a known row is found by looking at only one cell in about every
    /// 0.9 ball radii (a lattice whose spacing follows the expected ball size of the row), and only around a yellow hit
    /// is the area read at full resolution and searched properly.
    fn balls(&mut self, prior: Pose, out: &mut Vec<BallDet>) {
        let plan = self.plan.clone();
        let p = &*plan;
        let (gw, gh) = (p.gw, p.gh);
        let tm = Instant::now();
        self.wins.clear();
        let mut r = 0usize;
        let mut seeds = 0u32;
        while r < gh {
            let (re, ra) = (p.ball_rad_el[r], p.ball_rad_az[r]);
            if re <= 0.0 {
                r += 4;
                continue;
            }
            let step_r = ((re * 0.9) as usize).max(1);
            let step_c = ((ra * 0.9) as usize).max(1);
            let (lo, hi) = (p.row_lo[r] as usize, p.row_hi[r] as usize);
            // stagger alternate lattice rows so thin features cannot hide between samples
            let mut c = lo + if (r / step_r) % 2 == 1 { step_c / 2 } else { 0 };
            while c <= hi && c < gw {
                if r >= self.top[c] as usize && self.fetch(r, c) && self.cells[(r * gw + c) * 4 + 3] & 1 != 0 && seeds < 600 {
                    seeds += 1;
                    let (hr, hc) = ((2.0 * re).ceil() as usize + 2, (2.0 * ra).ceil() as usize + 2);
                    self.wins.push([r.saturating_sub(hr) as u32, (r + hr).min(gh - 1) as u32, c.saturating_sub(hc) as u32, (c + hc).min(gw - 1) as u32]);
                }
                c += step_c;
            }
            r += step_r;
        }
        self.prof[1] = tm.elapsed().as_secs_f32() * 1e6;
        if self.wins.is_empty() {
            return;
        }
        // merge overlapping windows
        let mut merged = true;
        while merged {
            merged = false;
            let mut i = 0;
            while i < self.wins.len() {
                let mut j = i + 1;
                while j < self.wins.len() {
                    let (a, b) = (self.wins[i], self.wins[j]);
                    if a[0] <= b[1] && b[0] <= a[1] && a[2] <= b[3] && b[2] <= a[3] {
                        self.wins[i] = [a[0].min(b[0]), a[1].max(b[1]), a[2].min(b[2]), a[3].max(b[3])];
                        self.wins.swap_remove(j);
                        merged = true;
                    } else {
                        j += 1;
                    }
                }
                i += 1;
            }
        }
        let tm = Instant::now();
        let wins = std::mem::take(&mut self.wins);
        for w in &wins {
            let (r0, r1, c0, c1) = (w[0] as usize, w[1] as usize, w[2] as usize, w[3] as usize);
            for r in r0..=r1 {
                for c in c0..=c1 {
                    self.fetch(r, c);
                }
            }
        }
        self.prof[2] = tm.elapsed().as_secs_f32() * 1e6;
        for w in &wins {
            self.ball_window(w[0] as usize, w[1] as usize, w[2] as usize, w[3] as usize, prior, out);
        }
        self.wins = wins;
        // the robot detector treats ball cells as floor: mark where the balls are
        let (cw, ch) = (self.cw, self.ch);
        for b in out.iter() {
            let ri = (b.r as usize).min(gh - 1);
            let (ra, re) = (p.ball_rad_az[ri] * 1.5 + 1.0, p.ball_rad_el[ri] * 1.5 + 1.0);
            let (j0, j1) = (((b.r - re) / CS as f32).floor().max(0.0) as usize, (((b.r + re) / CS as f32) as usize).min(ch - 1));
            let (i0, i1) = (((b.c - ra) / CS as f32).floor().max(0.0) as usize, (((b.c + ra) / CS as f32) as usize).min(cw - 1));
            for j in j0..=j1 {
                for i in i0..=i1 {
                    self.ball_cover[j * cw + i] = 1;
                }
            }
        }
    }

    /// Components of the ball mask inside one window of the grid (all its cells have been fetched).
    fn ball_window(&mut self, r0: usize, r1: usize, c0w: usize, c1w: usize, prior: Pose, out: &mut Vec<BallDet>) {
        let plan = self.plan.clone();
        let p = &*plan;
        let gw = p.gw;
        self.runs.clear();
        let tm = Instant::now();
        // run extraction
        let mut row_start = vec![0usize; r1 - r0 + 2];
        for r in r0..=r1 {
            row_start[r - r0] = self.runs.len();
            let (lo, hi) = ((p.row_lo[r] as usize).max(c0w), (p.row_hi[r] as usize).min(c1w));
            if lo > hi {
                continue;
            }
            let base = r * gw;
            let mut c = lo;
            while c <= hi {
                if self.cells[(base + c) * 4 + 3] & 3 == 3 {
                    let c0 = c;
                    while c <= hi && self.cells[(base + c) * 4 + 3] & 3 == 3 {
                        c += 1;
                    }
                    self.runs.push([r as u32, c0 as u32, (c - 1) as u32]);
                } else {
                    c += 1;
                }
            }
        }
        row_start[r1 - r0 + 1] = self.runs.len();
        self.prof[3] += tm.elapsed().as_secs_f32() * 1e6;
        let tm = Instant::now();
        let n = self.runs.len();
        self.prof[20] += n as f32;
        if n == 0 {
            return;
        }
        self.parent.clear();
        self.parent.extend(0..n as u32);
        // link runs on adjacent rows (8-connectivity) and across a hole of up to `gap` cells / rows (holes in the ball)
        for i in 0..n {
            let [r, c0, c1] = self.runs[i];
            let gap = ((p.ball_rad_az[(r as usize).min(p.gh - 1)] * self.cfg.ball_gap_frac) as u32).clamp(1, 8);
            for back in 1..=gap.min(r - r0 as u32) {
                let rr = (r - back) as usize - r0;
                for j in row_start[rr]..row_start[rr + 1] {
                    let [_, d0, d1] = self.runs[j];
                    if d0 <= c1 + gap && d1 + gap >= c0 {
                        let (a, b) = (find(&mut self.parent, i as u32), find(&mut self.parent, j as u32));
                        if a != b {
                            self.parent[a as usize] = b;
                        }
                    }
                }
            }
        }
        self.prof[4] += tm.elapsed().as_secs_f32() * 1e6;
        // accumulate components
        #[derive(Clone, Copy, Default)]
        struct Comp {
            area: f32,
            sc: f64,
            sr: f64,
            c0: u32,
            c1: u32,
            r0: u32,
            r1: u32,
            used: bool,
        }
        let mut comps: Vec<Comp> = Vec::new();
        let mut roots: Vec<usize> = Vec::new();
        for pass in 0..2 {
            comps = vec![Comp::default(); n];
            roots = Vec::new();
            for i in 0..n {
                let rt = find(&mut self.parent, i as u32) as usize;
                let [r, c0, c1] = self.runs[i];
                let cm = &mut comps[rt];
                if !cm.used {
                    *cm = Comp { area: 0.0, sc: 0.0, sr: 0.0, c0: c0, c1: c1, r0: r, r1: r, used: true };
                    roots.push(rt);
                }
                let len = (c1 - c0 + 1) as f32;
                cm.area += len;
                cm.sc += len as f64 * 0.5 * (c0 + c1) as f64;
                cm.sr += len as f64 * r as f64;
                cm.c0 = cm.c0.min(c0);
                cm.c1 = cm.c1.max(c1);
                cm.r0 = cm.r0.min(r);
                cm.r1 = cm.r1.max(r);
            }
            if pass == 1 || !self.cfg.ball_merge || roots.len() < 2 {
                break;
            }
            // fragments of ONE ball (its lit side and its shaded side pass the gates separately, the holes split it further): join
            // components whose centres are within a ball radius or so and whose union is still no bigger than a ball
            let mut merged_any = false;
            for a in 0..roots.len() {
                for b in (a + 1)..roots.len() {
                    let (ca, cb) = (comps[roots[a]], comps[roots[b]]);
                    if find(&mut self.parent, roots[a] as u32) == find(&mut self.parent, roots[b] as u32) {
                        continue;
                    }
                    let (ra_, rb_) = ((ca.r0 + ca.r1) / 2, (cb.r0 + cb.r1) / 2);
                    let (ra, re) = (p.ball_rad_az[(ra_ as usize).min(p.gh - 1)], p.ball_rad_el[(ra_ as usize).min(p.gh - 1)]);
                    let _ = rb_;
                    if re <= 0.0 || ca.area < 4.0 || cb.area < 4.0 {
                        continue;
                    }
                    let (u0, u1) = (ca.c0.min(cb.c0) as f32, ca.c1.max(cb.c1) as f32);
                    let (v0, v1) = (ca.r0.min(cb.r0) as f32, ca.r1.max(cb.r1) as f32);
                    if u1 - u0 + 1.0 <= 2.5 * ra && v1 - v0 + 1.0 <= 2.5 * re {
                        let (x, y) = (find(&mut self.parent, roots[a] as u32), find(&mut self.parent, roots[b] as u32));
                        self.parent[x as usize] = y;
                        merged_any = true;
                    }
                }
            }
            if !merged_any {
                break;
            }
        }
        let cam = &p.cam;
        let o_f = prior.to_field(cam.pos);
        let _ = o_f;
        for &rt in &roots {
            let cm = comps[rt];
            if cm.area < self.cfg.ball_min_area {
                continue;
            }
            let cc = cm.sc / cm.area as f64 + 0.5;
            let rr = cm.sr / cm.area as f64 + 0.5;
            let ri = (rr as usize).min(p.gh - 1);
            let (ra, re) = (p.ball_rad_az[ri], p.ball_rad_el[ri]);
            if re <= 0.0 {
                continue;
            }
            let exp_area = std::f32::consts::PI * ra * re * self.cfg.ball_hole;
            let nest = cm.area / exp_area;
            let bw = (cm.c1 - cm.c0 + 1) as f32;
            let bh = (cm.r1 - cm.r0 + 1) as f32;
            if BALL_DEBUG.load(std::sync::atomic::Ordering::Relaxed) {
                let el = p.el_of_row(rr - 0.5);
                let az = p.az_of_col(cc - 0.5);
                let uv = p.cam.project_dir([el.cos() * az.cos(), el.cos() * az.sin(), el.sin()]).unwrap_or((-1.0, -1.0));
                eprintln!("  comp at px ({:.0},{:.0}) area {} exp {:.0} nest {:.2} fill {:.2} bw {} bh {} (exp rad az {:.1} el {:.1}) el {:.3}", uv.0, uv.1, cm.area, exp_area, nest, cm.area / (bw * bh), bw, bh, ra, re, el);
            }
            if nest < self.cfg.ball_nest_min || nest > 7.5 {
                continue;
            }
            if cm.area / (bw * bh) < self.cfg.ball_fill_min || bw > 7.5 * 2.0 * ra || bh > 7.5 * 2.0 * re {
                continue;
            }
            let k = nest.round().max(1.0) as usize;
            // cluster: split along the principal axis by k-means over the runs
            let mut pts: Vec<(f64, f64)> = Vec::new();
            if k > 1 {
                for i in 0..n {
                    if find(&mut self.parent, i as u32) as usize == rt {
                        let [r, c0, c1] = self.runs[i];
                        let mut c = c0;
                        while c <= c1 {
                            pts.push((c as f64 + 0.5, r as f64 + 0.5));
                            c += 2;
                        }
                    }
                }
            }
            let centres: Vec<(f64, f64, f32)> = if k <= 1 {
                vec![(cc, rr, cm.area)]
            } else {
                kmeans(&pts, k, (cm.c0 as f64, cm.c1 as f64), (cm.r0 as f64, cm.r1 as f64), cm.area)
            };
            for (c, r, area) in centres {
                if let Some(b) = self.ball_from_grid(c, r, area, prior, k as u8) {
                    out.push(b);
                }
            }
        }
    }

    fn ball_from_grid(&self, c: f64, r: f64, area: f32, prior: Pose, ncl: u8) -> Option<BallDet> {
        let p = &self.plan;
        let el = p.el_of_row(r - 0.5);
        if el > -0.01 {
            return None;
        }
        let range = ((p.cam_h - BALL_R) / (-el).tan()).min(500.0);
        if range > self.cfg.max_range_in + 20.0 {
            return None;
        }
        let az = p.az_of_col(c - 0.5);
        let (rx, ry) = (p.cam.pos[0] + range * az.cos(), p.cam.pos[1] + range * az.sin());
        let f = prior.to_field([rx, ry, BALL_R]);
        let fld = self.cfg.field;
        if !self.cfg.no_prior && (f[0] < fld[0] - 3.0 || f[0] > fld[1] + 3.0 || f[1] < fld[2] - 3.0 || f[1] > fld[3] + 3.0) {
            return None;
        }
        let dir = [el.cos() * az.cos(), el.cos() * az.sin(), el.sin()];
        let (u, v) = p.cam.project_dir(dir)?;
        let dist = (p.cam_h - BALL_R) / (-el).sin();
        let rad = p.cam.lens.f * (BALL_R / dist).asin();
        Some(BallDet { c: c as f32, r: r as f32, u: u as f32, v: v as f32, rad_px: rad as f32, range: range as f32, rx: rx as f32, ry: ry as f32, fx: f[0] as f32, fy: f[1] as f32, n_cluster: ncl, area })
    }

    // ------------------------------------------------------------------ robots
    /// The robot detector's working lattice: one cell in every CS x CS (each cell is already a 2 x 2 pixel average), plus
    /// the ball detector's results (cells covered by a ball count as floor-with-a-ball).
    fn coarse(&mut self) {
        let (gw, cw, ch) = (self.plan.gw, self.cw, self.ch);
        for j in 0..ch {
            for i in 0..cw {
                let (r, c) = (CS * j + CS / 2, CS * i + CS / 2);
                let o = j * cw + i;
                if !self.fetch(r, c) {
                    self.cls[o] = CLS_NONE;
                    continue;
                }
                let a = (r * gw + c) * 4;
                let (rr, gg, bb) = (self.cells[a] as i32, self.cells[a + 1] as i32, self.cells[a + 2] as i32);
                self.cy[o] = ((77 * rr + 150 * gg + 29 * bb) >> 8) as u8;
                self.cc[o] = (rr.max(gg).max(bb) - rr.min(gg).min(bb)) as u8;
                self.crb[o] = (rr - bb + 128).clamp(0, 255) as u8;
                let ball = self.cells[a + 3] & 1 != 0 || self.ball_cover[o] != 0;
                self.cls[o] = if ball { 16 } else { 0 } | 4; // provisional: 4 = active, 16 = ball
            }
        }
    }

    fn mark_known(&mut self, prior: Pose) {
        for v in self.known.iter_mut() {
            *v = 0;
        }
        // HIVE cells hover above the floor: a floor-based contact below them would be a phantom robot. Project the hull
        // of each cell (both rocker states) and mark it known, grown by the pose uncertainty.
        let p = &self.plan;
        let o = prior.to_field(p.cam.pos);
        let _ = o;
        for hull in &self.hive_pts {
            let mut pts: Vec<(f64, f64)> = Vec::with_capacity(8);
            let mut ok = true;
            for q in hull {
                let rb = prior.to_robot(*q);
                let d = sub(rb, p.cam.pos);
                let hd = d[0].hypot(d[1]);
                if hd < 1.0 {
                    ok = false;
                    break;
                }
                let az = d[1].atan2(d[0]);
                let el = d[2].atan2(hd);
                pts.push((p.col_of_az(az) / CSF, p.row_of_el(el) / CSF));
            }
            if !ok {
                continue;
            }
            // bounding polygon = convex hull
            let hullp = convex_hull(&mut pts);
            let grow = 2.5; // coarse cells (~3.4 deg): odometry error at a few feet
            let (cw, ch) = (self.cw as f64, self.ch as f64);
            let (mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY);
            for q in &hullp {
                y0 = y0.min(q.1);
                y1 = y1.max(q.1);
            }
            let ya = (y0 - grow).floor().max(0.0) as usize;
            let yb = ((y1 + grow).ceil().min(ch - 1.0)).max(0.0) as usize;
            if y1 < -grow || y0 > ch + grow {
                continue;
            }
            for y in ya..=yb {
                let yc = y as f64 + 0.5;
                let (mut x0, mut x1) = (f64::INFINITY, f64::NEG_INFINITY);
                let m = hullp.len();
                for k in 0..m {
                    let (a, b) = (hullp[k], hullp[(k + 1) % m]);
                    if (a.1 <= yc && b.1 > yc) || (b.1 <= yc && a.1 > yc) {
                        let t = (yc - a.1) / (b.1 - a.1);
                        let x = a.0 + t * (b.0 - a.0);
                        x0 = x0.min(x);
                        x1 = x1.max(x);
                    }
                }
                if x0 > x1 {
                    // row outside the polygon's span but inside the grown band: use nearest vertex rows
                    for q in &hullp {
                        if (q.1 - yc).abs() <= grow {
                            x0 = x0.min(q.0);
                            x1 = x1.max(q.0);
                        }
                    }
                    if x0 > x1 {
                        continue;
                    }
                }
                let xa = (x0 - grow).floor().max(0.0) as usize;
                let xb = ((x1 + grow).ceil().min(cw - 1.0)).max(0.0) as usize;
                for x in xa..=xb {
                    self.known[y * self.cw + x] = 1;
                }
            }
        }
    }

    /// HIVE frame legs / foot bars / crossbar: thin, but close to the camera they cover many cells and read as a wide
    /// non-floor stack. Mark samples along each tube, grown by the pose uncertainty.
    fn mark_frame(&mut self, prior: Pose) {
        let p = &self.plan;
        let (cw, ch) = (self.cw as i64, self.ch as i64);
        let sig = self.cfg.pose_sigma_in.max(0.7);
        for cap in &self.frame_caps {
            let len = norm(sub(cap.b, cap.a));
            let n = (len / 1.5).ceil() as usize + 1;
            for k in 0..n {
                let t = k as f64 / (n - 1) as f64;
                let q = add(cap.a, mul(sub(cap.b, cap.a), t));
                let d = sub(prior.to_robot(q), p.cam.pos);
                let hd = d[0].hypot(d[1]);
                let dist = norm(d);
                if hd < 1.0 || dist > 140.0 {
                    continue;
                }
                let (az, el) = (d[1].atan2(d[0]), d[2].atan2(hd));
                let (cx, cy) = (p.col_of_az(az) / CSF, p.row_of_el(el) / CSF);
                let rad = ((cap.r + 1.5 * sig) / dist / (CSF * p.d)).clamp(1.0, 8.0);
                let (x0, x1) = (((cx - rad).floor() as i64).max(0), ((cx + rad).ceil() as i64).min(cw - 1));
                let (y0, y1) = (((cy - rad).floor() as i64).max(0), ((cy + rad).ceil() as i64).min(ch - 1));
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        self.known[(y * cw + x) as usize] = 1;
                    }
                }
            }
        }
    }

    fn robots(&mut self, prior: Pose, out: &mut Vec<RobotDet>) {
        let plan = self.plan.clone();
        let p = &*plan;
        let (cw, ch) = (self.cw, self.ch);
        let tm = Instant::now();
        // floor model per row band from the nearest ... all active coarse cells
        let (mut rtop, mut rbot) = (ch, 0usize);
        for j in 0..ch {
            let any = (0..cw).any(|i| self.cls[j * cw + i] & 4 != 0);
            if any {
                rtop = rtop.min(j);
                rbot = rbot.max(j);
            }
        }
        if rtop >= rbot {
            return;
        }
        let nb = NB;
        let band_of = |j: usize| (((j - rtop) * nb) / (rbot - rtop + 1)).min(nb - 1);
        let mut ys: Vec<Vec<u8>> = vec![Vec::new(); nb];
        let mut cs: Vec<Vec<u8>> = vec![Vec::new(); nb];
        // the floor model is also kept per column third: uneven light (a beam, a dim corner, vignetting) makes the mat's brightness
        // differ across the picture, and one value per row band then calls the dim or the bright side 'not floor'
        let seg_of = |i: usize| (i * NSEG / cw).min(NSEG - 1);
        let mut ys2: Vec<Vec<u8>> = vec![Vec::new(); nb * NSEG];
        for j in rtop..=rbot {
            let b = band_of(j);
            let mut i = (j * 7) % 3;
            while i < cw {
                let o = j * cw + i;
                if self.cls[o] & 4 != 0 && self.cls[o] & 16 == 0 && self.known[o] == 0 {
                    ys[b].push(self.cy[o]);
                    cs[b].push(self.cc[o]);
                    ys2[b * NSEG + seg_of(i)].push(self.cy[o]);
                }
                i += 3;
            }
        }
        let mut ym = [0i32; NB];
        let mut cm = [0i32; NB];
        let (mut all_y, mut all_c) = (Vec::new(), Vec::new());
        for b in 0..nb {
            all_y.extend_from_slice(&ys[b]);
            all_c.extend_from_slice(&cs[b]);
        }
        if all_y.len() < 30 {
            return;
        }
        let med = |v: &mut Vec<u8>| -> i32 {
            let k = v.len() / 2;
            *v.select_nth_unstable(k).1 as i32
        };
        let gy = med(&mut all_y);
        let gc = med(&mut all_c);
        for b in 0..nb {
            ym[b] = if ys[b].len() >= 20 { med(&mut ys[b]) } else { gy };
            cm[b] = if cs[b].len() >= 20 { med(&mut cs[b]) } else { gc };
        }
        // smooth the luma model across bands so a robot filling one band does not become the floor
        for b in 0..nb {
            if (ym[b] - gy).abs() > 45 {
                ym[b] = gy;
            }
        }
        let mut ym2 = [0i32; NB * NSEG];
        for b in 0..nb {
            for s in 0..NSEG {
                let v = &mut ys2[b * NSEG + s];
                ym2[b * NSEG + s] = if v.len() >= 20 {
                    let m = med(v);
                    if (m - ym[b]).abs() > 45 { ym[b] } else { m }
                } else {
                    ym[b]
                };
            }
        }
        self.prof[9] = tm.elapsed().as_secs_f32() * 1e6;
        let tm = Instant::now();
        let (ty, tc) = (self.cfg.floor_tol_y, self.cfg.floor_tol_c);
        // classify
        for j in rtop..=rbot {
            let b = band_of(j);
            for i in 0..cw {
                let o = j * cw + i;
                let f = self.cls[o];
                if f & 4 == 0 {
                    self.cls[o] = CLS_NONE;
                    continue;
                }
                self.cls[o] = if f & 16 != 0 {
                    CLS_FLOOR // a ball: floor with something on it
                } else if self.known[o] != 0 {
                    CLS_KNOWN
                } else if (self.cy[o] as i32 - ym2[b * NSEG + seg_of(i)]).abs() <= ty.min((ym2[b * NSEG + seg_of(i)] * 3 / 10).max(6))
                    && (self.cc[o] as i32) <= cm[b] + tc
                {
                    CLS_FLOOR
                } else {
                    CLS_NOT
                };
            }
        }
        for j in (0..rtop).chain(rbot + 1..ch) {
            for i in 0..cw {
                self.cls[j * cw + i] = CLS_NONE;
            }
        }
        self.prof[10] = tm.elapsed().as_secs_f32() * 1e6;
        let tm = Instant::now();
        // column scan for contacts
        let mut contacts: Vec<(usize, Contact, f32)> = Vec::new(); // (coarse col, contact, nonfloor run alliance score)
        for i in 0..cw {
            let mut j = rbot as i64;
            let mut floor_run = 0;
            while j >= rtop as i64 {
                let k = self.cls[j as usize * cw + i];
                if k == CLS_FLOOR {
                    floor_run += 1;
                    j -= 1;
                    continue;
                }
                if k == CLS_NOT && floor_run >= 1 {
                    // start of a non-floor run just above floor
                    let jc = j as usize;
                    let mut jt = j; // topmost non-floor row of the run (allow 1-cell gaps)
                    let mut gap = 0;
                    let mut jj = j - 1;
                    let (mut red, mut blue, mut cnt) = (0i32, 0i32, 0i32);
                    while jj >= rtop as i64 {
                        let kk = self.cls[jj as usize * cw + i];
                        if kk == CLS_NOT {
                            jt = jj;
                            gap = 0;
                            let rb = self.crb[jj as usize * cw + i] as i32 - 128;
                            cnt += 1;
                            if rb > 60 {
                                red += 1;
                            } else if rb < -40 {
                                blue += 1;
                            }
                        } else if kk == CLS_KNOWN {
                            break;
                        } else {
                            gap += 1;
                            if gap > 1 {
                                break;
                            }
                        }
                        jj -= 1;
                    }
                    let _ = cnt;
                    // the run reaches the top of what was scanned in this column (the rows above are pruned wall / venue)
                    let col_top = (self.top[(CS * i + CS / 2).min(p.gw - 1)] as i64 / CS as i64).max(rtop as i64);
                    let reached_top = jt <= col_top + 2;
                    // contact elevation: boundary above the last floor row (full-res grid rows 2*jc)
                    let (c_full, r_full) = (CSF * i as f64 + CSF / 2.0, self.refine_contact(i, jc));
                    let el_c = p.el0 - r_full * p.d;
                    if el_c < -0.005 {
                        let range = p.cam_h / (-el_c).tan();
                        // the wall base / venue beyond the field is not a robot
                        if range > self.rfar[(c_full as usize).min(p.gw - 1)] as f64 - 1.5 {
                            j = jt - 1;
                            floor_run = 0;
                            continue;
                        }
                        let el_t = p.el_of_row(CSF * jt as f64);
                        let ztop = p.cam_h + range * el_t.tan();
                        if range <= self.cfg.max_range_in && (ztop >= self.cfg.robot_min_height_in || reached_top) && (jc as i64 - jt) >= 1 {
                            let az = p.az_of_col(c_full - 0.5);
                            let (rx, ry) = (p.cam.pos[0] + range * az.cos(), p.cam.pos[1] + range * az.sin());
                            let (u, v) = p.cam.project_dir([az.cos() * el_c.cos(), az.sin() * el_c.cos(), el_c.sin()]).unwrap_or((f64::NAN, f64::NAN));
                            let col = if red > blue && red >= 2 {
                                1.0
                            } else if blue > red && blue >= 2 {
                                -1.0
                            } else {
                                0.0
                            };
                            contacts.push((i, Contact { c: c_full as f32, r: r_full as f32, az: az as f32, range: range as f32, rx: rx as f32, ry: ry as f32, u: u as f32, v: v as f32 }, col));
                        }
                    }
                    j = jt - 1;
                    floor_run = 0;
                    continue;
                }
                if k == CLS_NOT || k == CLS_KNOWN || k == CLS_NONE {
                    floor_run = 0;
                }
                j -= 1;
            }
        }
        self.prof[11] = tm.elapsed().as_secs_f32() * 1e6;
        self.prof[21] = contacts.len() as f32;
        // group contacts of adjacent columns with compatible range
        contacts.sort_by_key(|c| c.0);
        let mut used = vec![false; contacts.len()];
        let o_f = prior.to_field(p.cam.pos);
        let _ = o_f;
        for s in 0..contacts.len() {
            if used[s] {
                continue;
            }
            let mut group = vec![s];
            used[s] = true;
            let mut last = s;
            loop {
                let mut nxt = None;
                for t in (last + 1)..contacts.len() {
                    if used[t] {
                        continue;
                    }
                    let dc = contacts[t].0 as i64 - contacts[last].0 as i64;
                    if dc > 2 {
                        break;
                    }
                    let (r1, r2) = (contacts[last].1.range as f64, contacts[t].1.range as f64);
                    if (r1 - r2).abs() <= (0.25 * r1.min(r2)).max(6.0) {
                        nxt = Some(t);
                        break;
                    }
                }
                match nxt {
                    Some(t) => {
                        used[t] = true;
                        group.push(t);
                        last = t;
                    }
                    None => break,
                }
            }
            if group.len() < 3 {
                continue;
            }
            self.make_robot(&contacts, &group, prior, out);
        }
    }

    /// Contact row at the full grid resolution: last floor row below the first non-floor row of the coarse run.
    fn refine_contact(&mut self, i: usize, jc: usize) -> f64 {
        let plan = self.plan.clone();
        let gw = plan.gw;
        // between the lattice sample of the first non-floor cell and the one of the floor cell below it: walk up from the
        // floor sample at full grid resolution (reading cells on demand) until the colour leaves the floor
        let below = ((jc + 1).min(self.ch - 1)) * self.cw + i;
        let (yref, cref) = (self.cy[below] as i32, self.cc[below] as i32);
        let (r_nf, r_fl) = (CS * jc + CS / 2, (CS * (jc + 1) + CS / 2).min(plan.gh - 1));
        let (mut acc, mut n) = (0.0, 0.0);
        for dx in 0..CS {
            let c = (CS * i + dx).min(gw - 1);
            let mut rf = r_fl;
            let mut r = r_fl;
            loop {
                if self.fetch(r, c) {
                    let o = (r * gw + c) * 4;
                    let (cr, cg, cb) = (self.cells[o] as i32, self.cells[o + 1] as i32, self.cells[o + 2] as i32);
                    let dy = (((77 * cr + 150 * cg + 29 * cb) >> 8) - yref).abs();
                    let dc = (cr.max(cg).max(cb) - cr.min(cg).min(cb)) - cref;
                    let is_floor = (dy <= self.cfg.floor_tol_y && dc <= self.cfg.floor_tol_c) || self.cells[o + 3] & 1 != 0;
                    if is_floor {
                        rf = r;
                    } else {
                        break;
                    }
                }
                if r <= r_nf {
                    break;
                }
                r -= 1;
            }
            acc += rf as f64;
            n += 1.0;
        }
        acc / n
    }

    fn make_robot(&self, contacts: &[(usize, Contact, f32)], group: &[usize], prior: Pose, out: &mut Vec<RobotDet>) {
        let p = &self.plan;
        let cs: Vec<&Contact> = group.iter().map(|&g| &contacts[g].1).collect();
        let n = cs.len();
        // extent
        let (mut amin, mut amax) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut ranges: Vec<f32> = cs.iter().map(|c| c.range).collect();
        for c in &cs {
            amin = amin.min(c.az as f64);
            amax = amax.max(c.az as f64);
        }
        ranges.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let rnear = ranges[(ranges.len() as f64 * 0.2) as usize] as f64;
        let rmean = ranges.iter().map(|r| *r as f64).sum::<f64>() / n as f64;
        let width = (amax - amin).abs() * rmean + 1.0;
        if width < self.cfg.robot_min_width_in || width > self.cfg.robot_max_width_in {
            return;
        }
        let alliance = {
            let (mut s, mut k) = (0.0f32, 0.0f32);
            for &g in group {
                if contacts[g].2 != 0.0 {
                    s += contacts[g].2;
                    k += 1.0;
                }
            }
            if k >= 2.0 && s.abs() >= 0.6 * k {
                s.signum() as i8
            } else {
                0
            }
        };
        // line fit of the contact ground points (robot frame) -> face direction
        let (mx, my) = (cs.iter().map(|c| c.rx as f64).sum::<f64>() / n as f64, cs.iter().map(|c| c.ry as f64).sum::<f64>() / n as f64);
        let (mut sxx, mut sxy, mut syy) = (0.0, 0.0, 0.0);
        for c in &cs {
            let (dx, dy) = (c.rx as f64 - mx, c.ry as f64 - my);
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
        }
        let line_th = 0.5 * (2.0 * sxy).atan2(sxx - syy); // direction of the face line, robot frame
        let (cx, cy_) = (p.cam.pos[0], p.cam.pos[1]);
        let straight = width >= 11.0 && n >= 6;
        // face normal pointing away from the camera
        let mut nrm = (-line_th.sin(), line_th.cos());
        if nrm.0 * (mx - cx) + nrm.1 * (my - cy_) < 0.0 {
            nrm = (-nrm.0, -nrm.1);
        }
        let (bx, by) = (mx - cx, my - cy_);
        let bl = bx.hypot(by).max(1e-6);
        let dir_b = (bx / bl, by / bl);
        let (ux, uy) = if straight { nrm } else { dir_b };
        // centre: nearest contact point + half a robot behind it
        let near = cs.iter().min_by(|a, b| a.range.partial_cmp(&b.range).unwrap()).unwrap();
        let _ = rnear;
        let (rcx, rcy) = if straight { (mx + 9.0 * ux, my + 9.0 * uy) } else { (near.rx as f64 + 9.0 * ux, near.ry as f64 + 9.0 * uy) };
        let f = prior.to_field([rcx, rcy, 0.0]);
        // a robot's centre is at least ~8 in from the wall: anything else is the wall base / venue
        let fld = self.cfg.field;
        if !self.cfg.no_prior && (f[0] < fld[0] + 7.0 || f[0] > fld[1] - 7.0 || f[1] < fld[2] + 7.0 || f[1] > fld[3] - 7.0) {
            return;
        }
        let yaw_r = if straight { line_th } else { dir_b.1.atan2(dir_b.0) + std::f64::consts::FRAC_PI_2 };
        let yaw_f = yaw_r + prior.th;
        // box corners for the overlay
        let mut box_px = [[f32::NAN; 2]; 8];
        let (sy, cy2) = yaw_r.sin_cos();
        for (k, (sx, sy_, z)) in [(-1.0, -1.0, 0.0), (1.0, -1.0, 0.0), (1.0, 1.0, 0.0), (-1.0, 1.0, 0.0), (-1.0, -1.0, 14.0), (1.0, -1.0, 14.0), (1.0, 1.0, 14.0), (-1.0, 1.0, 14.0)].iter().enumerate() {
            let (lx, ly) = (9.0 * sx, 9.0 * sy_);
            let q = [rcx + cy2 * lx - sy * ly, rcy + sy * lx + cy2 * ly, *z];
            if let Some((u, v)) = p.cam.project(q) {
                box_px[k] = [u as f32, v as f32];
            }
        }
        out.push(RobotDet {
            contacts: cs.iter().map(|c| (*c).clone()).collect(),
            bearing: dir_b.1.atan2(dir_b.0) as f32,
            range: rnear as f32,
            width_in: width as f32,
            fx: f[0] as f32,
            fy: f[1] as f32,
            rx: rcx as f32,
            ry: rcy as f32,
            yaw: wrap_pi(yaw_f) as f32,
            alliance,
            conf: (n as f32 / 12.0).min(1.0),
            box_px,
        });
    }

    /// What the robot detector decided for every lattice cell, as source-image pixels: [u, v, class] with class 1 floor, 2 NOT floor
    /// (the purple robot mask), 3 known element (HIVE), 4 ball. `include_floor` adds the floor cells. Returns the size of a cell in
    /// source pixels too. Valid after process() of this frame.
    pub fn debug_cells(&self, include_floor: bool, cap: usize, out: &mut Vec<[f32; 3]>) -> f32 {
        out.clear();
        let p = &self.plan;
        for j in 0..self.ch {
            for i in 0..self.cw {
                let o = j * self.cw + i;
                let (r, c) = (CS * j + CS / 2, CS * i + CS / 2);
                let idx = r * p.gw + c;
                let ball = self.ball_cover[o] != 0 || (self.stamp[idx] == self.frame_id && self.cells[idx * 4 + 3] & 1 != 0);
                let class = match self.cls[o] {
                    CLS_NOT => 2u8,
                    CLS_KNOWN => 3,
                    CLS_FLOOR => if ball { 4 } else if include_floor { 1 } else { 0 },
                    _ => 0,
                };
                if class == 0 || out.len() >= cap {
                    continue;
                }
                if let Some((u, v)) = p.grid_to_pixel(c as f64, r as f64) {
                    out.push([u as f32, v as f32, class as f32]);
                }
            }
        }
        (p.cam.lens.f * CSF * p.d) as f32
    }

    /// Coarse class letters of one coarse column from the top (debug): . none, f floor, N not floor, K known.
    pub fn debug_column(&self, i: usize) -> String {
        (0..self.ch)
            .map(|j| match self.cls[j * self.cw + i.min(self.cw - 1)] {
                CLS_FLOOR => 'f',
                CLS_NOT => 'N',
                CLS_KNOWN => 'K',
                _ => '.',
            })
            .collect()
    }
    pub fn debug_grid_pos(&self, rb: V3) -> (f64, f64) {
        let p = &self.plan;
        let d = sub(rb, p.cam.pos);
        let hd = d[0].hypot(d[1]);
        (p.col_of_az(d[1].atan2(d[0])) / CSF, p.row_of_el(d[2].atan2(hd)) / CSF)
    }

    /// Debug image of the grid classes (RGBA, grid size): floor green, not-floor magenta, known blue, ball yellow.
    pub fn debug_grid(&self) -> (usize, usize, Vec<u8>) {
        let p = &self.plan;
        let (gw, gh) = (p.gw, p.gh);
        let mut img = vec![0u8; gw * gh * 4];
        for r in 0..gh {
            for c in 0..gw {
                let o = (r * gw + c) * 4;
                let f = self.cells[o + 3];
                let mut col = [0u8, 0, 0];
                if f & 2 != 0 {
                    let y = ((77 * self.cells[o] as u32 + 150 * self.cells[o + 1] as u32 + 29 * self.cells[o + 2] as u32) >> 8) as u8;
                    col = [y / 2, y / 2, y / 2];
                    let k = self.cls[(r / 2).min(self.ch - 1) * self.cw + (c / 2).min(self.cw - 1)];
                    match k {
                        CLS_FLOOR => col = [y / 3, y / 2 + 40, y / 3],
                        CLS_NOT => col = [y / 2 + 70, y / 4, y / 2 + 70],
                        CLS_KNOWN => col = [y / 4, y / 4, y / 2 + 90],
                        _ => {}
                    }
                    if f & 1 != 0 {
                        col = [255, 230, 0];
                    }
                }
                img[o..o + 3].copy_from_slice(&col);
                img[o + 3] = 255;
            }
        }
        (gw, gh, img)
    }
}

fn kmeans(pts: &[(f64, f64)], k: usize, cr: (f64, f64), rr: (f64, f64), area: f32) -> Vec<(f64, f64, f32)> {
    // seed along the longer bbox axis
    let wide = (cr.1 - cr.0) >= (rr.1 - rr.0);
    let mut cen: Vec<(f64, f64)> = (0..k)
        .map(|i| {
            let t = (i as f64 + 0.5) / k as f64;
            if wide {
                (cr.0 + t * (cr.1 - cr.0), 0.5 * (rr.0 + rr.1))
            } else {
                (0.5 * (cr.0 + cr.1), rr.0 + t * (rr.1 - rr.0))
            }
        })
        .collect();
    let mut cnt = vec![0usize; k];
    for _ in 0..8 {
        let mut acc = vec![(0.0, 0.0); k];
        cnt = vec![0; k];
        for &(x, y) in pts {
            let mut b = 0;
            let mut bd = f64::INFINITY;
            for (i, c) in cen.iter().enumerate() {
                let d = (x - c.0).powi(2) + (y - c.1).powi(2);
                if d < bd {
                    bd = d;
                    b = i;
                }
            }
            acc[b].0 += x;
            acc[b].1 += y;
            cnt[b] += 1;
        }
        for i in 0..k {
            if cnt[i] > 0 {
                cen[i] = (acc[i].0 / cnt[i] as f64, acc[i].1 / cnt[i] as f64);
            }
        }
    }
    let tot = cnt.iter().sum::<usize>().max(1) as f32;
    cen.iter().zip(cnt.iter()).filter(|(_, &n)| n > 0).map(|(c, &n)| (c.0, c.1, area * n as f32 / tot)).collect()
}

fn convex_hull(p: &mut Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    p.sort_by(|a, b| a.partial_cmp(b).unwrap());
    p.dedup();
    if p.len() < 3 {
        return p.clone();
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0);
    let mut h: Vec<(f64, f64)> = Vec::new();
    for &q in p.iter() {
        while h.len() >= 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
            h.pop();
        }
        h.push(q);
    }
    let t = h.len() + 1;
    for &q in p.iter().rev().skip(1) {
        while h.len() >= t && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
            h.pop();
        }
        h.push(q);
    }
    h.pop();
    h
}

/// 3-D hulls (field frame) of the four HIVE cells over both rocker states: pentagon rims + the tag plates, plus the same
/// points 12 in deeper into the cell (the basket depth).
fn hive_cell_hulls() -> Vec<[V3; 8]> {
    // per cell: (x0, x1, y_high, y_low, z_high, z_low) of the rim in the start / tipped states (data/biobuzz geometry)
    let mut out = Vec::new();
    for (x0, x1, side) in [(-23.232, -2.251, -1.0), (-23.232, -2.251, 1.0), (2.268, 23.249, -1.0), (2.268, 23.249, 1.0)] {
        // rim pentagon extremes: high state z 54.3..66.0 at |y| 12..18.8; low state z 32.9..44.5 at |y| 18.4..25.1
        let s = side;
        out.push([
            [x0, s * 12.0, 66.0],
            [x1, s * 12.0, 66.0],
            [x0, s * 18.8, 54.3],
            [x1, s * 18.8, 54.3],
            [x0, s * 25.1, 32.9],
            [x1, s * 25.1, 32.9],
            [x0, s * 18.0, 44.5],
            [x1, s * 18.0, 44.5],
        ]);
    }
    // note: two-state union approximated by the hull of the points above for the cell on side s
    out
}
