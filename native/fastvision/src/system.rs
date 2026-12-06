//! Both cameras + a small localizer: the odometry pose is corrected by the AprilTag fixes, and the corrected pose is the
//! prior for the next frame (it prunes the work to the field and predicts where the tags are).
//!
//! Thread safety: every camera pipeline sits behind its own lock and the localizer behind another, so different cameras can
//! be processed by different threads at the same time (the same camera is processed one frame at a time).

use crate::geom::*;
use crate::mountdata::MOUNTS;
use crate::pipeline::*;
use crate::tags::TagFinder;
use std::sync::{Mutex, MutexGuard};

pub const OUT_LEN: usize = 1200;

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

pub struct Localizer {
    pub off: [f64; 3],
    pub sigma_in: f64,
    since_fix_s: f64,
    travelled: f64,
    last_odom: Option<Pose>,
    pub gain: f64,
    pub fixes: u32,
}

impl Localizer {
    pub fn new() -> Localizer {
        Localizer { off: [0.0; 3], sigma_in: 3.0, since_fix_s: 0.0, travelled: 0.0, last_odom: None, gain: 0.7, fixes: 0 }
    }
    pub fn reset(&mut self) {
        *self = Localizer::new();
    }
    pub fn predict(&mut self, odom: Pose, dt_s: f64) -> Pose {
        if let Some(l) = self.last_odom {
            self.travelled += (odom.x - l.x).hypot(odom.y - l.y);
        }
        self.last_odom = Some(odom);
        self.since_fix_s += dt_s;
        self.sigma_in = (0.7 + 0.03 * self.travelled + 0.1 * self.since_fix_s).clamp(0.7, 8.0);
        Pose { x: odom.x + self.off[0], y: odom.y + self.off[1], th: odom.th + self.off[2] }
    }
    pub fn update(&mut self, odom: Pose, fix: &crate::tags::PoseEst) {
        // reject fixes far from the prediction (wrong tag state / bad decode)
        let est = Pose { x: odom.x + self.off[0], y: odom.y + self.off[1], th: odom.th + self.off[2] };
        let jump = (fix.x - est.x).hypot(fix.y - est.y);
        if jump > 14.0 + 3.0 * self.sigma_in || fix.rms_px > 4.0 {
            return;
        }
        let g = if fix.n_tags >= 2 { self.gain } else { 0.5 * self.gain };
        self.off[0] += g * (fix.x - est.x);
        self.off[1] += g * (fix.y - est.y);
        self.off[2] += g * wrap_pi(fix.th - est.th);
        self.since_fix_s = 0.0;
        self.travelled = 0.0;
        self.fixes += 1;
    }
}

/// Localizer state as seen by the caller.
#[derive(Clone, Copy, Default)]
pub struct Est {
    pub pose: Pose,
    pub sigma_in: f64,
    pub fixes: u32,
}

/// Prior for one camera's current frame (set by `begin`, read by the two jobs of the frame).
#[derive(Clone, Copy, Default)]
struct Prior {
    prior: Pose,
    odom: Pose,
    sigma: f64,
}

pub struct VisionSystem {
    pipes: Vec<Mutex<Pipeline>>,
    tagfs: Vec<Mutex<TagFinder>>,
    cams: Vec<Cam>,
    loc: Mutex<Localizer>,
    tipped: Mutex<[bool; 2]>,
    last_t: Mutex<Option<f64>>,
    est: Mutex<Est>,
    priors: Mutex<[Prior; 2]>,
    cfg: Mutex<Config>,
}

impl VisionSystem {
    pub fn new(w: usize, h: usize, cfg: Config) -> VisionSystem {
        let lens = Lens::new(w, h);
        let cams: Vec<Cam> = MOUNTS.iter().map(|m| Cam::new(m.name, lens, m.pos_mm, m.yaw_deg, m.pitch_down_deg, m.roll_deg)).collect();
        let pipes = MOUNTS.iter().zip(cams.iter()).map(|(m, c)| Mutex::new(Pipeline::new(c, m.selfmask, cfg.clone()))).collect();
        let tagfs = cams.iter().map(|c| Mutex::new(TagFinder::new(c))).collect();
        VisionSystem {
            pipes,
            tagfs,
            cams,
            loc: Mutex::new(Localizer::new()),
            tipped: Mutex::new([false, false]),
            last_t: Mutex::new(None),
            est: Mutex::new(Est::default()),
            priors: Mutex::new([Prior::default(); 2]),
            cfg: Mutex::new(cfg),
        }
    }

    /// Change the settings of every camera pipeline (stage switches, colour window, tolerances).
    pub fn configure(&self, f: impl Fn(&mut Config)) {
        for p in &self.pipes {
            f(&mut lock(p).cfg);
        }
        f(&mut lock(&self.cfg));
    }

    pub fn set_tipped(&self, t: [bool; 2]) {
        *lock(&self.tipped) = t;
    }

    pub fn reset_localizer(&self, p: Pose) {
        lock(&self.loc).reset();
        *lock(&self.est) = Est { pose: p, sigma_in: 3.0, fixes: 0 };
        *lock(&self.last_t) = None;
    }

    pub fn est(&self) -> Est {
        *lock(&self.est)
    }

    pub fn cam(&self, cam: usize) -> Cam {
        self.cams[cam].clone()
    }

    /// Run a closure on a camera's pipeline (debug views).
    pub fn with_pipe<R>(&self, cam: usize, f: impl FnOnce(&mut Pipeline) -> R) -> R {
        f(&mut lock(&self.pipes[cam]))
    }

    /// Start of a frame of camera `cam`: the odometry pose goes through the localizer and becomes the prior of both jobs.
    pub fn begin(&self, cam: usize, odom: Pose, t_s: f64) {
        let mut last = lock(&self.last_t);
        let dt = last.map(|l| (t_s - l).max(0.0)).unwrap_or(0.0);
        *last = Some(t_s);
        let mut loc = lock(&self.loc);
        let prior = loc.predict(odom, dt);
        lock(&self.priors)[cam] = Prior { prior, odom, sigma: loc.sigma_in };
        *lock(&self.est) = Est { pose: prior, sigma_in: loc.sigma_in, fixes: loc.fixes };
    }

    /// Prior without the localizer (host evaluation).
    pub fn begin_with_prior(&self, cam: usize, prior: Pose, sigma: f64) {
        lock(&self.priors)[cam] = Prior { prior, odom: prior, sigma };
    }

    /// Job 1 of a frame: balls and robots.
    pub fn vision<const B: usize>(&self, cam: usize, px: &[u8], stride: usize) -> FrameResult {
        let pr = lock(&self.priors)[cam];
        let tipped = *lock(&self.tipped);
        let mut pipe = lock(&self.pipes[cam]);
        pipe.cfg.pose_sigma_in = pr.sigma;
        pipe.process::<B>(px, stride, pr.prior, tipped);
        pipe.result.clone()
    }

    /// Job 2 of a frame: AprilTags and the pose fix (the fix goes back into the localizer).
    pub fn tags<const B: usize>(&self, cam: usize, px: &[u8], stride: usize, use_localizer: bool) -> FrameResult {
        let mut res = FrameResult::default();
        let cfg = lock(&self.cfg).clone();
        if !cfg.do_tags || cfg.no_prior {
            return res;
        }
        let pr = lock(&self.priors)[cam];
        let tipped = *lock(&self.tipped);
        let t0 = std::time::Instant::now();
        let (tags, pose, prof) = {
            let mut tf = lock(&self.tagfs[cam]);
            tf.sigma_in = pr.sigma;
            tf.no_backoff = cfg.tag_no_backoff;
            let (tags, pose) = tf.run::<B>(&self.cams[cam], px, stride, pr.prior, tipped);
            (tags, pose, tf.prof)
        };
        let us = t0.elapsed().as_secs_f32() * 1e6;
        if use_localizer {
            if let Some(p) = &pose {
                let mut loc = lock(&self.loc);
                loc.update(pr.odom, p);
                *lock(&self.est) = Est {
                    pose: Pose { x: pr.odom.x + loc.off[0], y: pr.odom.y + loc.off[1], th: pr.odom.th + loc.off[2] },
                    sigma_in: loc.sigma_in,
                    fixes: loc.fixes,
                };
            }
        }
        res.tags = tags;
        res.pose = pose;
        res.timing.tags_us = us;
        res.timing.total_us = us;
        res.timing.prof[13..18].copy_from_slice(&prof[0..5]);
        res.timing.prof[18] = prof[5];
        res.timing.prof[19] = prof[6];
        res
    }

    /// Both jobs one after the other (host tools, benchmark): the merged result.
    pub fn process_full<const B: usize>(&self, cam: usize, px: &[u8], stride: usize, odom: Pose, t_s: f64) -> FrameResult {
        self.begin(cam, odom, t_s);
        let mut r = self.vision::<B>(cam, px, stride);
        merge_tags(&mut r, self.tags::<B>(cam, px, stride, true));
        r
    }

    /// Both jobs with an explicit prior and no localizer (host evaluation against ground truth).
    pub fn process_with_prior<const B: usize>(&self, cam: usize, px: &[u8], stride: usize, prior: Pose, sigma: f64) -> FrameResult {
        self.begin_with_prior(cam, prior, sigma);
        let mut r = self.vision::<B>(cam, px, stride);
        merge_tags(&mut r, self.tags::<B>(cam, px, stride, false));
        r
    }
}

pub fn merge_tags(r: &mut FrameResult, t: FrameResult) {
    r.tags = t.tags;
    r.pose = t.pose;
    r.timing.tags_us = t.timing.tags_us;
    r.timing.total_us += t.timing.total_us;
    for k in 13..20 {
        r.timing.prof[k] = t.timing.prof[k];
    }
}


/// [0] version, [1] status, [2] n balls, [3] n robots, [4] n tags, [5] pose valid, [6..14] timing (total, spans, gather,
/// balls, robots, tags [us], active cells, grid cells), [16..20] tag pose x y th rms_px, [20..23] its sigma x y th,
/// [23] tags used, [24..27] localizer estimate x y th, [27] localizer sigma [in], [28] fixes.
/// then balls at 32 (12 doubles each, max 32), robots at 416 (48 each, max 8), tags at 800 (20 each, max 16),
/// profiler slots at 1100 (24).
pub fn encode(res: &FrameResult, est: &Est, out: &mut [f64]) {
    for v in out.iter_mut().take(OUT_LEN) {
        *v = 0.0;
    }
    let t = &res.timing;
    out[0] = 1.0;
    out[2] = res.balls.len().min(32) as f64;
    out[3] = res.robots.len().min(8) as f64;
    out[4] = res.tags.len().min(16) as f64;
    out[6..14].copy_from_slice(&[t.total_us as f64, t.spans_us as f64, t.gather_us as f64, t.balls_us as f64, t.robots_us as f64, t.tags_us as f64, t.active_cells as f64, t.grid_cells as f64]);
    if let Some(p) = &res.pose {
        out[5] = 1.0;
        out[16..20].copy_from_slice(&[p.x, p.y, p.th, p.rms_px as f64]);
        out[20..23].copy_from_slice(&[p.sx as f64, p.sy as f64, p.sth as f64]);
        out[23] = p.n_tags as f64;
    }
    for k in 0..24 {
        out[1100 + k] = t.prof[k] as f64;
    }
    out[24..27].copy_from_slice(&[est.pose.x, est.pose.y, est.pose.th]);
    out[27] = est.sigma_in;
    out[28] = est.fixes as f64;
    for (i, b) in res.balls.iter().take(32).enumerate() {
        let o = 32 + i * 12;
        out[o..o + 12].copy_from_slice(&[b.u as f64, b.v as f64, b.rad_px as f64, b.range as f64, b.rx as f64, b.ry as f64, b.fx as f64, b.fy as f64, b.n_cluster as f64, b.area as f64, b.c as f64, b.r as f64]);
    }
    for (i, r) in res.robots.iter().take(8).enumerate() {
        let o = 416 + i * 48;
        out[o..o + 8].copy_from_slice(&[r.bearing as f64, r.range as f64, r.width_in as f64, r.fx as f64, r.fy as f64, r.yaw as f64, r.alliance as f64, r.conf as f64]);
        for k in 0..8 {
            out[o + 8 + 2 * k] = r.box_px[k][0] as f64;
            out[o + 9 + 2 * k] = r.box_px[k][1] as f64;
        }
        let nc = r.contacts.len();
        for k in 0..11.min(nc) {
            let c = &r.contacts[k * nc / 11.min(nc)];
            out[o + 24 + 2 * k] = c.u as f64;
            out[o + 25 + 2 * k] = c.v as f64;
        }
        out[o + 46] = nc as f64;
    }
    for (i, t) in res.tags.iter().take(16).enumerate() {
        let o = 800 + i * 20;
        out[o..o + 4].copy_from_slice(&[t.id as f64, t.ham as f64, t.rot as f64, t.used as u8 as f64]);
        for k in 0..4 {
            out[o + 4 + 2 * k] = t.corners[k][0] as f64;
            out[o + 5 + 2 * k] = t.corners[k][1] as f64;
        }
        out[o + 12..o + 17].copy_from_slice(&[t.centre[0] as f64, t.centre[1] as f64, t.contrast as f64, t.off_x as f64, t.off_y as f64]);
    }
}
