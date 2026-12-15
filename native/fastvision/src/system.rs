//! Both cameras + a small localizer: the odometry pose is corrected by the AprilTag fixes, and the corrected pose is the
//! prior for the next frame (it prunes the work to the field and predicts where the tags are). Without odometry (or when the
//! pose is lost) the tags are searched in the whole picture and the robot localises from them alone.
//!
//! Thread safety: every camera pipeline sits behind its own lock and the localizer behind another, so different cameras can
//! be processed by different threads at the same time (the same camera is processed one frame at a time).

use crate::geom::*;
use crate::goal::{FilterConfig, GoalDetector, GoalFilter, GoalOut};
use crate::mountdata::MOUNTS;
use crate::pipeline::*;
use crate::tags::TagFinder;
use crate::tagsearch::GlobalSearch;
use std::sync::{Mutex, MutexGuard};

pub const OUT_LEN: usize = 1700;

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
    /// A whole-picture tag fix when the pose was lost: take it as it is.
    pub fn force(&mut self, odom: Pose, fix: &crate::tags::PoseEst) {
        self.off = [fix.x - odom.x, fix.y - odom.y, wrap_pi(fix.th - odom.th)];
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
    /// the pose comes from a real source this frame (odometry, or a recent tag fix): field coordinates mean something
    pub valid: bool,
    /// HIVE rocker states as last inferred from the tags (red, blue)
    pub tipped: [bool; 2],
}

/// Prior for one camera's current frame (set by `begin`, read by the two jobs of the frame).
#[derive(Clone, Copy, Default)]
struct Prior {
    prior: Pose,
    odom: Pose,
    sigma: f64,
    valid: bool,
    t: f64,
}

#[derive(Clone, Copy)]
struct Fix {
    pose: Pose,
    t: f64,
}

pub struct VisionSystem {
    pipes: Vec<Mutex<Pipeline>>,
    tagfs: Vec<Mutex<TagFinder>>,
    globals: Vec<Mutex<GlobalSearch>>,
    cams: Vec<std::sync::RwLock<Cam>>,
    loc: Mutex<Localizer>,
    tipped: Mutex<[bool; 2]>,
    last_t: Mutex<Option<f64>>,
    est: Mutex<Est>,
    priors: Mutex<[Prior; 2]>,
    cfg: Mutex<Config>,
    last_fix: Mutex<Option<Fix>>,
    last_cam_fix_t: Mutex<[f64; 2]>,
    last_global_t: Mutex<[f64; 2]>,
    fix_count: Mutex<u32>,
    goal_dets: Vec<Mutex<GoalDetector>>,
    goal_filter: Mutex<GoalFilter>,
}

impl VisionSystem {
    pub fn new(w: usize, h: usize, cfg: Config) -> VisionSystem {
        let lens = Lens::new(w, h);
        let cams: Vec<Cam> = MOUNTS.iter().map(|m| Cam::new(m.name, lens, m.pos_mm, m.yaw_deg, m.pitch_down_deg, m.roll_deg)).collect();
        let pipes = MOUNTS.iter().zip(cams.iter()).map(|(m, c)| Mutex::new(Pipeline::new(c, m.selfmask, cfg.clone()))).collect();
        let tagfs = cams.iter().map(|c| Mutex::new(TagFinder::new(c))).collect();
        let globals = MOUNTS.iter().zip(cams.iter()).map(|(m, c)| Mutex::new(GlobalSearch::new(c, m.selfmask))).collect();
        let goal_dets = MOUNTS.iter().zip(cams.iter()).map(|(m, c)| Mutex::new(GoalDetector::new(c, m.selfmask))).collect();
        VisionSystem {
            pipes,
            tagfs,
            globals,
            cams: cams.into_iter().map(std::sync::RwLock::new).collect(),
            loc: Mutex::new(Localizer::new()),
            tipped: Mutex::new([false, false]),
            last_t: Mutex::new(None),
            est: Mutex::new(Est::default()),
            priors: Mutex::new([Prior::default(); 2]),
            cfg: Mutex::new(cfg),
            last_fix: Mutex::new(None),
            last_cam_fix_t: Mutex::new([-1e9; 2]),
            last_global_t: Mutex::new([-1e9; 2]),
            fix_count: Mutex::new(0),
            goal_dets,
            goal_filter: Mutex::new(GoalFilter::new(FilterConfig::default())),
        }
    }

    /// Goal TIP filter: new settings (keeps the state).
    pub fn configure_goal_filter(&self, f: impl Fn(&mut FilterConfig)) {
        f(&mut lock(&self.goal_filter).cfg);
    }

    /// Goal TIP filter: start of a match, the rocker's known start side (-1 / +1, 0 unknown); clears the TIP count.
    pub fn reset_goal(&self, side: i8) {
        lock(&self.goal_filter).reset(side);
    }

    pub fn goal_state(&self) -> crate::goal::FilterState {
        lock(&self.goal_filter).st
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
        *lock(&self.est) = Est { pose: p, sigma_in: 3.0, fixes: 0, valid: true, tipped: *lock(&self.tipped) };
        *lock(&self.last_t) = None;
        *lock(&self.last_fix) = None;
        *lock(&self.fix_count) = 0;
    }

    pub fn est(&self) -> Est {
        *lock(&self.est)
    }

    /// Replace a camera's mount (position mm in the robot frame, yaw / pitch down / roll deg, lens focal length in pixels at 1280 wide;
    /// f_px <= 0 keeps the lens): every per-camera model is rebuilt, so call it when a value changes, not every frame.
    pub fn set_mount(&self, cam: usize, pos_mm: [f64; 3], yaw_deg: f64, pitch_deg: f64, roll_deg: f64, f_px: f64) {
        if cam >= self.cams.len() {
            return;
        }
        let mut lens = self.cams[cam].read().unwrap().lens;
        if f_px > 1.0 {
            lens.f = f_px * lens.w as f64 / 1280.0;
        }
        let name = MOUNTS[cam].name;
        let c = Cam::new(name, lens, pos_mm, yaw_deg, pitch_deg, roll_deg);
        let cfg = lock(&self.cfg).clone();
        let sm = MOUNTS[cam].selfmask;
        *lock(&self.pipes[cam]) = Pipeline::new(&c, sm, cfg);
        *lock(&self.tagfs[cam]) = TagFinder::new(&c);
        *lock(&self.globals[cam]) = GlobalSearch::new(&c, sm);
        *lock(&self.goal_dets[cam]) = GoalDetector::new(&c, sm);
        *self.cams[cam].write().unwrap() = c;
    }

    pub fn cam(&self, cam: usize) -> Cam {
        self.cams[cam].read().unwrap().clone()
    }

    /// Run a closure on a camera's pipeline (debug views).
    pub fn with_pipe<R>(&self, cam: usize, f: impl FnOnce(&mut Pipeline) -> R) -> R {
        f(&mut lock(&self.pipes[cam]))
    }

    /// Start of a frame of camera `cam`: the pose prior of both jobs. With odometry it goes through the localizer; without,
    /// the prior is the last tag fix (invalid until the first fix, and again when the fixes stop for a while).
    pub fn begin(&self, cam: usize, odom: Pose, t_s: f64) {
        let cfg = lock(&self.cfg).clone();
        let mut last = lock(&self.last_t);
        let dt = last.map(|l| (t_s - l).max(0.0)).unwrap_or(0.0);
        *last = Some(t_s);
        let tipped = *lock(&self.tipped);
        if cfg.no_odom {
            let fix = *lock(&self.last_fix);
            let fixes = *lock(&self.fix_count);
            let (prior, valid, sigma) = match fix {
                Some(f) if t_s - f.t < 2.5 => (f.pose, true, (1.5 + 4.0 * (t_s - f.t)).min(8.0)),
                _ => (Pose::default(), false, 30.0),
            };
            lock(&self.priors)[cam] = Prior { prior, odom: prior, sigma, valid, t: t_s };
            *lock(&self.est) = Est { pose: prior, sigma_in: sigma, fixes, valid, tipped };
        } else {
            let mut loc = lock(&self.loc);
            let prior = loc.predict(odom, dt);
            lock(&self.priors)[cam] = Prior { prior, odom, sigma: loc.sigma_in, valid: true, t: t_s };
            *lock(&self.est) = Est { pose: prior, sigma_in: loc.sigma_in, fixes: loc.fixes, valid: true, tipped };
        }
    }

    /// Prior without the localizer (host evaluation).
    pub fn begin_with_prior(&self, cam: usize, prior: Pose, sigma: f64, valid: bool) {
        lock(&self.priors)[cam] = Prior { prior, odom: prior, sigma, valid, t: 0.0 };
    }

    /// Prior without the localizer, with the frame time (host evaluation of the goal filter).
    pub fn begin_with_prior_t(&self, cam: usize, prior: Pose, sigma: f64, t_s: f64) {
        lock(&self.priors)[cam] = Prior { prior, odom: prior, sigma, valid: true, t: t_s };
    }

    /// Job 1 of a frame: balls and robots.
    pub fn vision<const B: usize>(&self, cam: usize, px: &[u8], stride: usize) -> FrameResult {
        let pr = lock(&self.priors)[cam];
        let tipped = *lock(&self.tipped);
        let mut pipe = lock(&self.pipes[cam]);
        pipe.cfg.pose_sigma_in = pr.sigma;
        let user_no_prior = pipe.cfg.no_prior;
        pipe.cfg.no_prior = user_no_prior || !pr.valid;
        // robots are only looked for once the robot knows where it is: without a pose the field edge, the known HIVE shapes and the
        // wall cannot be masked, so everything off the mats (bags, walls, people) would read as a robot
        let user_do_robots = pipe.cfg.do_robots;
        if !pr.valid {
            pipe.cfg.do_robots = false;
        }
        pipe.process::<B>(px, stride, pr.prior, tipped);
        pipe.cfg.no_prior = user_no_prior;
        pipe.cfg.do_robots = user_do_robots;
        let mut r = pipe.result.clone();
        let gcfg = if pipe.cfg.do_goal { Some(pipe.cfg.goal.clone()) } else { None };
        drop(pipe);
        r.prior_valid = pr.valid;
        r.goal = GoalOut::default();
        if let Some(gc) = gcfg {
            // the goal needs the pose: without a prior the frame counts as blind
            let meas = if pr.valid && !user_no_prior {
                lock(&self.goal_dets[cam]).measure::<B>(px, stride, pr.prior, pr.sigma, &gc)
            } else {
                crate::goal::GoalMeas { ran: true, reason: crate::goal::R_NO_PRIOR, ..Default::default() }
            };
            let mut f = lock(&self.goal_filter);
            f.push(pr.t, if meas.valid { Some(meas.tilt_deg) } else { None });
            r.goal = GoalOut { meas, filt: f.st };
        }
        r
    }

    /// The goal detector of a camera (debug views, host tools).
    pub fn with_goal<R>(&self, cam: usize, f: impl FnOnce(&mut GoalDetector) -> R) -> R {
        f(&mut lock(&self.goal_dets[cam]))
    }

    /// Job 2 of a frame: AprilTags and the pose fix. Predicts the tags from the pose when it is known; searches the whole
    /// picture when it is not (or when the pose is lost).
    pub fn tags<const B: usize>(&self, cam: usize, px: &[u8], stride: usize, use_localizer: bool) -> FrameResult {
        let mut res = FrameResult::default();
        let cfg = lock(&self.cfg).clone();
        if !cfg.do_tags {
            return res;
        }
        let pr = lock(&self.priors)[cam];
        let mut tipped = *lock(&self.tipped);
        let t0 = std::time::Instant::now();
        let t = pr.t;
        let mut pose = None;
        let mut tags = Vec::new();
        let mut method = 0u8;
        let mut prof = [0f32; 8];
        let mut global_us = 0.0f32;
        let predict_ok = pr.valid && cfg.tag_mode != 1;
        if predict_ok {
            let mut tf = lock(&self.tagfs[cam]);
            tf.sigma_in = pr.sigma;
            tf.no_backoff = cfg.tag_no_backoff;
            let (tg, ps) = tf.run::<B>(&self.cams[cam].read().unwrap(), px, stride, pr.prior, tipped);
            prof = tf.prof;
            if ps.is_some() {
                method = 1;
            }
            tags = tg;
            pose = ps;
            // A near-only fix otherwise suppresses global search indefinitely in AUTO.
            // Recheck the far placard directly at the fitted pose, then refit both rows.
            if cfg.tag_mode == 0 && tags.iter().any(|d| d.used && (34..=37).contains(&d.id))
                && !tags.iter().any(|d| d.used && (30..=33).contains(&d.id)) {
                if let Some(p) = &pose {
                    let gs = lock(&self.globals[cam]);
                    let camera = self.cams[cam].read().unwrap();
                    let extra = gs.complete_by_pose::<B>(&camera, px, stride, &tags, p, tipped, true);
                    if !extra.is_empty() {
                        let mut joint = tags.clone();
                        joint.extend(extra);
                        if let Some(fit) = tf.solve(&camera, pr.prior, &mut joint, tipped) {
                            if fit.n_tags > p.n_tags && fit.rms_px <= p.rms_px.max(3.0) {
                                tags = joint;
                                pose = Some(fit);
                            }
                        }
                    }
                }
            }
        }
        let since_fix = t - lock(&self.last_cam_fix_t)[cam];
        let want_global = cfg.tag_mode == 1 || (cfg.tag_mode == 0 && (!pr.valid || (pose.is_none() && since_fix > 1.0)));
        if want_global && (cfg.tag_mode == 1 || t - lock(&self.last_global_t)[cam] >= 0.12) {
            lock(&self.last_global_t)[cam] = t;
            let g = lock(&self.globals[cam]).run::<B>(&self.cams[cam].read().unwrap(), px, stride);
            global_us = g.us;
            res.tag_blobs = g.blobs;
            res.cands = g.cands;
            if g.pose.is_some() {
                pose = g.pose.clone();
                tags = g.tags;
                tipped = g.tipped;
                method = 2;
            } else if pose.is_none() {
                tags = g.tags;
            }
        }
        // per-tag individual poses (debug)
        if method == 1 {
            if let Some(p) = &pose {
                let gs = lock(&self.globals[cam]);
                for d in tags.iter_mut() {
                    if let Some(sp) = gs.single_pose(&self.cams[cam].read().unwrap(), d, tipped, Some([p.x, p.y, p.th])) {
                        d.pose = [sp[0] as f32, sp[1] as f32, sp[2] as f32, sp[3] as f32];
                        d.pose_ok = true;
                    }
                }
            }
        }
        if let Some(p) = &pose {
            lock(&self.last_cam_fix_t)[cam] = t;
            if method == 2 {
                *lock(&self.tipped) = tipped;
            }
            if use_localizer {
                let fixpose = Pose { x: p.x, y: p.y, th: p.th };
                *lock(&self.last_fix) = Some(Fix { pose: fixpose, t });
                let mut fc = lock(&self.fix_count);
                *fc += 1;
                if cfg.no_odom {
                    *lock(&self.est) = Est { pose: fixpose, sigma_in: p.sx.max(p.sy) as f64 + 0.5, fixes: *fc, valid: true, tipped };
                } else {
                    let mut loc = lock(&self.loc);
                    if method == 2 && pr.sigma > 3.0 {
                        loc.force(pr.odom, p);
                    } else {
                        loc.update(pr.odom, p);
                    }
                    *lock(&self.est) = Est {
                        pose: Pose { x: pr.odom.x + loc.off[0], y: pr.odom.y + loc.off[1], th: pr.odom.th + loc.off[2] },
                        sigma_in: loc.sigma_in,
                        fixes: loc.fixes,
                        valid: true,
                        tipped,
                    };
                }
            }
        }
        let us = t0.elapsed().as_secs_f32() * 1e6;
        res.tags = tags;
        res.pose = pose;
        res.tag_method = method;
        res.prior_valid = pr.valid;
        res.timing.tags_us = us;
        res.timing.total_us = us;
        res.timing.prof[13..18].copy_from_slice(&prof[0..5]);
        res.timing.prof[18] = prof[5];
        res.timing.prof[19] = prof[6];
        res.timing.prof[23] = global_us;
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
        self.begin_with_prior(cam, prior, sigma, true);
        let mut r = self.vision::<B>(cam, px, stride);
        merge_tags(&mut r, self.tags::<B>(cam, px, stride, false));
        r
    }

    /// The lattice cells' decisions of the last frame of this camera (source pixels + class), and the cell size in pixels.
    pub fn debug_cells(&self, cam: usize, include_floor: bool, cap: usize, out: &mut Vec<[f32; 3]>) -> f32 {
        lock(&self.pipes[cam]).debug_cells(include_floor, cap, out)
    }
}

pub fn merge_tags(r: &mut FrameResult, t: FrameResult) {
    r.tags = t.tags;
    r.pose = t.pose;
    r.cands = t.cands;
    r.tag_method = t.tag_method;
    r.tag_blobs = t.tag_blobs;
    r.timing.tags_us = t.timing.tags_us;
    r.timing.total_us += t.timing.total_us;
    for k in 13..20 {
        r.timing.prof[k] = t.timing.prof[k];
    }
    r.timing.prof[23] = t.timing.prof[23];
}

/// Flat encoding of a frame result for the Java side / the viewer. Layout (doubles):
/// [0] version, [1] status, [2] n balls, [3] n robots, [4] n tags, [5] pose valid, [6..14] timing (total, spans, gather,
/// balls, robots, tags [us], active cells, grid cells), [16..20] tag pose x y th rms_px, [20..23] its sigma x y th,
/// [23] tags used, [24..27] localizer estimate x y th, [27] localizer sigma [in], [28] fixes.
/// then balls at 32 (12 doubles each, max 32), robots at 416 (48 each, max 8), tags at 800 (20 each, max 16),
/// profiler slots at 1100 (24),
/// camera-relative positions: balls at 1200 (forward, left; 2 each), robots at 1264 (forward, left, distance; 3 each),
/// tag individual poses at 1336 (x, y, heading, rms px, valid; 5 each, max 16 -> 1416),
/// tag-search candidates at 1416 (status, id, ham, 8 corner coordinates; 11 each, max 12 -> 1548),
/// [1560] tag method (0 none, 1 predicted, 2 whole-picture search), [1561] candidate count, [1562] blobs examined,
/// [1563] prior valid, [1564] est valid, [1565] tipped bits (red 1, blue 2), [1566] camera yaw (deg).
pub fn encode(res: &FrameResult, est: &Est, cam: &Cam, out: &mut [f64]) {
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
    let (cy, sy) = (cam.yaw.cos(), cam.yaw.sin());
    let rel = |rx: f64, ry: f64| -> (f64, f64) {
        let (dx, dy) = (rx - cam.pos[0], ry - cam.pos[1]);
        (dx * cy + dy * sy, -dx * sy + dy * cy)
    };
    for (i, b) in res.balls.iter().take(32).enumerate() {
        let o = 32 + i * 12;
        out[o..o + 12].copy_from_slice(&[b.u as f64, b.v as f64, b.rad_px as f64, b.range as f64, b.rx as f64, b.ry as f64, b.fx as f64, b.fy as f64, b.n_cluster as f64, b.area as f64, b.c as f64, b.r as f64]);
        let (f, l) = rel(b.rx as f64, b.ry as f64);
        out[1200 + 2 * i] = f;
        out[1201 + 2 * i] = l;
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
        let (f, l) = rel(r.rx as f64, r.ry as f64);
        out[1264 + 3 * i] = f;
        out[1265 + 3 * i] = l;
        out[1266 + 3 * i] = f.hypot(l);
    }
    for (i, t) in res.tags.iter().take(16).enumerate() {
        let o = 800 + i * 20;
        out[o..o + 4].copy_from_slice(&[t.id as f64, t.ham as f64, t.rot as f64, t.used as u8 as f64]);
        for k in 0..4 {
            out[o + 4 + 2 * k] = t.corners[k][0] as f64;
            out[o + 5 + 2 * k] = t.corners[k][1] as f64;
        }
        out[o + 12..o + 17].copy_from_slice(&[t.centre[0] as f64, t.centre[1] as f64, t.contrast as f64, t.off_x as f64, t.off_y as f64]);
        let q = 1336 + i * 5;
        out[q..q + 5].copy_from_slice(&[t.pose[0] as f64, t.pose[1] as f64, t.pose[2] as f64, t.pose[3] as f64, t.pose_ok as u8 as f64]);
    }
    for (i, c) in res.cands.iter().take(12).enumerate() {
        let o = 1416 + i * 11;
        out[o] = c.status as f64;
        out[o + 1] = c.id as f64;
        out[o + 2] = c.ham as f64;
        for k in 0..4 {
            out[o + 3 + 2 * k] = c.corners[k][0] as f64;
            out[o + 4 + 2 * k] = c.corners[k][1] as f64;
        }
    }
    out[1560] = res.tag_method as f64;
    out[1561] = res.cands.len().min(12) as f64;
    out[1562] = res.tag_blobs as f64;
    out[1563] = res.prior_valid as u8 as f64;
    out[1564] = est.valid as u8 as f64;
    out[1565] = est.tipped[0] as u8 as f64 + 2.0 * est.tipped[1] as u8 as f64;
    out[1566] = cam.yaw.to_degrees();
    encode_goal(&res.goal, out);
}

/// Goal slots: [1567] measured this frame (1 ran, 0 not run), [1568] valid, [1569] angle deg, [1570] cost, [1571] contrast,
/// [1572] our-colour cells, [1573] visible share, [1574] reason (goal.rs R_*), [1575] us, [1576] grid step deg,
/// [1577..1579] alignment shift az / el deg; filter after this frame: [1580] newest frame time, [1581] time of the newest
/// valid angle, [1582] that angle, [1583] rate deg/s (NaN = none), [1584] rate ok, [1585] side (-1 / 0 / +1), [1586] TIPs,
/// [1587] time of the last TIP (NaN = none), [1588] false (rate-rule) TIPs; [1600..1648] fitted outline in source pixels
/// (2 CELLs x 12 points x (u, v), NaN = unused).
pub fn encode_goal(g: &GoalOut, out: &mut [f64]) {
    let m = &g.meas;
    let f = &g.filt;
    out[1567] = m.ran as u8 as f64;
    out[1568] = m.valid as u8 as f64;
    out[1569] = m.tilt_deg;
    out[1570] = m.cost;
    out[1571] = m.contrast;
    out[1572] = m.n_ours as f64;
    out[1573] = m.visible;
    out[1574] = m.reason as f64;
    out[1575] = m.us as f64;
    out[1576] = m.step_deg as f64;
    out[1577] = m.shift_deg[0] as f64;
    out[1578] = m.shift_deg[1] as f64;
    out[1580] = f.t;
    out[1581] = f.t_valid;
    out[1582] = f.tilt_deg;
    out[1583] = f.rate_dps;
    out[1584] = f.rate_ok as u8 as f64;
    out[1585] = f.side as f64;
    out[1586] = f.tips as f64;
    out[1587] = f.t_tip;
    out[1588] = f.false_tips as f64;
    for k in 0..2 {
        for j in 0..12 {
            let o = 1600 + k * 24 + 2 * j;
            out[o] = m.outline[k][j][0] as f64;
            out[o + 1] = m.outline[k][j][1] as f64;
        }
    }
}
