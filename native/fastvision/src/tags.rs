//! AprilTag (tag36h11) detection by prediction and verification, and robot pose from the tags.
//!
//! The 16 tags and their positions are known, and the robot has a pose prior. For every tag cluster that should be
//! visible, the part of the image around it is resampled (through the lens model, using the prior pose) into a
//! rectified, metric patch of the tag plane. In that patch the tags are plain squares of a known size, so they are found
//! with a threshold + one component pass, decoded against only the 16 codes, and their corners come out in plane
//! coordinates. No quad fitting over the whole image, no lens undistortion of the whole frame, nothing outside the
//! windows is read. The corners then give the robot pose by a 3-DOF (x, y, heading) least squares on the viewing rays.

use crate::geom::*;
use crate::tagdb::*;

#[derive(Clone, Debug, Default)]
pub struct TagDet {
    pub id: u8,
    pub ham: u8,
    pub rot: u8,
    /// corners of the printed tag (TL, TR, BR, BL as printed), source pixels
    pub corners: [[f32; 2]; 4],
    pub centre: [f32; 2],
    pub contrast: f32,
    /// measured tag centre minus predicted, in the tag plane [in] (x right, y up of the printed tag)
    pub off_x: f32,
    pub off_y: f32,
    pub used: bool,
    /// the robot pose this tag ALONE gives [x, y, heading, rms px] (debug), valid when pose_ok
    pub pose: [f32; 4],
    pub pose_ok: bool,
}

#[derive(Clone, Debug, Default)]
pub struct PoseEst {
    pub x: f64,
    pub y: f64,
    pub th: f64,
    pub n_tags: u8,
    pub rms_px: f32,
    pub sx: f32,
    pub sy: f32,
    pub sth: f32,
}

pub struct TagFinder {
    pub db: TagDb,
    sets: Vec<Vec<Tag>>,
    pub px_per_in: f64,
    pub margin_in: f64,
    /// pose uncertainty [in]: sets the search margin around each predicted cluster (set by the pipeline every frame)
    pub sigma_in: f64,
    pub max_ham: u32,
    pub min_edge_px: f64,
    /// frames since a tag of each hive was last decoded under the assumed state; the other state is only tried when this
    /// is large (a failed search under the wrong state costs as much as a successful one)
    since_ok: [u32; 2],
    /// back-off per cluster: a cluster that is predicted visible but does not decode (hidden, too oblique, too small)
    /// is skipped for 1, 3, then 7 frames instead of paying for a patch every frame
    skip: [u8; 4],
    streak: [u8; 4],
    /// benchmark switch: never back off, so a frame that does not decode costs the same every time
    pub no_backoff: bool,
    patch: Vec<u8>,
    lat: Vec<(f32, f32)>,
    /// per frame, us: [lattice, resample, threshold+components, decode, pose solve, clusters tried (n), patch pixels (n)]
    pub prof: [f32; 8],
}

const LAT: usize = 8; // lattice step [patch px]

impl TagFinder {
    pub fn new(_cam: &Cam) -> TagFinder {
        let mut sets = Vec::new();
        for s in 0..4 {
            sets.push(tags([s & 1 == 1, s & 2 == 2]));
        }
        TagFinder { db: TagDb::new(), sets, px_per_in: 6.5, margin_in: 3.2, sigma_in: 2.0, max_ham: 5, min_edge_px: 15.0, since_ok: [999, 999], skip: [0; 4], streak: [0; 4], no_backoff: false, patch: Vec::new(), lat: Vec::new(), prof: [0.0; 8] }
    }

    pub fn run<const B: usize>(&mut self, cam: &Cam, px: &[u8], stride: usize, prior: Pose, tipped: [bool; 2]) -> (Vec<TagDet>, Option<PoseEst>) {
        let mut dets: Vec<TagDet> = Vec::new();
        self.prof = [0.0; 8];
        let cam_f = prior.to_field(cam.pos);
        let mut active = [true; 4];
        for cl in 0..4 {
            if self.skip[cl] > 0 {
                self.skip[cl] -= 1;
                active[cl] = false;
            }
        }
        let mut tried = [false; 4];
        // per hive try the given state first, then the other one if nothing decoded
        for hive in 0..2 {
            let mut found = false;
            self.since_ok[hive] = self.since_ok[hive].saturating_add(1);
            let attempts = if self.since_ok[hive] > 12 { 2 } else { 1 };
            for attempt in 0..attempts {
                let tp = if attempt == 0 { tipped[hive] } else { !tipped[hive] };
                let mut st = tipped;
                st[hive] = tp;
                let set_idx = st[0] as usize + 2 * st[1] as usize;
                let set = self.sets[set_idx].clone();
                for cl in 0..4 {
                    let cluster = &set[cl * 4..cl * 4 + 4];
                    // cluster belongs to hive 0 (red, x < 0) or 1 (blue, x > 0)
                    if (cluster[0].c[0] > 0.0) as usize != hive || !active[cl] {
                        continue;
                    }
                    let mut n_new = 0;
                    // search margin from the pose uncertainty; one wider retry only when the pose is poorly known
                    let base = (1.2 + 1.7 * self.sigma_in).clamp(self.margin_in.min(2.0), 7.0);
                    let tries = if self.sigma_in > 4.0 { 2 } else { 1 };
                    for margin_k in 0..tries {
                        let margin = if margin_k == 0 { base } else { 2.2 * base };
                        let ppi = if margin_k == 0 { self.px_per_in } else { self.px_per_in * 0.7 };
                        if let Some(found_here) = self.cluster::<B>(cam, px, stride, prior, cam_f, cluster, margin, ppi) {
                            tried[cl] = true;
                            n_new = found_here.len();
                            dets.extend(found_here);
                            if n_new > 0 {
                                break;
                            }
                        }
                    }
                    if n_new > 0 {
                        found = true;
                    }
                }
                if found {
                    self.since_ok[hive] = 0;
                    break;
                }
            }
        }
        let base = &self.sets[0];
        for cl in 0..4 {
            if !tried[cl] {
                continue;
            }
            let ok = dets.iter().any(|d| base[cl * 4..cl * 4 + 4].iter().any(|t| t.id == d.id));
            if ok {
                self.streak[cl] = 0;
            } else {
                self.streak[cl] = (self.streak[cl] + 1).min(3);
                self.skip[cl] = if self.no_backoff { 0 } else { (1u8 << self.streak[cl]) - 1 };
            }
        }
        let t_solve = std::time::Instant::now();
        let pose = self.solve(cam, prior, &mut dets, tipped);
        self.prof[4] = t_solve.elapsed().as_secs_f32() * 1e6;
        (dets, pose)
    }

    /// Detect the tags of one cluster. None = the cluster cannot be seen (facing away / off image / too small).
    fn cluster<const B: usize>(&mut self, cam: &Cam, px: &[u8], stride: usize, prior: Pose, cam_f: V3, cl: &[Tag], margin: f64, ppi: f64) -> Option<Vec<TagDet>> {
        let t0 = &cl[0];
        let cc = [(cl[0].c[0] + cl[3].c[0]) * 0.5, t0.c[1], t0.c[2]];
        // visibility: facing, size, inside the image
        let to_cam = sub(cam_f, cc);
        let dist = norm(to_cam);
        if dot(to_cam, t0.n) < 0.3 * dist {
            return None;
        }
        let (w, h) = (cam.lens.w as f64, cam.lens.h as f64);
        let mut inside = 0;
        for t in cl {
            let rb = prior.to_robot(t.c);
            if let Some((u, v)) = cam.project(rb) {
                if u > 4.0 && v > 4.0 && u < w - 4.0 && v < h - 4.0 {
                    inside += 1;
                }
            }
        }
        if inside == 0 {
            return None;
        }
        // projected edge of the middle tag
        let a = cam.project(prior.to_robot(cl[1].point(-1.0, 0.0)))?;
        let b = cam.project(prior.to_robot(cl[1].point(1.0, 0.0)))?;
        let edge = (a.0 - b.0).hypot(a.1 - b.1);
        if edge < self.min_edge_px {
            return None;
        }
        // patch scale matched to the image: about 1.1 patch px per source px, never below 5 or above ppi
        let ppi = (edge / TAG_IN * 1.1).min(ppi).max(3.5);
        // patch geometry: x along the cluster's right axis, y down the printed tag
        let half_w = 8.5 + margin; // 17 in wide cluster
        let half_h = 0.5 * TAG_IN + margin;
        let pw = ((2.0 * half_w * ppi) as usize / LAT + 1) * LAT;
        let ph = ((2.0 * half_h * ppi) as usize / LAT + 1) * LAT;
        let (sx, sy) = (2.0 * half_w / pw as f64, 2.0 * half_h / ph as f64); // in per patch px
        let (lw, lh) = (pw / LAT + 2, ph / LAT + 2);
        let t_lat = std::time::Instant::now();
        self.prof[5] += 1.0;
        self.prof[6] += (pw * ph) as f32;
        self.lat.clear();
        let mut any = false;
        for j in 0..lh {
            for i in 0..lw {
                let x = (i * LAT) as f64 * sx - half_w;
                let y = (j * LAT) as f64 * sy - half_h;
                let pf = add(cc, sub(mul(t0.right, x), mul(t0.up, y)));
                match cam.project(prior.to_robot(pf)) {
                    Some((u, v)) => {
                        self.lat.push((u as f32, v as f32));
                        any = true;
                    }
                    None => self.lat.push((f32::NAN, f32::NAN)),
                }
            }
        }
        self.prof[0] += t_lat.elapsed().as_secs_f32() * 1e6;
        if !any {
            return None;
        }
        let t_res = std::time::Instant::now();
        // resample
        self.patch.clear();
        self.patch.resize(pw * ph, 0);
        let (wi, hi) = (cam.lens.w as i64, cam.lens.h as i64);
        let mut valid = 0usize;
        // The mapping patch pixel -> source pixel is smooth: inside each 8 x 8 lattice block it is bilinear, so walk it
        // incrementally (one add per pixel) instead of re-interpolating the lattice for every pixel.
        let (umax, vmax) = ((wi - 1) as f32 - 0.5, (hi - 1) as f32 - 0.5);
        let inv_lat = 1.0 / LAT as f32;
        let bytes = px.len();
        for lj in 0..ph / LAT {
            for jj in 0..LAT {
                let j = lj * LAT + jj;
                let fj = jj as f32 * inv_lat;
                let row_out = &mut self.patch[j * pw..(j + 1) * pw];
                for li in 0..pw / LAT {
                    let p00 = self.lat[lj * lw + li];
                    let p10 = self.lat[lj * lw + li + 1];
                    let p01 = self.lat[(lj + 1) * lw + li];
                    let p11 = self.lat[(lj + 1) * lw + li + 1];
                    let (ul, vl) = (p00.0 + (p01.0 - p00.0) * fj, p00.1 + (p01.1 - p00.1) * fj);
                    let (ur, vr) = (p10.0 + (p11.0 - p10.0) * fj, p10.1 + (p11.1 - p10.1) * fj);
                    let (du, dv) = ((ur - ul) * inv_lat, (vr - vl) * inv_lat);
                    let (mut u, mut v) = (ul, vl);
                    for ii in 0..LAT {
                        if u >= 0.5 && v >= 0.5 && u < umax && v < vmax {
                            let (fu0, fv0) = (u - 0.5, v - 0.5);
                            let (u0, v0) = (fu0 as usize, fv0 as usize);
                            let (fu, fv) = (fu0 - u0 as f32, fv0 - v0 as f32);
                            let o = v0 * stride + u0 * B + 1;
                            // o + stride + B < bytes: u0 + 1 <= w - 1, v0 + 1 <= h - 1 by the bounds above
                            debug_assert!(o + stride + B < bytes);
                            let (a, b, c, d) = (px[o] as f32, px[o + B] as f32, px[o + stride] as f32, px[o + stride + B] as f32);
                            let top = a + (b - a) * fu;
                            let bot = c + (d - c) * fu;
                            row_out[li * LAT + ii] = (top + (bot - top) * fv) as u8;
                            valid += 1;
                        }
                        u += du;
                        v += dv;
                    }
                }
            }
        }
        self.prof[1] += t_res.elapsed().as_secs_f32() * 1e6;
        if valid < pw * ph / 2 {
            return Some(Vec::new());
        }
        let (dets, post_us, total_us) = self.find_in_patch(&cl[0], cc, prior, cam, pw, ph, sx, sy, half_w, half_h);
        self.prof[2] += total_us - post_us;
        self.prof[3] += post_us;
        Some(dets)
    }

    fn find_in_patch(&self, t0: &Tag, cc: V3, prior: Pose, cam: &Cam, pw: usize, ph: usize, sx: f64, sy: f64, half_w: f64, half_h: f64) -> (Vec<TagDet>, f32, f32) {
        let t_all = std::time::Instant::now();
        let post = std::cell::Cell::new(0.0f32);
        struct Lap<'a>(&'a std::cell::Cell<f32>, std::time::Instant);
        impl Drop for Lap<'_> {
            fn drop(&mut self) {
                self.0.set(self.0.get() + self.1.elapsed().as_secs_f32() * 1e6);
            }
        }
        let p = &self.patch;
        // threshold from the 5th / 95th percentile
        let mut hist = [0u32; 256];
        for &v in p.iter() {
            hist[v as usize] += 1;
        }
        let tot = (pw * ph) as u32;
        let pct = |q: f64| -> i32 {
            let target = (tot as f64 * q) as u32;
            let mut acc = 0;
            for (i, &h) in hist.iter().enumerate() {
                acc += h;
                if acc >= target {
                    return i as i32;
                }
            }
            255
        };
        let (lo, hi) = (pct(0.04), pct(0.96));
        if hi - lo < 40 {
            return (Vec::new(), 0.0, t_all.elapsed().as_secs_f32() * 1e6);
        }
        let thr = ((lo + hi) / 2) as u8;
        // dark components (4-connected), iterative fill
        let mut label = vec![0u32; pw * ph];
        let mut stack: Vec<u32> = Vec::new();
        let mut out = Vec::new();
        let tag_px = TAG_IN / sx; // expected tag edge in patch px
        let mut next = 1u32;
        for start in 0..pw * ph {
            if p[start] >= thr || label[start] != 0 {
                continue;
            }
            // flood
            let mut pix: Vec<u32> = Vec::new();
            label[start] = next;
            stack.push(start as u32);
            let (mut x0, mut x1, mut y0, mut y1) = (pw, 0usize, ph, 0usize);
            let mut too_big = false;
            while let Some(s) = stack.pop() {
                let s = s as usize;
                let (x, y) = (s % pw, s / pw);
                x0 = x0.min(x);
                x1 = x1.max(x);
                y0 = y0.min(y);
                y1 = y1.max(y);
                if !too_big {
                    pix.push(s as u32);
                    if pix.len() > (3.0 * tag_px * tag_px) as usize {
                        too_big = true;
                        pix.clear();
                    }
                }
                let mut push = |n: usize| {
                    if p[n] < thr && label[n] == 0 {
                        label[n] = next;
                        stack.push(n as u32);
                    }
                };
                if x > 0 {
                    push(s - 1);
                }
                if x + 1 < pw {
                    push(s + 1);
                }
                if y > 0 {
                    push(s - pw);
                }
                if y + 1 < ph {
                    push(s + pw);
                }
            }
            next += 1;
            if too_big {
                continue;
            }
            let _lap = Lap(&post, std::time::Instant::now());
            let (bw, bh) = ((x1 - x0 + 1) as f64, (y1 - y0 + 1) as f64);
            // a tag's border seen with a rotation up to ~30 deg: bbox up to 1.4 x the edge
            if bw < 0.55 * tag_px || bh < 0.55 * tag_px || bw > 1.5 * tag_px || bh > 1.5 * tag_px {
                continue;
            }
            if (pix.len() as f64) < 0.22 * tag_px * tag_px {
                continue;
            }
            // min-area rectangle by rotation search (the patch is metric: the tag is a square)
            let (mut best_a, mut best_area, mut bb) = (0.0f64, f64::INFINITY, (0.0, 0.0, 0.0, 0.0));
            let mut a = -45.0f64;
            while a < 45.0 {
                let (s, c) = a.to_radians().sin_cos();
                let (mut u0, mut u1, mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
                for &q in pix.iter().step_by(2) {
                    let (x, y) = ((q as usize % pw) as f64 + 0.5, (q as usize / pw) as f64 + 0.5);
                    let (u, v) = (c * x + s * y, -s * x + c * y);
                    u0 = u0.min(u);
                    u1 = u1.max(u);
                    v0 = v0.min(v);
                    v1 = v1.max(v);
                }
                let area = (u1 - u0) * (v1 - v0);
                if area < best_area {
                    best_area = area;
                    best_a = a;
                    bb = (u0, u1, v0, v1);
                }
                a += 2.0;
            }
            // refine +-2 deg
            let mut a = best_a - 2.0;
            while a <= best_a + 2.0 {
                let (s, c) = a.to_radians().sin_cos();
                let (mut u0, mut u1, mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
                for &q in pix.iter() {
                    let (x, y) = ((q as usize % pw) as f64 + 0.5, (q as usize / pw) as f64 + 0.5);
                    let (u, v) = (c * x + s * y, -s * x + c * y);
                    u0 = u0.min(u);
                    u1 = u1.max(u);
                    v0 = v0.min(v);
                    v1 = v1.max(v);
                }
                let area = (u1 - u0) * (v1 - v0);
                if area < best_area {
                    best_area = area;
                    best_a = a;
                    bb = (u0, u1, v0, v1);
                }
                a += 0.5;
            }
            let (u0, u1, v0, v1) = bb;
            let (ew, eh) = (u1 - u0, v1 - v0);
            if (ew - eh).abs() > 0.3 * ew.max(eh) || ew.max(eh) < 0.6 * tag_px || ew.max(eh) > 1.4 * tag_px {
                continue;
            }
            // decode on the fitted square
            let size = 0.5 * (ew + eh);
            let (s, c) = best_a.to_radians().sin_cos();
            let (cu, cv) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
            // sample module centres; patch coords of a rotated-frame offset (du, dv) from the centre
            let to_patch = |du: f64, dv: f64| -> (f64, f64) {
                let (u, v) = (cu + du, cv + dv);
                (c * u - s * v, s * u + c * v)
            };
            let sample = |x: f64, y: f64| -> f64 {
                let (x, y) = (x - 0.5, y - 0.5);
                let (xi, yi) = (x.floor(), y.floor());
                if xi < 0.0 || yi < 0.0 || xi as usize + 1 >= pw || yi as usize + 1 >= ph {
                    return -1.0;
                }
                let (fx, fy) = (x - xi, y - yi);
                let o = yi as usize * pw + xi as usize;
                (1.0 - fy) * ((1.0 - fx) * p[o] as f64 + fx * p[o + 1] as f64) + fy * ((1.0 - fx) * p[o + pw] as f64 + fx * p[o + pw + 1] as f64)
            };
            let m = size / 8.0;
            let mut code = 0u64;
            let mut ok = true;
            let (mut wsum, mut bsum) = (0.0, 0.0);
            for i in 0..36 {
                let (mx, my) = (BIT_X_V[i] as f64, BIT_Y_V[i] as f64);
                let (x, y) = to_patch((mx + 0.5 - 4.0) * m, (my + 0.5 - 4.0) * m);
                let v = sample(x, y);
                if v < 0.0 {
                    ok = false;
                    break;
                }
                code = (code << 1) | (v > thr as f64) as u64;
                if v > thr as f64 {
                    wsum += v;
                } else {
                    bsum += v;
                }
            }
            if !ok {
                continue;
            }
            // best id and rotation
            let (mut bk, mut br, mut bh_) = (0usize, 0usize, 99u32);
            for k in 0..16 {
                for r in 0..4 {
                    let hd = hamming(code, self.db.rot_code[k][r]);
                    if hd < bh_ {
                        bh_ = hd;
                        bk = k;
                        br = r;
                    }
                }
            }
            if bh_ > self.max_ham {
                continue;
            }
            // corners: view corner (vx, vy) -> printed tag corner (bx, by) by the decoded rotation
            let view = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
            let mut corners_view = [(0.0, 0.0); 4];
            for (i, (vx, vy)) in view.iter().enumerate() {
                corners_view[i] = to_patch(vx * size * 0.5, vy * size * 0.5);
            }
            // printed corner order TL, TR, BR, BL: find which view corner shows each
            let mut corners_px = [[0f32; 2]; 4];
            let mut plane = [[0f64; 2]; 4]; // patch coords of the printed corners
            for (ci, (bx, by)) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].iter().enumerate() {
                // view corner for printed corner: invert rotation
                let (vx, vy) = match br {
                    0 => (*bx, *by),
                    1 => (-*by, *bx), // r=1: tag(bx,by) = (vy, -vx) -> vx = -by, vy = bx
                    2 => (-*bx, -*by),
                    _ => (*by, -*bx),
                };
                let idx = view.iter().position(|q| q.0 == vx && q.1 == vy).unwrap();
                plane[ci] = [corners_view[idx].0, corners_view[idx].1];
            }
            let id = self.db.ids[bk];
            // find the printed tag definition (hive state is given by `t0`'s set; match by id)
            let mut det = TagDet { id, ham: bh_ as u8, rot: br as u8, contrast: ((wsum / 18.0f64.max(1.0)) - (bsum / 18.0f64.max(1.0))) as f32, ..Default::default() };
            let mut ctr = [0f64; 2];
            for ci in 0..4 {
                // patch point -> field point on the cluster plane -> pixel (prior camera)
                let (px_, py_) = (plane[ci][0], plane[ci][1]);
                let x = px_ * sx - half_w;
                let y = py_ * sy - half_h;
                let pf = add(cc, sub(mul(t0.right, x), mul(t0.up, y)));
                if let Some((u, v)) = cam.project(prior.to_robot(pf)) {
                    corners_px[ci] = [u as f32, v as f32];
                } else {
                    ok = false;
                }
                ctr[0] += x / 4.0;
                ctr[1] += y / 4.0;
            }
            if !ok {
                continue;
            }
            det.corners = corners_px;
            det.centre = [(corners_px[0][0] + corners_px[2][0]) * 0.5, (corners_px[0][1] + corners_px[2][1]) * 0.5];
            // offset of the measured tag centre from the predicted one (needs the tag's own position: filled in solve)
            det.off_x = ctr[0] as f32;
            det.off_y = ctr[1] as f32;
            out.push((det, plane));
            let _ = prior;
        }
        // one detection per id (best Hamming)
        out.sort_by_key(|(d, _)| (d.id, d.ham));
        out.dedup_by_key(|(d, _)| d.id);
        // keep the plane coordinates for the solver through the corners in pixels; solver recomputes rays from pixels
        let v: Vec<TagDet> = out.into_iter().map(|(d, _)| d).collect();
        (v, post.get(), t_all.elapsed().as_secs_f32() * 1e6)
    }

    // ------------------------------------------------------------------ pose
    pub(crate) fn solve(&self, cam: &Cam, prior: Pose, dets: &mut Vec<TagDet>, tipped: [bool; 2]) -> Option<PoseEst> {
        if dets.is_empty() {
            return None;
        }
        // measured directions in the robot frame (through the prior camera, then pixel -> ray: exact inverse of project)
        struct Obs {
            q: V3,
            d: V3,
            tag: usize,
        }
        let mut obs: Vec<Obs> = Vec::new();
        for (ti, d) in dets.iter().enumerate() {
            // locate the printed tag in either state of its hive
            let (tg, _) = match self.lookup(d.id, tipped) {
                Some(x) => x,
                None => continue,
            };
            let cs = tg.corners();
            for k in 0..4 {
                let ray = cam.ray(d.corners[k][0] as f64, d.corners[k][1] as f64);
                obs.push(Obs { q: cs[k], d: ray, tag: ti });
            }
        }
        if obs.len() < 4 {
            return None;
        }
        let mut x = [prior.x, prior.y, prior.th];
        let prior_x = x;
        let res = |x: &[f64; 3], o: &Obs| -> V3 {
            let pose = Pose { x: x[0], y: x[1], th: x[2] };
            let pr = sub(pose.to_robot(o.q), cam.pos);
            let dp = unit(pr);
            sub(dp, o.d)
        };
        let mut keep: Vec<bool> = vec![true; obs.len()];
        for round in 0..2 {
            for _it in 0..8 {
                // Gauss-Newton with numeric Jacobian + weak prior
                let mut jtj = [[0f64; 3]; 3];
                let mut jtr = [0f64; 3];
                let eps = [1e-3, 1e-3, 1e-4];
                for (i, o) in obs.iter().enumerate() {
                    if !keep[i] {
                        continue;
                    }
                    let r0 = res(&x, o);
                    let mut jc = [[0f64; 3]; 3];
                    for a in 0..3 {
                        let mut xp = x;
                        xp[a] += eps[a];
                        let r1 = res(&xp, o);
                        for k in 0..3 {
                            jc[k][a] = (r1[k] - r0[k]) / eps[a];
                        }
                    }
                    for k in 0..3 {
                        for a in 0..3 {
                            jtr[a] += jc[k][a] * r0[k];
                            for b in 0..3 {
                                jtj[a][b] += jc[k][a] * jc[k][b];
                            }
                        }
                    }
                }
                // prior: sigma 30 in, 25 deg, in angular-residual units (corner rays are ~1e-3 accurate)
                let wpr = [1e-8 / (30.0 * 30.0), 1e-8 / (30.0 * 30.0), 1e-8 / (0.44 * 0.44)];
                for a in 0..3 {
                    jtj[a][a] += wpr[a] + 1e-12;
                    jtr[a] += wpr[a] * (x[a] - prior_x[a]);
                }
                let dx = solve3(jtj, jtr);
                for a in 0..3 {
                    x[a] -= dx[a];
                }
                if dx[0].abs() < 1e-5 && dx[1].abs() < 1e-5 && dx[2].abs() < 1e-7 {
                    break;
                }
            }
            // residual in pixels; drop the worst tag if the fit is bad
            let f = cam.lens.f;
            let mut per_tag = vec![(0.0f64, 0usize); dets.len()];
            for (i, o) in obs.iter().enumerate() {
                if !keep[i] {
                    continue;
                }
                let r = res(&x, o);
                per_tag[o.tag].0 += (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]) * f * f;
                per_tag[o.tag].1 += 1;
            }
            let worst = per_tag.iter().enumerate().filter(|(_, p)| p.1 > 0).max_by(|a, b| (a.1 .0 / a.1 .1 as f64).partial_cmp(&(b.1 .0 / b.1 .1 as f64)).unwrap());
            if round == 0 {
                if let Some((wi, wp)) = worst {
                    let rms = (wp.0 / wp.1 as f64).sqrt();
                    let ntags = per_tag.iter().filter(|p| p.1 > 0).count();
                    if rms > 3.5 && ntags >= 2 {
                        for (i, o) in obs.iter().enumerate() {
                            if o.tag == wi {
                                keep[i] = false;
                            }
                        }
                        continue;
                    }
                }
            }
            break;
        }
        // statistics
        let f = cam.lens.f;
        let (mut ss, mut n) = (0.0, 0);
        let mut used = vec![false; dets.len()];
        for (i, o) in obs.iter().enumerate() {
            if keep[i] {
                let r = res(&x, o);
                ss += (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]) * f * f;
                n += 1;
                used[o.tag] = true;
            }
        }
        if n < 4 {
            return None;
        }
        for (i, d) in dets.iter_mut().enumerate() {
            d.used = used[i];
        }
        // covariance from the final Jacobian (angular residual sigma = 0.7 px / f)
        let mut jtj = [[0f64; 3]; 3];
        let eps = [1e-3, 1e-3, 1e-4];
        for (i, o) in obs.iter().enumerate() {
            if !keep[i] {
                continue;
            }
            let r0 = res(&x, o);
            let mut jc = [[0f64; 3]; 3];
            for a in 0..3 {
                let mut xp = x;
                xp[a] += eps[a];
                let r1 = res(&xp, o);
                for k in 0..3 {
                    jc[k][a] = (r1[k] - r0[k]) / eps[a];
                }
            }
            for k in 0..3 {
                for a in 0..3 {
                    for b in 0..3 {
                        jtj[a][b] += jc[k][a] * jc[k][b];
                    }
                }
            }
        }
        let sig = 0.7 / f;
        let inv = inv3(jtj);
        let sd = |a: usize| (inv[a][a].max(0.0)).sqrt() * sig;
        Some(PoseEst {
            x: x[0],
            y: x[1],
            th: wrap_pi(x[2]),
            n_tags: used.iter().filter(|u| **u).count() as u8,
            rms_px: (ss / n as f64).sqrt() as f32,
            sx: sd(0) as f32,
            sy: sd(1) as f32,
            sth: sd(2) as f32,
        })
    }

    fn lookup(&self, id: u8, tipped: [bool; 2]) -> Option<(Tag, usize)> {
        for (si, set) in self.sets.iter().enumerate() {
            let st = [si & 1 == 1, si & 2 == 2];
            for t in set {
                if t.id == id {
                    // the hive of this tag must be in this state
                    let hive = (t.c[0] > 0.0) as usize;
                    if st[hive] == tipped[hive] {
                        return Some((*t, si));
                    }
                }
            }
        }
        // state mismatch: the tag was found in the other state of its hive
        for (si, set) in self.sets.iter().enumerate() {
            for t in set {
                if t.id == id {
                    let hive = (t.c[0] > 0.0) as usize;
                    let st = [si & 1 == 1, si & 2 == 2];
                    if st[hive] != tipped[hive] {
                        return Some((*t, si));
                    }
                }
            }
        }
        None
    }
}

const BIT_X_V: [u8; 36] = crate::tagdata::BIT_X;
const BIT_Y_V: [u8; 36] = crate::tagdata::BIT_Y;

fn solve3(a: [[f64; 3]; 3], b: [f64; 3]) -> [f64; 3] {
    let inv = inv3(a);
    [
        inv[0][0] * b[0] + inv[0][1] * b[1] + inv[0][2] * b[2],
        inv[1][0] * b[0] + inv[1][1] * b[1] + inv[1][2] * b[2],
        inv[2][0] * b[0] + inv[2][1] * b[1] + inv[2][2] * b[2],
    ]
}

fn inv3(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if det.abs() < 1e-300 {
        return [[0.0; 3]; 3];
    }
    let d = 1.0 / det;
    [
        [(m[1][1] * m[2][2] - m[1][2] * m[2][1]) * d, (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * d, (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * d],
        [(m[1][2] * m[2][0] - m[1][0] * m[2][2]) * d, (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * d, (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * d],
        [(m[1][0] * m[2][1] - m[1][1] * m[2][0]) * d, (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * d, (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * d],
    ]
}
