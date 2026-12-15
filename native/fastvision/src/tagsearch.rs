//! Global AprilTag search: finds tag36h11 tags ANYWHERE in the picture (no pose prior) and solves the robot's field pose from
//! them. This is what lets the robot localise itself from the tags alone (at start, after being lost, or with no odometry).
//!
//! Pipeline (half-resolution grey image, only the tiles that can show a tag):
//!  1. tile min / max adaptive threshold -> dark mask;  2. connected dark components (run-length + union-find);
//!  3. candidate = a roughly square blob: convex hull -> 4 corners;  4. decode: the 4 corners are turned into viewing rays
//!     (lens model), a perspective map of the unit square onto them gives the 8 x 8 module centres, which are sampled in the
//!     FULL-resolution image and compared with the 16 BIOBUZZ codes in 4 rotations;
//!  5. pose: for every decoded tag the camera range follows from the known camera height and the elevation of the tag's ray,
//!     the heading is swept (36 seeds) and refined by Gauss-Newton on the corner rays; the tags that agree (both HIVE states
//!     are tried) are fitted together.

use crate::geom::*;
use crate::tagdata::{BIT_X, BIT_Y};
use crate::tagdb::*;
use crate::tags::{PoseEst, TagDet};

/// A square-ish blob that was tried as a tag (for the debug view).
#[derive(Clone, Debug, Default)]
pub struct Cand {
    pub corners: [[f32; 2]; 4], // full-resolution pixels, clockwise
    pub status: u8,             // 1 no code found, 2 decoded, 3 decoded but disagrees with the other tags
    pub id: i16,
    pub ham: u8,
}

#[derive(Default)]
pub struct GlobalResult {
    pub tags: Vec<TagDet>,
    pub pose: Option<PoseEst>,
    pub tipped: [bool; 2],
    pub cands: Vec<Cand>,
    pub blobs: u32,
    pub us: f32,
}

pub struct GlobalSearch {
    db: TagDb,
    sets: Vec<Vec<Tag>>,
    w2: usize,
    h2: usize,
    gray: Vec<u8>,
    tile_ok: Vec<bool>, // tiles (8 x 8 half-res px) that can show a tag
    tmin: Vec<u8>,
    tmax: Vec<u8>,
    thr: Vec<u8>,
    dark: Vec<u8>,
    runs: Vec<[u32; 3]>,
    parent: Vec<u32>,
    /// predict-and-verify completion of tag clusters: 0 off, 1 neighbours inside a cluster, 2 also other clusters from the pose
    pub complete: u8,
}

const T: usize = 8;

fn find(p: &mut [u32], mut x: u32) -> u32 {
    while p[x as usize] != x {
        p[x as usize] = p[p[x as usize] as usize];
        x = p[x as usize];
    }
    x
}

impl GlobalSearch {
    pub fn new(cam: &Cam, selfmask: &[u8]) -> GlobalSearch {
        let (w2, h2) = (cam.lens.w / 2, cam.lens.h / 2);
        let (tw, th) = (w2 / T, h2 / T);
        let mut tile_ok = vec![false; tw * th];
        let sx = cam.lens.w as f64 / 1280.0;
        // a tag hangs above the floor: only directions above -10 deg elevation (robot level) are searched
        for ty in 0..th {
            for tx in 0..tw {
                let mut ok = false;
                for (ox, oy) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0), (0.5, 0.5)] {
                    let (u, v) = (((tx * T) as f64 + ox * (T as f64 - 1.0)) * 2.0 + 1.0, ((ty * T) as f64 + oy * (T as f64 - 1.0)) * 2.0 + 1.0);
                    let r = cam.ray(u, v);
                    if r[2] > -0.17 {
                        let bx = ((u / sx) as usize / 8).min(159);
                        let by = ((v / sx) as usize / 8).min(119);
                        if selfmask.is_empty() || selfmask[by * 160 + bx] == 0 {
                            ok = true;
                        }
                    }
                }
                tile_ok[ty * tw + tx] = ok;
            }
        }
        let mut sets = Vec::new();
        for s in 0..4 {
            sets.push(tags([s & 1 == 1, s & 2 == 2]));
        }
        GlobalSearch {
            db: TagDb::new(),
            sets,
            w2,
            h2,
            gray: vec![0; w2 * h2],
            tile_ok,
            tmin: vec![0; tw * th],
            tmax: vec![0; tw * th],
            thr: vec![0; tw * th],
            dark: vec![0; w2 * h2],
            runs: Vec::with_capacity(8192),
            parent: Vec::with_capacity(8192),
            complete: std::env::var("FV_COMPLETE").ok().and_then(|v| v.parse().ok()).unwrap_or(2),
        }
    }

    /// Search without an odometry prior, trying all four HIVE states.
    pub fn run<const B: usize>(&mut self, cam: &Cam, px: &[u8], stride: usize) -> GlobalResult {
        let t0 = std::time::Instant::now();
        let mut res = GlobalResult::default();
        let (w2, h2) = (self.w2, self.h2);
        let (tw, th) = (w2 / T, h2 / T);
        // 1. grey (G channel of a 2 x 2 block) and tile min / max, valid tiles only
        for ty in 0..th {
            for tx in 0..tw {
                let ti = ty * tw + tx;
                if !self.tile_ok[ti] {
                    self.tmax[ti] = 0;
                    self.tmin[ti] = 255;
                    continue;
                }
                let (mut lo, mut hi) = (255u8, 0u8);
                for y in 0..T {
                    let row = (ty * T + y) * 2;
                    let o = row * stride + 1;
                    for x in 0..T {
                        let a = o + (tx * T + x) * 2 * B;
                        let g = ((px[a] as u32 + px[a + B] as u32 + px[a + stride] as u32 + px[a + stride + B] as u32) >> 2) as u8;
                        self.gray[(ty * T + y) * w2 + tx * T + x] = g;
                        lo = lo.min(g);
                        hi = hi.max(g);
                    }
                }
                self.tmin[ti] = lo;
                self.tmax[ti] = hi;
            }
        }
        // 2. threshold per tile from the 3 x 3 tile neighbourhood; dark mask
        for ty in 0..th {
            for tx in 0..tw {
                let ti = ty * tw + tx;
                if !self.tile_ok[ti] {
                    self.thr[ti] = 0;
                    continue;
                }
                let (mut lo, mut hi) = (255u8, 0u8);
                for dy in -1i32..=1 {
                    for dx in -1i32..=1 {
                        let (nx, ny) = (tx as i32 + dx, ty as i32 + dy);
                        if nx < 0 || ny < 0 || nx >= tw as i32 || ny >= th as i32 {
                            continue;
                        }
                        let ni = ny as usize * tw + nx as usize;
                        if !self.tile_ok[ni] {
                            continue;
                        }
                        lo = lo.min(self.tmin[ni]);
                        hi = hi.max(self.tmax[ni]);
                    }
                }
                self.thr[ti] = if hi as i32 - lo as i32 >= 9 { ((lo as u32 + hi as u32) / 2) as u8 } else { 0 };
            }
        }
        let mut found = self.candidates::<B>(cam, px, stride, false, &mut res);
        // A bright background can raise the neighbourhood midpoint above even the white
        // modules of a shadowed tag. Retry only when the normal search has no anchor.
        if found.is_empty() {
            found = self.candidates::<B>(cam, px, stride, true, &mut res);
        }
        // 4b. predict-and-verify the rest of every tag cluster that has at least one decoded tag: a cluster is four tags on one
        // placard, so the neighbours of a decoded tag are where its plane says they are. A blob finder loses small, blurred or badly
        // lit tags; decoding a patch at the PREDICTED place does not need the blob.
        if self.complete != 0 && !found.is_empty() {
            let base: Vec<TagDet> = found.iter().map(|(_, d, _)| d.clone()).collect();
            let mut extra = self.complete_in_cluster::<B>(cam, px, stride, &base);
            if self.complete >= 2 {
                // other clusters: from the pose of the tags found so far (a few pixels of search)
                let mut all = base.clone();
                all.extend(extra.iter().cloned());
                if let Some((pose, _, tipped)) = self.solve_global(cam, &all) {
                    extra.extend(self.complete_by_pose::<B>(cam, px, stride, &all, &pose, tipped, false));
                }
            }
            for d in extra {
                let idx = self.db.ids.iter().position(|&i| i == d.id).unwrap_or(0);
                found.push((idx, d, 255));
            }
        }
        // 5. pose
        if !found.is_empty() {
            let dets: Vec<TagDet> = found.iter().map(|(_, d, _)| d.clone()).collect();
            if let Some((pose, used, tipped)) = self.solve_global(cam, &dets) {
                let pose_xy = (pose.x, pose.y, pose.th);
                res.pose = Some(pose);
                res.tipped = tipped;
                for (i, (_, d, ci)) in found.iter().enumerate() {
                    let mut d = d.clone();
                    d.used = used[i];
                    if let Some(sp) = self.single_pose(cam, &d, tipped, Some([pose_xy.0, pose_xy.1, pose_xy.2])) {
                        d.pose = [sp[0] as f32, sp[1] as f32, sp[2] as f32, sp[3] as f32];
                        d.pose_ok = true;
                    }
                    if !used[i] {
                        if let Some(c) = res.cands.get_mut(*ci as usize) {
                            c.status = 3;
                        }
                    }
                    res.tags.push(d);
                }
            } else {
                for (_, d, ci) in &found {
                    if let Some(c) = res.cands.get_mut(*ci as usize) {
                        c.status = 3;
                    }
                    res.tags.push(d.clone());
                }
            }
        }
        res.us = t0.elapsed().as_secs_f32() * 1e6;
        res
    }

    fn candidates<const B: usize>(&mut self, cam: &Cam, px: &[u8], stride: usize, shadows: bool, res: &mut GlobalResult) -> Vec<(usize, TagDet, u8)> {
        let (w2, h2) = (self.w2, self.h2);
        let (tw, th) = (w2 / T, h2 / T);
        // In severe underexposure even white modules are near the black level.
        let clipped = shadows && self.tmax.iter().zip(&self.tmin)
            .filter(|&(&hi, &lo)| lo < 4 && (8..=24).contains(&hi)).count() > self.tmin.len() / 40;
        for ty in 0..th {
            for tx in 0..tw {
                let ti = ty * tw + tx;
                let mut thr = self.thr[ti];
                if clipped {
                    thr = if self.tmin[ti] < 4 { thr.min(7) } else { 0 };
                } else if shadows {
                    // A nearby highlight can dominate the maximum. Try the darker
                    // part of the tile range, keeping a floor for clipped shadows.
                    let lo = self.tmin[ti];
                    if thr > lo {
                        thr = thr.min(lo.saturating_add(((thr - lo) / 3).max(6)));
                    }
                }
                for y in 0..T {
                    let o = (ty * T + y) * w2 + tx * T;
                    for x in 0..T {
                        self.dark[o + x] = (thr != 0 && self.gray[o + x] < thr) as u8;
                    }
                }
            }
        }
        // 3. runs + union-find
        self.runs.clear();
        let mut row_start = vec![0usize; h2 + 1];
        for y in 0..h2 {
            row_start[y] = self.runs.len();
            let o = y * w2;
            let mut x = 0;
            while x < w2 {
                if self.dark[o + x] != 0 {
                    let x0 = x;
                    while x < w2 && self.dark[o + x] != 0 {
                        x += 1;
                    }
                    self.runs.push([y as u32, x0 as u32, (x - 1) as u32]);
                } else {
                    x += 1;
                }
            }
        }
        row_start[h2] = self.runs.len();
        let n = self.runs.len();
        self.parent.clear();
        self.parent.extend(0..n as u32);
        for i in 0..n {
            let [y, x0, x1] = self.runs[i];
            if y == 0 {
                continue;
            }
            let py = y as usize - 1;
            for j in row_start[py]..row_start[py + 1] {
                let [_, a0, a1] = self.runs[j];
                if a0 <= x1 && a1 >= x0 {
                    let (ra, rb) = (find(&mut self.parent, i as u32), find(&mut self.parent, j as u32));
                    if ra != rb {
                        self.parent[ra as usize] = rb;
                    }
                }
            }
        }
        // components: area + bbox
        struct Comp {
            area: u32,
            x0: u32,
            x1: u32,
            y0: u32,
            y1: u32,
            first: bool,
        }
        let mut comps: Vec<Comp> = (0..n).map(|_| Comp { area: 0, x0: 0, x1: 0, y0: 0, y1: 0, first: true }).collect();
        for i in 0..n {
            let rt = find(&mut self.parent, i as u32) as usize;
            let [y, x0, x1] = self.runs[i];
            let c = &mut comps[rt];
            if c.first {
                *c = Comp { area: 0, x0, x1, y0: y, y1: y, first: false };
            }
            c.area += x1 - x0 + 1;
            c.x0 = c.x0.min(x0);
            c.x1 = c.x1.max(x1);
            c.y0 = c.y0.min(y);
            c.y1 = c.y1.max(y);
        }
        let mut quads: Vec<[(f64, f64); 4]> = Vec::new();
        for rt in 0..n {
            let c = &comps[rt];
            if c.first || c.area < 30 {
                continue;
            }
            let (bw, bh) = ((c.x1 - c.x0 + 1) as f64, (c.y1 - c.y0 + 1) as f64);
            if bw < 7.0 || bh < 7.0 || bw > 220.0 || bh > 220.0 || c.x0 == 0 || c.y0 == 0 || c.x1 as usize >= w2 - 1 || c.y1 as usize >= h2 - 1 {
                continue;
            }
            let fill = c.area as f64 / (bw * bh);
            let asp = bw / bh;
            if !(0.30..=0.95).contains(&fill) || !(0.3..=3.3).contains(&asp) {
                continue;
            }
            res.blobs += 1;
            // hull of the component's pixel boxes
            let mut pts: Vec<(f64, f64)> = Vec::new();
            for i in 0..n {
                if find(&mut self.parent, i as u32) as usize != rt {
                    continue;
                }
                let [y, x0, x1] = self.runs[i];
                pts.push((x0 as f64, y as f64));
                pts.push(((x1 + 1) as f64, y as f64));
                pts.push((x0 as f64, (y + 1) as f64));
                pts.push(((x1 + 1) as f64, (y + 1) as f64));
            }
            if let Some(q) = quad_from_points(&mut pts, c.area as f64) {
                quads.push(q);
            }
            if quads.len() >= 40 {
                break;
            }
        }
        // 4. decode every candidate quad
        let mut found: Vec<(usize, TagDet, u8)> = Vec::new(); // (id index, detection, candidate index)
        for q in quads {
            let corners_full: [[f64; 2]; 4] = [[q[0].0 * 2.0, q[0].1 * 2.0], [q[1].0 * 2.0, q[1].1 * 2.0], [q[2].0 * 2.0, q[2].1 * 2.0], [q[3].0 * 2.0, q[3].1 * 2.0]];
            let refined = refine_edges::<B>(px, stride, cam.lens.w, cam.lens.h, corners_full);
            let decoded = refined.as_ref().and_then(|q| self.decode::<B>(cam, px, stride, q))
                .or_else(|| self.decode::<B>(cam, px, stride, &corners_full));
            let mut cand = Cand { corners: [[0.0; 2]; 4], status: 1, id: -1, ham: 0 };
            for k in 0..4 {
                cand.corners[k] = [corners_full[k][0] as f32, corners_full[k][1] as f32];
            }
            if let Some((idx, rot, ham, printed)) = decoded {
                if shadows && ham > 2 { continue; }
                cand.corners = printed.map(|[x,y]| [x as f32, y as f32]);
                cand.status = 2;
                cand.id = self.db.ids[idx] as i16;
                cand.ham = ham as u8;
                let mut det = TagDet { id: self.db.ids[idx], ham: ham as u8, rot: rot as u8, ..Default::default() };
                for k in 0..4 {
                    det.corners[k] = [printed[k][0] as f32, printed[k][1] as f32];
                }
                det.centre = [(det.corners[0][0] + det.corners[2][0]) * 0.5, (det.corners[0][1] + det.corners[2][1]) * 0.5];
                found.push((idx, det, res.cands.len() as u8));
            }
            if res.cands.len() < 12 {
                res.cands.push(cand);
            }
        }
        // one detection per id (lowest Hamming)
        found.sort_by_key(|(_, d, _)| (d.id, d.ham));
        found.dedup_by_key(|(_, d, _)| d.id);
        found
    }

    /// Tangent-plane frame at the mean direction of the corners, as decode() builds it: (f, e1, e2, corners in that plane).
    fn tangent(&self, cam: &Cam, c: &[[f64; 2]; 4]) -> Option<(V3, V3, V3, [(f64, f64); 4])> {
        let rays: Vec<V3> = c.iter().map(|p| cam.ray_cam(p[0], p[1])).collect();
        let f = unit([rays[0][0] + rays[1][0] + rays[2][0] + rays[3][0], rays[0][1] + rays[1][1] + rays[2][1] + rays[3][1], rays[0][2] + rays[1][2] + rays[2][2] + rays[3][2]]);
        if f[2] < 0.12 {
            return None;
        }
        let e1 = unit(sub([1.0, 0.0, 0.0], mul(f, f[0])));
        let e2 = cross(f, e1);
        let mut q = [(0.0, 0.0); 4];
        for (i, r) in rays.iter().enumerate() {
            let d = dot(*r, f);
            if d < 0.1 {
                return None;
            }
            q[i] = (dot(*r, e1) / d, dot(*r, e2) / d);
        }
        Some((f, e1, e2, q))
    }

    /// Try to decode the tag `want` near the predicted corners `c0` (full-resolution, any order): a small grid of shifts and scales.
    fn verify_at<const B: usize>(&self, cam: &Cam, px: &[u8], stride: usize, c0: &[[f64; 2]; 4], want: u8, radius: f64, step: f64) -> Option<TagDet> {
        let cen = [c0.iter().map(|p| p[0]).sum::<f64>() / 4.0, c0.iter().map(|p| p[1]).sum::<f64>() / 4.0];
        let mut best: Option<(u32, f64, TagDet)> = None;
        let n = (radius / step).floor() as i32;
        for &s in &[1.0, 0.92, 1.08] {
            for iy in -n..=n {
                for ix in -n..=n {
                    let (dx, dy) = (ix as f64 * step, iy as f64 * step);
                    if let Some((0, dist, _)) = &best {
                        if dx.hypot(dy) >= *dist { continue; }
                    }
                    let mut c = [[0.0; 2]; 4];
                    for k in 0..4 {
                        c[k] = [cen[0] + s * (c0[k][0] - cen[0]) + dx, cen[1] + s * (c0[k][1] - cen[1]) + dy];
                    }
                    // cheap test first: the black border ring must be darker than the paper just outside it
                    if !ring_dark::<B>(px, stride, cam.lens.w, cam.lens.h, &c) {
                        continue;
                    }
                    if let Some((idx, rot, ham, printed)) = self.decode::<B>(cam, px, stride, &c) {
                        if self.db.ids[idx] != want || ham > 2 {
                            continue;
                        }
                        let dist = dx.hypot(dy);
                        if best.as_ref().map(|b| (ham, dist) < (b.0, b.1)).unwrap_or(true) {
                            let mut det = TagDet { id: want, ham: ham as u8, rot: rot as u8, ..Default::default() };
                            for k in 0..4 {
                                det.corners[k] = [printed[k][0] as f32, printed[k][1] as f32];
                            }
                            det.centre = [(det.corners[0][0] + det.corners[2][0]) * 0.5, (det.corners[0][1] + det.corners[2][1]) * 0.5];
                            best = Some((ham, dist, det));
                        }
                    }
                }
            }
        }
        best.map(|b| b.2)
    }

    /// Neighbours inside one cluster, predicted from a decoded tag's own plane (a homography in the tangent plane of the viewing
    /// direction, exact for a flat placard whatever the range): use the printed offsets of the individual tags.
    fn complete_in_cluster<const B: usize>(&self, cam: &Cam, px: &[u8], stride: usize, dets: &[TagDet]) -> Vec<TagDet> {
        let mut out: Vec<TagDet> = Vec::new();
        let have = |id: u8, out: &Vec<TagDet>| dets.iter().any(|d| d.id == id) || out.iter().any(|d| d.id == id);
        // anchors with the best decode first
        let mut anchors: Vec<&TagDet> = dets.iter().filter(|d| d.ham <= 2).collect();
        anchors.sort_by_key(|d| d.ham);
        for a in anchors {
            let Some(ta) = self.sets[0].iter().find(|t| t.id == a.id) else { continue };
            let blk = (a.id - 30) / 4 * 4 + 30;
            let c: [[f64; 2]; 4] = [0, 1, 2, 3].map(|k| [a.corners[k][0] as f64, a.corners[k][1] as f64]); // printed TL TR BR BL
            let Some((f, e1, e2, q)) = self.tangent(cam, &c) else { continue };
            let Some(h) = square_to_quad(q) else { continue };
            for j in 0..4u8 {
                let id = blk + j;
                if have(id, &out) {
                    continue;
                }
                let Some(tj) = self.sets[0].iter().find(|t| t.id == id) else { continue };
                // signed offset along the printed tag's own right axis, in tag widths (the black border edge is TAG_IN)
                let d3 = sub(tj.c, ta.c);
                let du = dot(d3, ta.right) / TAG_IN;
                let mut pred = [[0.0f64; 2]; 4];
                let mut ok = true;
                for (k, (cu, cv)) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].iter().enumerate() {
                    let (u, v) = (cu + du, *cv);
                    let w = h[6] * u + h[7] * v + 1.0;
                    let (tu, tv) = ((h[0] * u + h[1] * v + h[2]) / w, (h[3] * u + h[4] * v + h[5]) / w);
                    let dir = unit([f[0] + tu * e1[0] + tv * e2[0], f[1] + tu * e1[1] + tv * e2[1], f[2] + tu * e1[2] + tv * e2[2]]);
                    match cam.project_dir(cam.cam_to_robot(dir)) {
                        Some((pu, pv)) => pred[k] = [pu, pv],
                        None => ok = false,
                    }
                }
                if !ok {
                    continue;
                }
                let side = ((pred[1][0] - pred[0][0]).hypot(pred[1][1] - pred[0][1])).max(8.0);
                if let Some(d) = self.verify_at::<B>(cam, px, stride, &pred, id, (0.18 * side).max(3.0), 1.5) {
                    out.push(d);
                }
            }
        }
        out
    }

    /// Project missing tags from the fitted pose. This also retries neighbours missed by
    /// in-plane extrapolation, whose error grows quickly across the placard.
    pub(crate) fn complete_by_pose<const B: usize>(&self, cam: &Cam, px: &[u8], stride: usize, dets: &[TagDet], pose: &PoseEst, tipped: [bool; 2], red_only: bool) -> Vec<TagDet> {
        let st = tipped[0] as usize + 2 * tipped[1] as usize;
        let p = Pose { x: pose.x, y: pose.y, th: pose.th };
        let mut out: Vec<TagDet> = Vec::new();
        for t in &self.sets[st] {
            if (red_only && t.id >= 38) || dets.iter().any(|d| d.id == t.id) {
                continue;
            }
            let q = t.corners();
            let mut pred = [[0.0f64; 2]; 4];
            let mut ok = true;
            for k in 0..4 {
                match cam.project(p.to_robot(q[k])) {
                    Some((u, v)) if u > 0.0 && v > 0.0 && u < cam.lens.w as f64 && v < cam.lens.h as f64 => pred[k] = [u, v],
                    _ => ok = false,
                }
            }
            if !ok {
                continue;
            }
            let side = ((pred[1][0] - pred[0][0]).hypot(pred[1][1] - pred[0][1])).max(8.0);
            // Skip foreshortened tags with less than about one pixel per module.
            if side < 12.0 {
                continue;
            }
            let signed_area = (pred[1][0] - pred[0][0]) * (pred[3][1] - pred[0][1]) - (pred[1][1] - pred[0][1]) * (pred[3][0] - pred[0][0]);
            if signed_area < side * 9.0 {
                continue;
            }
            if let Some(d) = self.verify_at::<B>(cam, px, stride, &pred, t.id, (0.40 * side).clamp(6.0, 16.0), 1.5) {
                out.push(d);
            }
        }
        out
    }

    /// Decode one quad (full-resolution corners, any start, clockwise). Returns (id index, rotation, Hamming, corners in the
    /// printed order TL TR BR BL as full-resolution pixels).
    fn decode<const B: usize>(&self, cam: &Cam, px: &[u8], stride: usize, c: &[[f64; 2]; 4]) -> Option<(usize, usize, u32, [[f64; 2]; 4])> {
        // viewing rays of the corners (camera frame) and a tangent frame at their mean direction
        let rays: Vec<V3> = c.iter().map(|p| cam.ray_cam(p[0], p[1])).collect();
        let f = unit([rays[0][0] + rays[1][0] + rays[2][0] + rays[3][0], rays[0][1] + rays[1][1] + rays[2][1] + rays[3][1], rays[0][2] + rays[1][2] + rays[2][2] + rays[3][2]]);
        if f[2] < 0.12 {
            return None;
        }
        let e1 = unit(sub([1.0, 0.0, 0.0], mul(f, f[0])));
        let e2 = cross(f, e1);
        let mut tp: Vec<(f64, f64, usize)> = Vec::new();
        for (i, r) in rays.iter().enumerate() {
            let d = dot(*r, f);
            if d < 0.1 {
                return None;
            }
            tp.push((dot(*r, e1) / d, dot(*r, e2) / d, i));
        }
        // clockwise (v points down): sort by angle about the centroid
        let (cu, cv) = (tp.iter().map(|p| p.0).sum::<f64>() / 4.0, tp.iter().map(|p| p.1).sum::<f64>() / 4.0);
        tp.sort_by(|a, b| (a.1 - cv).atan2(a.0 - cu).partial_cmp(&(b.1 - cv).atan2(b.0 - cu)).unwrap());
        let q: [(f64, f64); 4] = [(tp[0].0, tp[0].1), (tp[1].0, tp[1].1), (tp[2].0, tp[2].1), (tp[3].0, tp[3].1)];
        let order = [tp[0].2, tp[1].2, tp[2].2, tp[3].2];
        let h = square_to_quad(q)?;
        // sample the 8 x 8 modules in the full-resolution image
        let mut samples = [0f64; 64];
        for my in 0..8 {
            for mx in 0..8 {
                let (u, v) = ((mx as f64 + 0.5) / 8.0, (my as f64 + 0.5) / 8.0);
                let w = h[6] * u + h[7] * v + 1.0;
                let (tu, tv) = ((h[0] * u + h[1] * v + h[2]) / w, (h[3] * u + h[4] * v + h[5]) / w);
                let dir = unit([f[0] + tu * e1[0] + tv * e2[0], f[1] + tu * e1[1] + tv * e2[1], f[2] + tu * e1[2] + tv * e2[2]]);
                let rb = cam.cam_to_robot(dir);
                let (pu, pv) = cam.project_dir(rb)?;
                samples[my * 8 + mx] = sample_g::<B>(px, stride, cam.lens.w, cam.lens.h, pu, pv)?;
            }
        }
        // border ring must be dark, threshold between the border and the brightest modules
        let mut border: Vec<f64> = Vec::new();
        for i in 0..8 {
            border.push(samples[i]);
            border.push(samples[56 + i]);
            if i > 0 && i < 7 {
                border.push(samples[i * 8]);
                border.push(samples[i * 8 + 7]);
            }
        }
        border.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let bmed = border[border.len() / 2];
        let mut all = samples.to_vec();
        all.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let white = all[(all.len() as f64 * 0.92) as usize];
        if white - bmed < 7.0 {
            return None;
        }
        let thr = 0.5 * (bmed + white);
        // border modules: at most 4 of 28 may read white
        let nb_white = (0..8).map(|i| [samples[i], samples[56 + i], samples[i * 8], samples[i * 8 + 7]]).flatten().filter(|&v| v > thr).count();
        if nb_white > 8 {
            return None;
        }
        let mut code = 0u64;
        for i in 0..36 {
            let (mx, my) = (BIT_X[i] as usize, BIT_Y[i] as usize);
            code = (code << 1) | (samples[my * 8 + mx] > thr) as u64;
        }
        let (mut bk, mut br, mut bh) = (0usize, 0usize, 99u32);
        for k in 0..16 {
            for r in 0..4 {
                let hd = hamming(code, self.db.rot_code[k][r]);
                if hd < bh {
                    bh = hd;
                    bk = k;
                    br = r;
                }
            }
        }
        // Weak readings also need a clear outer border and a stricter code match.
        if bh > 4 || (white - bmed < 40.0 && (bh > 2 || !ring_dark::<B>(px, stride, cam.lens.w, cam.lens.h, c))) {
            return None;
        }
        // printed corner TL TR BR BL <- view corner (clockwise order q[0..3] = TL TR BR BL of the VIEW); rotation br as in tags.rs
        let view = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
        let mut printed = [[0f64; 2]; 4];
        for (ci, (bx, by)) in [(-1.0f64, -1.0f64), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].iter().enumerate() {
            let (vx, vy) = match br {
                0 => (*bx, *by),
                1 => (-*by, *bx),
                2 => (-*bx, -*by),
                _ => (*by, -*bx),
            };
            let idx = view.iter().position(|p| p.0 == vx && p.1 == vy).unwrap();
            printed[ci] = c[order[idx]];
        }
        Some((bk, br, bh, printed))
    }

    // ------------------------------------------------------------------ pose from the decoded tags
    fn solve_global(&self, cam: &Cam, dets: &[TagDet]) -> Option<(PoseEst, Vec<bool>, [bool; 2])> {
        let f = cam.lens.f;
        // measured directions of every corner, robot frame
        let rays: Vec<[V3; 4]> = dets.iter().map(|d| [0, 1, 2, 3].map(|k| cam.ray(d.corners[k][0] as f64, d.corners[k][1] as f64))).collect();
        let mut best: Option<(f64, usize, [f64; 3], [bool; 2], Vec<bool>)> = None; // (score, n, pose, tipped, used)
        for st in 0..4usize {
            let tipped = [st & 1 == 1, st & 2 == 2];
            let qs: Vec<[V3; 4]> = dets.iter().map(|d| self.sets[st].iter().find(|t| t.id == d.id).map(|t| t.corners()).unwrap_or([[0.0; 3]; 4])).collect();
            let ns: Vec<V3> = dets.iter().map(|d| self.sets[st].iter().find(|t| t.id == d.id).map(|t| t.n).unwrap_or([0.0, 0.0, -1.0])).collect();
            // anchor = every tag in turn
            for a in 0..dets.len() {
                let obs_a: Vec<(V3, V3)> = (0..4).map(|k| (qs[a][k], rays[a][k])).collect();
                if let Some((pose, _)) = self.seed_and_fit(cam, &obs_a, ns[a]) {
                    // inliers: tags whose corners reproject within a few pixels
                    let mut used = vec![false; dets.len()];
                    let mut obs: Vec<(V3, V3)> = Vec::new();
                    for i in 0..dets.len() {
                        let err = rms_px(cam, &pose, &(0..4).map(|k| (qs[i][k], rays[i][k])).collect::<Vec<_>>(), f);
                        if err < 6.0 {
                            used[i] = true;
                            for k in 0..4 {
                                obs.push((qs[i][k], rays[i][k]));
                            }
                        }
                    }
                    let (pose2, rms) = gn(cam, &obs, pose, f);
                    let n = used.iter().filter(|u| **u).count();
                    if pose2[0].abs() > HALF_IN + 12.0 || pose2[1].abs() > HALF_IN + 12.0 {
                        continue;
                    }
                    let score = n as f64 * 100.0 - rms;
                    if best.as_ref().map(|b| score > b.0).unwrap_or(true) {
                        best = Some((score, n, pose2, tipped, used));
                    }
                }
            }
        }
        let (_, mut n, mut pose, tipped, mut used) = best?;
        let st = tipped[0] as usize + 2 * tipped[1] as usize;
        // Joint fit to as many tags as agree: the anchor chosen above only used the tags that reproject within 6 px of ONE tag's own
        // pose, which throws away small / far / edge tags whose single-tag pose is a few inches out. Re-fit on the used set, then let
        // every other tag back in when it reprojects within 3x the joint rms (at most 24 px), and repeat until the set stops growing.
        // More tags in the least squares = a better pose.
        // Greedy: the unused tag that reprojects best under the current joint pose is tried first; it stays when the refit over all
        // tags is still tight (joint rms under JOINT_RMS_PX) and its own error is under JOINT_TAG_PX. A wrong decode misses by tens of
        // pixels; a small tag with a few inches of single-tag range error only by a few.
        const JOINT_TAG_PX: f64 = 22.0;
        const JOINT_RMS_PX: f64 = 6.0;
        let obs_of = |sel: &[bool], st: usize| -> Vec<(V3, V3)> {
            let mut o: Vec<(V3, V3)> = Vec::new();
            for (i, d) in dets.iter().enumerate() {
                if sel[i] {
                    if let Some(t) = self.sets[st].iter().find(|t| t.id == d.id) {
                        let q = t.corners();
                        for k in 0..4 {
                            o.push((q[k], rays[i][k]));
                        }
                    }
                }
            }
            o
        };
        pose = gn(cam, &obs_of(&used, st), pose, f).0;
        let mut rejected = vec![false; dets.len()];
        loop {
            let mut cand: Option<(usize, f64)> = None;
            for (i, d) in dets.iter().enumerate() {
                if used[i] || rejected[i] || d.ham > 3 {
                    continue;
                }
                if let Some(t) = self.sets[st].iter().find(|t| t.id == d.id) {
                    let q = t.corners();
                    let o: Vec<(V3, V3)> = (0..4).map(|k| (q[k], rays[i][k])).collect();
                    let e = rms_px(cam, &pose, &o, f);
                    if e < JOINT_TAG_PX && cand.map(|c| e < c.1).unwrap_or(true) {
                        cand = Some((i, e));
                    }
                }
            }
            let Some((ci, _)) = cand else { break };
            let mut trial = used.clone();
            trial[ci] = true;
            let (p1, rms1) = gn(cam, &obs_of(&trial, st), pose, f);
            if rms1 < JOINT_RMS_PX {
                used = trial;
                pose = p1;
                n += 1;
            } else {
                rejected[ci] = true;
            }
        }
        let mut obs: Vec<(V3, V3)> = Vec::new();
        for (i, d) in dets.iter().enumerate() {
            if used[i] {
                let q = self.sets[st].iter().find(|t| t.id == d.id)?.corners();
                for k in 0..4 {
                    obs.push((q[k], rays[i][k]));
                }
            }
        }
        let (p, rms) = gn(cam, &obs, pose, f);
        // the rms is the model mismatch (an assumed lens), not the pose error: more tags give a larger rms and a better pose
        if rms > 8.0 {
            return None;
        }
        let sig = 0.8 / f;
        let cov = cov3(cam, &obs, p);
        Some((
            PoseEst {
                x: p[0],
                y: p[1],
                th: wrap_pi(p[2]),
                n_tags: n as u8,
                rms_px: rms as f32,
                sx: (cov[0] * sig) as f32,
                sy: (cov[1] * sig) as f32,
                sth: (cov[2] * sig) as f32,
            },
            used,
            tipped,
        ))
    }

    /// The pose one detected tag gives on its own (debug), from `seed` (the known pose) or from scratch.
    pub fn single_pose(&self, cam: &Cam, det: &TagDet, tipped: [bool; 2], seed: Option<[f64; 3]>) -> Option<[f64; 4]> {
        let st = tipped[0] as usize + 2 * tipped[1] as usize;
        let tag = self.sets[st].iter().find(|t| t.id == det.id)?;
        let q = tag.corners();
        let obs: Vec<(V3, V3)> = (0..4).map(|k| (q[k], cam.ray(det.corners[k][0] as f64, det.corners[k][1] as f64))).collect();
        let (p, rms) = match seed {
            Some(s) => gn(cam, &obs, s, cam.lens.f),
            None => self.seed_and_fit(cam, &obs, tag.n)?,
        };
        Some([p[0], p[1], wrap_pi(p[2]), rms])
    }

    /// One tag's four corners -> a pose: range from the camera height and the elevation of the tag's ray, heading swept.
    fn seed_and_fit(&self, cam: &Cam, obs: &[(V3, V3)], n_out: V3) -> Option<([f64; 3], f64)> {
        let f = cam.lens.f;
        let qc = [
            obs.iter().map(|o| o.0[0]).sum::<f64>() / 4.0,
            obs.iter().map(|o| o.0[1]).sum::<f64>() / 4.0,
            obs.iter().map(|o| o.0[2]).sum::<f64>() / 4.0,
        ];
        let cr = unit([obs.iter().map(|o| o.1[0]).sum::<f64>(), obs.iter().map(|o| o.1[1]).sum::<f64>(), obs.iter().map(|o| o.1[2]).sum::<f64>()]);
        let range = if cr[2] > 0.05 {
            (qc[2] - cam.pos[2]) / cr[2]
        } else {
            return None;
        };
        if !(4.0..260.0).contains(&range) {
            return None;
        }
        let mut best: Option<([f64; 3], f64)> = None;
        for k in 0..36 {
            let th = -std::f64::consts::PI + k as f64 * std::f64::consts::PI / 18.0;
            let pose0 = Pose { x: 0.0, y: 0.0, th };
            let d = pose0.dir_to_field(cr);
            let cam_xy = (qc[0] - range * d[0], qc[1] - range * d[1]);
            // robot position = camera position - rotated camera offset
            let off = pose0.to_field([cam.pos[0], cam.pos[1], 0.0]);
            let seed = [cam_xy.0 - off[0], cam_xy.1 - off[1], th];
            let (p, rms) = gn(cam, obs, seed, f);
            if rms.is_finite() && best.as_ref().map(|b| rms < b.1).unwrap_or(true) {
                best = Some((p, rms));
            }
        }
        let (p, rms) = best?;
        if rms > 8.0 {
            return None;
        }
        // the camera must be in front of the tag
        let pose = Pose { x: p[0], y: p[1], th: p[2] };
        let cam_f = pose.to_field(cam.pos);
        // the tag is only visible from the side its normal points to; the mirror solution of a flat tag has the camera behind it
        let to_cam = sub(cam_f, qc);
        if dot(to_cam, n_out) < 0.15 * norm(to_cam) {
            return None;
        }
        Some((p, rms))
    }
}

// Fit each outer black edge to the white-to-black transition in the original pixels.
// The half-resolution hull alone can shift a small tag by a whole data module.
fn refine_edges<const B: usize>(px: &[u8], stride: usize, w: usize, h: usize, c: [[f64; 2]; 4]) -> Option<[[f64; 2]; 4]> {
    let mut lines = [[0.0; 3]; 4];
    for i in 0..4 {
        let [x, y] = c[i];
        let (dx, dy) = (c[(i + 1) % 4][0] - x, c[(i + 1) % 4][1] - y);
        let len = dx.hypot(dy);
        if len < 12.0 { return None; }
        let (nx, ny) = (-dy / len, dx / len);
        let (mut sw, mut st, mut sd, mut stt, mut std) = (0., 0., 0., 0., 0.);
        for j in 1..10 {
            let t = j as f64 / 10.0;
            let at = |d| sample_g::<B>(px, stride, w, h, x + t*dx + nx*d, y + t*dy + ny*d);
            let mut prev = at(-3.0)?;
            for k in -2..=3 {
                let v = at(k as f64)?;
                let weight = (prev - v).max(0.).powi(2);
                let d = k as f64 - 0.5;
                sw += weight;
                st += weight*t;
                sd += weight*d;
                stt += weight*t*t;
                std += weight*t*d;
                prev = v;
            }
        }
        let det = sw*stt - st*st;
        if sw < 60. || det < 0.02*sw*sw { return None; }
        let slope = (sw*std - st*sd) / det;
        let offset = (sd - slope*st) / sw;
        let (a,b) = (nx - slope*dx/(len*len), ny - slope*dy/(len*len));
        lines[i] = [a,b,a*x + b*y + offset];
    }
    let mut out = c;
    for i in 0..4 {
        let [a,b,d] = lines[i];
        let [e,f,g] = lines[(i+3)%4];
        let det = a*f - b*e;
        if det.abs() < 0.3 { return None; }
        let (x,y) = ((d*f-b*g)/det,(a*g-d*e)/det);
        if (x-c[i][0]).hypot(y-c[i][1]) > 4.0 { return None; }
        out[i] = [x,y];
    }
    Some(out)
}

/// Border ring of a tag quad (corners in order, any start) against the paper outside it: 12 samples on the ring's centre line (1/16 of
/// the side inside the edge) and 12 just outside (1/10 beyond the edge). True when the ring is clearly darker.
fn ring_dark<const B: usize>(px: &[u8], stride: usize, w: usize, h: usize, c: &[[f64; 2]; 4]) -> bool {
    let at = |u: f64, v: f64| -> Option<f64> {
        let top = [c[0][0] + (c[1][0] - c[0][0]) * u, c[0][1] + (c[1][1] - c[0][1]) * u];
        let bot = [c[3][0] + (c[2][0] - c[3][0]) * u, c[3][1] + (c[2][1] - c[3][1]) * u];
        sample_g::<B>(px, stride, w, h, top[0] + (bot[0] - top[0]) * v, top[1] + (bot[1] - top[1]) * v)
    };
    let (mut inside, mut outside, mut n) = (0.0, 0.0, 0.0);
    for t in [0.2, 0.5, 0.8] {
        for (ui, uo, vi, vo, horiz) in [(t, t, 0.0625, -0.1, true), (t, t, 0.9375, 1.1, true), (0.0625, -0.1, t, t, false), (0.9375, 1.1, t, t, false)] {
            let _ = horiz;
            match (at(ui, vi), at(uo, vo)) {
                (Some(a), Some(b)) => {
                    inside += a;
                    outside += b;
                    n += 1.0;
                }
                _ => return false,
            }
        }
    }
    inside / n < 0.72 * (outside / n) && (outside - inside) / n > 5.0
}

fn rms_px(cam: &Cam, p: &[f64; 3], obs: &[(V3, V3)], f: f64) -> f64 {
    let pose = Pose { x: p[0], y: p[1], th: p[2] };
    let mut ss = 0.0;
    for (q, d) in obs {
        let r = sub(pose.to_robot(*q), cam.pos);
        let dp = unit(r);
        let e = sub(dp, *d);
        ss += dot(e, e);
    }
    (ss / obs.len() as f64).sqrt() * f
}

/// Gauss-Newton on (x, y, heading) for the corner rays. Returns (pose, rms residual in pixels).
fn gn(cam: &Cam, obs: &[(V3, V3)], seed: [f64; 3], f: f64) -> ([f64; 3], f64) {
    let mut x = seed;
    let res = |x: &[f64; 3], o: &(V3, V3)| -> V3 {
        let pose = Pose { x: x[0], y: x[1], th: x[2] };
        sub(unit(sub(pose.to_robot(o.0), cam.pos)), o.1)
    };
    for _ in 0..12 {
        let mut jtj = [[0f64; 3]; 3];
        let mut jtr = [0f64; 3];
        let eps = [1e-3, 1e-3, 1e-4];
        for o in obs {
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
        for a in 0..3 {
            jtj[a][a] += 1e-9;
        }
        let dx = solve3(jtj, jtr);
        for a in 0..3 {
            x[a] -= dx[a].clamp(-20.0, 20.0);
        }
        if dx[0].abs() < 1e-5 && dx[1].abs() < 1e-5 && dx[2].abs() < 1e-7 {
            break;
        }
    }
    (x, rms_px(cam, &x, obs, f))
}

fn cov3(cam: &Cam, obs: &[(V3, V3)], x: [f64; 3]) -> [f64; 3] {
    let mut jtj = [[0f64; 3]; 3];
    let eps = [1e-3, 1e-3, 1e-4];
    let res = |x: &[f64; 3], o: &(V3, V3)| -> V3 {
        let pose = Pose { x: x[0], y: x[1], th: x[2] };
        sub(unit(sub(pose.to_robot(o.0), cam.pos)), o.1)
    };
    for o in obs {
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
    let inv = inv3(jtj);
    [inv[0][0].max(0.0).sqrt(), inv[1][1].max(0.0).sqrt(), inv[2][2].max(0.0).sqrt()]
}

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

/// Heckbert: the projective map of the unit square (0,0) (1,0) (1,1) (0,1) onto the quad p[0..3]:
/// (u, v) -> ((a u + b v + c) / (g u + h v + 1), (d u + e v + f) / (g u + h v + 1)); returns [a, b, c, d, e, f, g, h].
fn square_to_quad(p: [(f64, f64); 4]) -> Option<[f64; 8]> {
    let (x0, y0, x1, y1, x2, y2, x3, y3) = (p[0].0, p[0].1, p[1].0, p[1].1, p[2].0, p[2].1, p[3].0, p[3].1);
    let (dx1, dx2, dx3) = (x1 - x2, x3 - x2, x0 - x1 + x2 - x3);
    let (dy1, dy2, dy3) = (y1 - y2, y3 - y2, y0 - y1 + y2 - y3);
    let (g, h);
    if dx3.abs() < 1e-12 && dy3.abs() < 1e-12 {
        g = 0.0;
        h = 0.0;
    } else {
        let den = dx1 * dy2 - dx2 * dy1;
        if den.abs() < 1e-18 {
            return None;
        }
        g = (dx3 * dy2 - dx2 * dy3) / den;
        h = (dx1 * dy3 - dx3 * dy1) / den;
    }
    Some([x1 - x0 + g * x1, x3 - x0 + h * x3, x0, y1 - y0 + g * y1, y3 - y0 + h * y3, y0, g, h])
}

fn sample_g<const B: usize>(px: &[u8], stride: usize, w: usize, h: usize, u: f64, v: f64) -> Option<f64> {
    let (x, y) = (u - 0.5, v - 0.5);
    if x < 0.0 || y < 0.0 || x >= (w - 1) as f64 || y >= (h - 1) as f64 {
        return None;
    }
    let (xi, yi) = (x as usize, y as usize);
    let (fx, fy) = (x - xi as f64, y - yi as f64);
    let o = yi * stride + xi * B + 1;
    let g = |k: usize| px[k] as f64;
    Some((1.0 - fy) * ((1.0 - fx) * g(o) + fx * g(o + B)) + fy * ((1.0 - fx) * g(o + stride) + fx * g(o + stride + B)))
}

/// Convex hull -> 4 corners (clockwise on a y-down image). None when the blob is not quadrilateral.
fn quad_from_points(pts: &mut Vec<(f64, f64)>, area: f64) -> Option<[(f64, f64); 4]> {
    pts.sort_by(|a, b| a.partial_cmp(b).unwrap());
    pts.dedup();
    if pts.len() < 4 {
        return None;
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0);
    let mut h: Vec<(f64, f64)> = Vec::new();
    for &q in pts.iter() {
        while h.len() >= 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
            h.pop();
        }
        h.push(q);
    }
    let t = h.len() + 1;
    for &q in pts.iter().rev().skip(1) {
        while h.len() >= t && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
            h.pop();
        }
        h.push(q);
    }
    h.pop();
    if h.len() < 4 {
        return None;
    }
    let (cx, cy) = (h.iter().map(|p| p.0).sum::<f64>() / h.len() as f64, h.iter().map(|p| p.1).sum::<f64>() / h.len() as f64);
    let far = |a: (f64, f64)| h.iter().cloned().max_by(|p, q| ((p.0 - a.0).powi(2) + (p.1 - a.1).powi(2)).partial_cmp(&((q.0 - a.0).powi(2) + (q.1 - a.1).powi(2))).unwrap()).unwrap();
    let p1 = far((cx, cy));
    let p3 = far(p1);
    let (lx, ly) = (p3.0 - p1.0, p3.1 - p1.1);
    let ln = (lx * lx + ly * ly).sqrt().max(1e-9);
    let side = |p: (f64, f64)| ((p.0 - p1.0) * ly - (p.1 - p1.1) * lx) / ln;
    let p2 = h.iter().cloned().max_by(|a, b| side(*a).partial_cmp(&side(*b)).unwrap()).unwrap();
    let p4 = h.iter().cloned().min_by(|a, b| side(*a).partial_cmp(&side(*b)).unwrap()).unwrap();
    if side(p2) < 1.5 || -side(p4) < 1.5 {
        return None;
    }
    let q = [p1, p2, p3, p4];
    let qa = 0.5 * ((q[0].0 * q[1].1 - q[1].0 * q[0].1) + (q[1].0 * q[2].1 - q[2].0 * q[1].1) + (q[2].0 * q[3].1 - q[3].0 * q[2].1) + (q[3].0 * q[0].1 - q[0].0 * q[3].1)).abs();
    // a tag blob (black border + black modules) fills most of its quad; a round or irregular blob does not
    if qa < 40.0 || area / qa < 0.45 || area / qa > 1.02 {
        return None;
    }
    Some(q)
}
