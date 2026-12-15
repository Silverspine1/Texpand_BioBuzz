//! Geometry shared by the detector and the simulator: vectors, the lens, the camera mounts, the BIOBUZZ field and its tags.
//! Units: inches. Robot frame: x forward, y left, z up, origin = chassis centre on the floor. Field frame: BIOBUZZ
//! (origin = field centre, x toward blue, y away from the audience). Heading CCW from +x.

pub type V3 = [f64; 3];

#[inline]
pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
pub fn mul(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
#[inline]
pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
#[inline]
pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
#[inline]
pub fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
#[inline]
pub fn unit(a: V3) -> V3 {
    let n = norm(a).max(1e-300);
    mul(a, 1.0 / n)
}

pub const MM: f64 = 1.0 / 25.4;
pub const HALF_IN: f64 = 70.5; // inside of the perimeter
pub const WALL_H: f64 = 11.6;
pub const BALL_R: f64 = 1.40; // POLLEN
pub const TAG_IN: f64 = 3.25; // black-border edge
pub const CAM_H_MIN: f64 = 4.0;

// ----------------------------------------------------------------------------- lens
/// SVPRO 5MP IMX335 USB module, M12 fisheye lens 'L170' (Amazon B0FR92LVJW: HFOV 138, VFOV 101, about 170 diagonal, f 1.8 mm), used at 1280 x 960.
/// rho = f sin(k theta) / k with k -> 0 is the EQUIDISTANT fisheye rho = f theta. f = 538 px reproduces all three quoted fields of view
/// (H 138.2, V 102.8, D 171.4 deg; the earlier k = 0.463 model matched H and V but gave 178.6 diagonal) and, fitted to ball sizes and
/// tags of real stills, gives the true camera height (166 mm vs 165). No distortion table is published for this lens: a checkerboard
/// calibration (OpenCV fisheye) would replace it.
#[derive(Clone, Copy, Debug)]
pub struct Lens {
    pub w: usize,
    pub h: usize,
    pub k: f64,
    pub f: f64,
}

impl Lens {
    pub fn new(w: usize, h: usize) -> Lens {
        Lens { w, h, k: 0.001, f: 538.0 * w as f64 / 1280.0 }
    }
    #[inline]
    pub fn rho(&self, th: f64) -> f64 {
        self.f * (self.k * th).sin() / self.k
    }
    #[inline]
    pub fn theta(&self, rho: f64) -> f64 {
        (self.k * rho / self.f).min(1.0).asin() / self.k
    }
}

// ----------------------------------------------------------------------------- camera
#[derive(Clone, Debug)]
pub struct Cam {
    pub name: String,
    pub lens: Lens,
    pub pos: V3, // robot frame, inches
    pub fwd: V3,
    pub right: V3,
    pub down: V3,
    pub yaw: f64,
    pub pitch_down: f64,
    pub roll: f64,
}

impl Cam {
    /// Pose convention of tools/camera_placement/camlens.py: yaw + = toward the robot's left, pitch DOWN, roll about the
    /// optical axis (+ = image turned clockwise seen from behind the camera).
    pub fn new(name: &str, lens: Lens, pos_mm: V3, yaw_deg: f64, pitch_deg: f64, roll_deg: f64) -> Cam {
        let (ps, th, ph) = (yaw_deg.to_radians(), pitch_deg.to_radians(), roll_deg.to_radians());
        let f0 = [th.cos() * ps.cos(), th.cos() * ps.sin(), -th.sin()];
        let r0 = [ps.sin(), -ps.cos(), 0.0];
        let d0 = cross(f0, r0);
        let right = add(mul(r0, ph.cos()), mul(d0, ph.sin()));
        let down = add(mul(r0, -ph.sin()), mul(d0, ph.cos()));
        Cam {
            name: name.to_string(),
            lens,
            pos: mul(pos_mm, MM),
            fwd: f0,
            right,
            down,
            yaw: ps,
            pitch_down: th,
            roll: ph,
        }
    }

    /// Pixel of a direction in the robot frame (not necessarily unit). None more than ~86 deg off the axis.
    #[inline]
    pub fn project_dir(&self, d: V3) -> Option<(f64, f64)> {
        let zc = dot(d, self.fwd);
        let xr = dot(d, self.right);
        let yd = dot(d, self.down);
        let lat = xr.hypot(yd);
        let th = lat.atan2(zc);
        if th > 1.5 {
            return None;
        }
        let rho = self.lens.rho(th);
        let (cu, cv) = (0.5 * self.lens.w as f64, 0.5 * self.lens.h as f64);
        if lat < 1e-12 {
            return Some((cu, cv));
        }
        let s = rho / lat;
        Some((cu + xr * s, cv + yd * s))
    }

    #[inline]
    pub fn project(&self, p: V3) -> Option<(f64, f64)> {
        self.project_dir(sub(p, self.pos))
    }

    /// Unit ray in the CAMERA frame (x right, y down, z forward) through a pixel.
    #[inline]
    pub fn ray_cam(&self, u: f64, v: f64) -> V3 {
        let xc = u - 0.5 * self.lens.w as f64;
        let yc = v - 0.5 * self.lens.h as f64;
        let rho = xc.hypot(yc);
        let th = self.lens.theta(rho);
        if rho < 1e-9 {
            return [0.0, 0.0, 1.0];
        }
        let s = th.sin() / rho;
        [xc * s, yc * s, th.cos()]
    }

    /// Camera-frame direction -> robot frame.
    #[inline]
    pub fn cam_to_robot(&self, c: V3) -> V3 {
        add(add(mul(self.right, c[0]), mul(self.down, c[1])), mul(self.fwd, c[2]))
    }

    #[inline]
    pub fn ray(&self, u: f64, v: f64) -> V3 {
        self.cam_to_robot(self.ray_cam(u, v))
    }

    /// Robot-frame direction -> camera frame.
    #[inline]
    pub fn robot_to_cam(&self, d: V3) -> V3 {
        [dot(d, self.right), dot(d, self.down), dot(d, self.fwd)]
    }
}

// ----------------------------------------------------------------------------- planar pose
#[derive(Clone, Copy, Debug, Default)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub th: f64,
}

impl Pose {
    #[inline]
    pub fn to_field(&self, p: V3) -> V3 {
        let (s, c) = self.th.sin_cos();
        [self.x + c * p[0] - s * p[1], self.y + s * p[0] + c * p[1], p[2]]
    }
    #[inline]
    pub fn dir_to_field(&self, d: V3) -> V3 {
        let (s, c) = self.th.sin_cos();
        [c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]]
    }
    #[inline]
    pub fn to_robot(&self, p: V3) -> V3 {
        let (s, c) = self.th.sin_cos();
        let (dx, dy) = (p[0] - self.x, p[1] - self.y);
        [c * dx + s * dy, -s * dx + c * dy, p[2]]
    }
    #[inline]
    pub fn dir_to_robot(&self, d: V3) -> V3 {
        let (s, c) = self.th.sin_cos();
        [c * d[0] + s * d[1], -s * d[0] + c * d[1], d[2]]
    }
}

pub fn wrap_pi(a: f64) -> f64 {
    let mut a = a % (2.0 * std::f64::consts::PI);
    if a > std::f64::consts::PI {
        a -= 2.0 * std::f64::consts::PI;
    } else if a < -std::f64::consts::PI {
        a += 2.0 * std::f64::consts::PI;
    }
    a
}

// ----------------------------------------------------------------------------- field: HIVE frame
/// Capsule (segment + radius), field frame, inches. HIVE frame legs, crossbar and foot bars.
#[derive(Clone, Copy, Debug)]
pub struct Capsule {
    pub a: V3,
    pub b: V3,
    pub r: f64,
}

pub fn hive_frame() -> Vec<Capsule> {
    let mut v = Vec::new();
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            v.push(Capsule { a: [sx * 23.9, sy * 18.95, 0.0], b: [sx * 12.4, 0.0, 42.45], r: 0.6 });
        }
        v.push(Capsule { a: [sx * 24.0, -19.475, 0.5], b: [sx * 24.0, 19.475, 0.5], r: 0.6 });
    }
    v.push(Capsule { a: [-12.4, 0.0, 41.8], b: [12.4, 0.0, 41.8], r: 0.6 });
    v
}

// ----------------------------------------------------------------------------- field: AprilTags
/// One tag: id, centre, outward normal and the in-plane "up"/"right" of the printed tag, field frame, inches.
#[derive(Clone, Copy, Debug)]
pub struct Tag {
    pub id: u8,
    pub c: V3,
    pub n: V3,
    pub up: V3,
    pub right: V3,
}

impl Tag {
    /// Point of the tag plane; (bx, by) in [-1, 1] with +bx right and +by DOWN in the printed tag (-1,-1 = top-left
    /// corner of the black border).
    #[inline]
    pub fn point(&self, bx: f64, by: f64) -> V3 {
        let h = 0.5 * TAG_IN;
        add(self.c, add(mul(self.right, bx * h), mul(self.up, -by * h)))
    }
    pub fn corners(&self) -> [V3; 4] {
        [self.point(-1.0, -1.0), self.point(1.0, -1.0), self.point(1.0, 1.0), self.point(-1.0, 1.0)]
    }
}

const TAG_DX: [f64; 4] = [-6.45, -2.15, 2.15, 6.45];

/// (hive 0 = red / 1 = blue, ids, start-state centre y, z, normal y). Tag cluster 17 x 5 in on the BOTTOM face of each
/// CELL (data/biobuzz field geometry, start state). Tipped = the same cluster mirrored in y (cells swap places).
const CLUSTERS: [(usize, [u8; 4], f64, f64, f64, f64); 4] = [
    // hive, ids, cx, cy, cz, ny
    (0, [34, 35, 36, 37], -12.7416, -12.8875, 49.6661, -0.5),
    (0, [30, 31, 32, 33], -12.7416, 11.3942, 35.6471, -0.5),
    (1, [38, 39, 40, 41], 12.7584, -11.3942, 35.6471, 0.5),
    (1, [42, 43, 44, 45], 12.7584, 12.8875, 49.6661, 0.5),
];

/// The 16 tags with both rockers at their start (rest) angles. ASSUMED print orientation: the tag's bottom edge faces
/// the field centre line y = 0 (BIOBUZZ_FACTS.md: "bottom edge toward field centre").
fn tags_rest() -> Vec<Tag> {
    let mut out = Vec::with_capacity(16);
    for (hive, ids, cx, cy, cz, ny) in CLUSTERS {
        let n = unit([0.0, ny, -0.86603]);
        let t = [0.0, -n[2], n[1]]; // in-plane, perpendicular to x
        let bottom = if (t[1] > 0.0) == (cy < 0.0) { t } else { mul(t, -1.0) };
        let up = mul(bottom, -1.0);
        let right = cross(up, n);
        for (i, id) in ids.iter().enumerate() {
            // The red placards number along printed right, which reverses field x on the far CELL.
            // Two close pairs with a wider centre gap (estimated in inches from the camera captures).
            let dx = if hive == 0 { right[0] * [-6.625, -2.875, 2.875, 6.625][i] } else { TAG_DX[i] };
            out.push(Tag { id: *id, c: [cx + dx, cy, cz], n, up, right });
        }
    }
    out
}

/// All 16 tags with the rockers at `angles_deg` = [red, blue] (about the field +x axis, the physics' `hive_angle_deg`):
/// the start-state clusters turned with their rocker about its pivot.
pub fn tags_at(angles_deg: [f64; 2]) -> Vec<Tag> {
    let mut out = tags_rest();
    for (k, t) in out.iter_mut().enumerate() {
        let hive = CLUSTERS[k / 4].0;
        let a = (angles_deg[hive] - HIVE_REST_DEG[hive]).to_radians();
        if a == 0.0 {
            continue;
        }
        let pv = HIVE_PIVOT[hive];
        t.c = rot_x_about(t.c, pv, a);
        t.n = rot_x_dir(t.n, a);
        t.up = rot_x_dir(t.up, a);
        t.right = rot_x_dir(t.right, a);
    }
    out
}

/// All 16 tags for the HIVE states `tipped = [red, blue]` (each rocker at its start angle or at the other stop).
/// 2026-12-08: a tipped cluster is the start cluster TURNED about the pivot (the same ids stay on the same CELL). The first
/// version mirrored each cluster in y, which put the other CELL's ids at the mirrored place (positions and orientations are
/// identical, the ids of the two clusters of a HIVE were swapped).
pub fn tags(tipped: [bool; 2]) -> Vec<Tag> {
    let a = |h: usize| if tipped[h] { -HIVE_REST_DEG[h] } else { HIVE_REST_DEG[h] };
    tags_at([a(0), a(1)])
}

// ----------------------------------------------------------------------------- field: HIVE rockers
/// Pivot of each rocker (0 red, 1 blue), field frame, inches (CAD: bearing bores, axis along x at z 43.95).
pub const HIVE_PIVOT: [V3; 2] = [[-12.7416, 0.0, 43.9497], [12.7584, 0.0, 43.9497]];
/// Start angle of each rocker about the field +x axis (red: audience CELL up = -30, blue: scoring CELL up = +30).
pub const HIVE_REST_DEG: [f64; 2] = [-30.0, 30.0];
/// The rocker rests on stops at +-30 deg.
pub const HIVE_STOP_DEG: f64 = 30.0;

/// Rotation about the field x axis through `pivot` by `a` rad (+ turns +y toward +z).
#[inline]
pub fn rot_x_about(p: V3, pivot: V3, a: f64) -> V3 {
    let (s, c) = a.sin_cos();
    let (dy, dz) = (p[1] - pivot[1], p[2] - pivot[2]);
    [p[0], pivot[1] + dy * c - dz * s, pivot[2] + dy * s + dz * c]
}
#[inline]
pub fn rot_x_dir(d: V3, a: f64) -> V3 {
    rot_x_about(d, [0.0; 3], a)
}

/// One CELL as a closed pentagonal prism: 0..5 the mouth pentagon (CAD front Goal Rib outline; vertex order bottom-left,
/// bottom-right, shoulder, gable apex, shoulder), 5..10 the same 12.0 in deeper (the back wall). The bottom edge is
/// lowered 1.10 in so the bottom face is the plane of the tag cluster (the bottom skin sits below the rib).
pub type CellPrism = [V3; 10];

/// RED rocker at its start angle: (mouth pentagon, outward mouth normal) of the audience and the scoring CELL
/// (data/biobuzz/cad/field_geometry_extracted.json). BLUE = the same rocker turned 180 deg about z, at x = +12.7584.
const RED_CELLS_REST: [([V3; 5], V3); 2] = [
    (
        [[-23.232, -18.777, 54.3408], [-2.251, -18.777, 54.3408], [-2.251, -15.652, 59.7535], [-12.7415, -12.063, 65.9699], [-23.232, -15.652, 59.7535]],
        [0.0, -0.86603, 0.5],
    ),
    (
        [[-23.232, 18.3872, 32.8842], [-2.251, 18.3872, 32.8842], [-2.251, 21.5122, 38.2969], [-12.7415, 25.1012, 44.5132], [-23.232, 21.5122, 38.2969]],
        [0.0, 0.86603, -0.5],
    ),
];
const CELL_DEPTH_IN: f64 = 12.018;
const CELL_FLOOR_DROP_IN: f64 = 1.10;

fn cell_prism_rest(hive: usize, cell: usize) -> CellPrism {
    let (pent, nrm) = RED_CELLS_REST[cell];
    let mut front = pent;
    let bm = mul(add(pent[0], pent[1]), 0.5);
    let vd = sub(pent[3], bm);
    let vd = unit(sub(vd, mul(nrm, dot(vd, nrm))));
    front[0] = sub(front[0], mul(vd, CELL_FLOOR_DROP_IN));
    front[1] = sub(front[1], mul(vd, CELL_FLOOR_DROP_IN));
    let mut p = [[0.0; 3]; 10];
    for i in 0..5 {
        p[i] = front[i];
        p[5 + i] = sub(front[i], mul(nrm, CELL_DEPTH_IN));
    }
    if hive == 1 {
        let (rx, bx) = (HIVE_PIVOT[0][0], HIVE_PIVOT[1][0]);
        for q in p.iter_mut() {
            *q = [bx - (q[0] - rx), -q[1], q[2]];
        }
    }
    p
}

/// The two CELL prisms of rocker `hive` (0 red, 1 blue) at `angle_deg` about the field +x axis.
pub fn rocker_cells(hive: usize, angle_deg: f64) -> [CellPrism; 2] {
    let a = (angle_deg - HIVE_REST_DEG[hive]).to_radians();
    let pv = HIVE_PIVOT[hive];
    let mut out = [cell_prism_rest(hive, 0), cell_prism_rest(hive, 1)];
    for c in out.iter_mut() {
        for q in c.iter_mut() {
            *q = rot_x_about(*q, pv, a);
        }
    }
    out
}

/// Faces of a prism as vertex index lists (outward order not guaranteed; use `prism_planes`).
pub const PRISM_FACES: [&[usize]; 7] = [&[0, 1, 2, 3, 4], &[5, 6, 7, 8, 9], &[0, 1, 6, 5], &[1, 2, 7, 6], &[2, 3, 8, 7], &[3, 4, 9, 8], &[4, 0, 5, 9]];

/// Outward plane (unit normal n, offset d: n . p <= d inside) of every face of a convex prism.
pub fn prism_planes(p: &CellPrism) -> [(V3, f64); 7] {
    let mut c = [0.0; 3];
    for q in p {
        c = add(c, mul(*q, 0.1));
    }
    let mut out = [([0.0; 3], 0.0); 7];
    for (k, f) in PRISM_FACES.iter().enumerate() {
        let n = unit(cross(sub(p[f[1]], p[f[0]]), sub(p[f[2]], p[f[0]])));
        let n = if dot(n, sub(p[f[0]], c)) < 0.0 { mul(n, -1.0) } else { n };
        out[k] = (n, dot(n, p[f[0]]));
    }
    out
}

/// Ray / convex prism: (t, index of the face hit) of the entry point, if the ray enters it at t > 0.
pub fn ray_prism(o: V3, d: V3, planes: &[(V3, f64); 7]) -> Option<(f64, usize)> {
    let (mut tn, mut tf, mut face) = (f64::NEG_INFINITY, f64::INFINITY, 0usize);
    for (k, (n, off)) in planes.iter().enumerate() {
        let den = dot(*n, d);
        let dist = off - dot(*n, o);
        if den.abs() < 1e-12 {
            if dist < 0.0 {
                return None;
            }
            continue;
        }
        let t = dist / den;
        if den < 0.0 {
            if t > tn {
                tn = t;
                face = k;
            }
        } else if t < tf {
            tf = t;
        }
        if tn > tf {
            return None;
        }
    }
    if tn > 1e-9 && tn <= tf {
        Some((tn, face))
    } else {
        None
    }
}

/// The printed panel on each A-frame of the HIVE structure (rules 9.6.1: "a panel is attached to each side of the frame
/// with the BIOBUZZ logo"; may be absent): the triangle of the two legs, field frame.
pub fn frame_panels() -> [[V3; 3]; 2] {
    [
        [[-24.2808, -18.5, 0.45], [-24.2808, 18.5, 0.45], [-12.2426, 0.0, 41.4]],
        [[24.2956, -18.5, 0.45], [24.2956, 18.5, 0.45], [12.2574, 0.0, 41.4]],
    ]
}

/// Ray / triangle (Moller-Trumbore): t > 0 of the hit.
pub fn ray_tri(o: V3, d: V3, t: &[V3; 3]) -> Option<f64> {
    let e1 = sub(t[1], t[0]);
    let e2 = sub(t[2], t[0]);
    let pv = cross(d, e2);
    let det = dot(e1, pv);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let tv = sub(o, t[0]);
    let u = dot(tv, pv) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let qv = cross(tv, e1);
    let v = dot(d, qv) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let tt = dot(e2, qv) * inv;
    if tt > 1e-9 {
        Some(tt)
    } else {
        None
    }
}
