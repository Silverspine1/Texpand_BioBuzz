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
/// SVPRO IMX335, 138 x 101 deg on 1280 x 960: rho = f sin(k theta) / k, k and f fitted to the two quoted FOVs (ASSUMED
/// distortion; calibrate with a checkerboard before trusting the periphery).
#[derive(Clone, Copy, Debug)]
pub struct Lens {
    pub w: usize,
    pub h: usize,
    pub k: f64,
    pub f: f64,
}

impl Lens {
    pub fn new(w: usize, h: usize) -> Lens {
        Lens { w, h, k: 0.463, f: 560.0 * w as f64 / 1280.0 }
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

/// All 16 tags for the HIVE states `tipped = [red, blue]`. ASSUMED print orientation: the tag's bottom edge faces the
/// field centre line y = 0 (BIOBUZZ_FACTS.md: "bottom edge toward field centre").
pub fn tags(tipped: [bool; 2]) -> Vec<Tag> {
    let mut out = Vec::with_capacity(16);
    for (hive, ids, cx, cy, cz, ny) in CLUSTERS {
        let (cy, ny) = if tipped[hive] { (-cy, -ny) } else { (cy, ny) };
        let n = unit([0.0, ny, -0.86603]);
        let t = [0.0, -n[2], n[1]]; // in-plane, perpendicular to x
        let bottom = if (t[1] > 0.0) == (cy < 0.0) { t } else { mul(t, -1.0) };
        let up = mul(bottom, -1.0);
        let right = cross(up, n);
        for (i, id) in ids.iter().enumerate() {
            out.push(Tag { id: *id, c: [cx + TAG_DX[i], cy, cz], n, up, right });
        }
    }
    out
}
