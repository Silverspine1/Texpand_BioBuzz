//! Simulated camera feed: a small ray-caster of the BIOBUZZ field seen from a camera mount on the robot, with the
//! ground truth. Host only (JPEG round trip so the detector sees compression artefacts).
//! Not a physical renderer: flat shading, hashed textures. It exists so the detectors can be run and scored without
//! the cameras; it shares the geometry (lens, tags, HIVE frame) with the detector, so it cannot find lens-model errors.

use crate::geom::*;
use crate::tagdb::TagDb;

#[derive(Clone, Debug)]
pub struct Bot {
    pub pose: Pose,
    pub half: [f64; 2],
    pub h: f64,
    pub body: [u8; 3],
    pub plate: [u8; 3],
    pub id: usize,
}

#[derive(Clone)]
pub struct Scene {
    pub tipped: [bool; 2],
    pub balls: Vec<V3>,
    pub bots: Vec<Bot>,
    pub gain: f64,
    pub seed: u32,
}

pub struct Renderer {
    pub tags_by_state: Vec<Vec<Tag>>, // index = red_tipped + 2 * blue_tipped
    pub db: TagDb,
    pub frame: Vec<Capsule>,
}

#[inline]
fn hash(mut x: u32) -> u32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846ca68b);
    x ^= x >> 16;
    x
}
#[inline]
fn hf(x: i32, y: i32, s: u32) -> f64 {
    (hash((x as u32).wrapping_mul(73856093) ^ (y as u32).wrapping_mul(19349663) ^ s) & 0xffff) as f64 / 65535.0
}

#[derive(Clone, Copy)]
struct Hit {
    t: f64,
    col: [f64; 3],
}

impl Renderer {
    pub fn new() -> Renderer {
        let mut tags_by_state = Vec::new();
        for s in 0..4 {
            tags_by_state.push(tags([s & 1 == 1, s & 2 == 2]));
        }
        Renderer { tags_by_state, db: TagDb::new(), frame: hive_frame() }
    }

    fn tag_texture(&self, tg: &Tag, q: V3) -> Option<f64> {
        let h = 0.5 * TAG_IN;
        let d = sub(q, tg.c);
        let bx = dot(d, tg.right) / h;
        let by = -dot(d, tg.up) / h;
        if bx.abs() > 1.0 || by.abs() > 1.0 {
            return None;
        }
        let mx = (((bx + 1.0) * 4.0) as usize).min(7);
        let my = (((by + 1.0) * 4.0) as usize).min(7);
        let k = self.db.index(tg.id).unwrap();
        Some(if self.db.pat[k][my * 8 + mx] == 1 { 1.0 } else { 0.0 })
    }

    /// Is the robot-frame point hidden from the camera by another robot (for the evaluation's ground truth)?
    pub fn occluded(&self, cam: &Cam, own: Pose, sc: &Scene, p_robot: V3) -> bool {
        let o = own.to_field(cam.pos);
        let target = own.to_field(p_robot);
        let dv = sub(target, o);
        let dist = norm(dv);
        let d = mul(dv, 1.0 / dist);
        if sc.bots.iter().any(|b| ray_box(b, o, d).map(|(t, _, _)| t < dist - 1.0).unwrap_or(false)) {
            return true;
        }
        if self.frame.iter().any(|c| ray_cyl(o, d, c.a, c.b, c.r + 0.3).map(|t| t < dist - 1.0).unwrap_or(false)) {
            return true;
        }
        // HIVE cell panels (21 x 8.6 in planes of the tag clusters)
        let st = sc.tipped[0] as usize + 2 * sc.tipped[1] as usize;
        let tg = &self.tags_by_state[st];
        for cl in 0..4 {
            let t0 = &tg[cl * 4];
            let cc = [(t0.c[0] + tg[cl * 4 + 3].c[0]) * 0.5, t0.c[1], t0.c[2]];
            let den = dot(d, t0.n);
            if den.abs() < 1e-9 {
                continue;
            }
            let t = dot(sub(cc, o), t0.n) / den;
            if t > 0.0 && t < dist - 1.0 {
                let dd = sub(add(o, mul(d, t)), cc);
                if dot(dd, [1.0, 0.0, 0.0]).abs() < 10.5 && dot(dd, t0.up).abs() < 4.3 {
                    return true;
                }
            }
        }
        false
    }

    /// RGB frame (w x h) seen by `cam` mounted on a robot at `own`. `selfmask`: 160 x 120 block mask of the own robot.
    pub fn render(&self, cam: &Cam, own: Pose, selfmask: &[u8], sc: &Scene) -> Vec<u8> {
        let (w, h) = (cam.lens.w, cam.lens.h);
        let mut img = vec![0u8; w * h * 3];
        let nthreads = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4).min(8);
        let rows_per = (h + nthreads - 1) / nthreads;
        std::thread::scope(|s| {
            for (ci, chunk) in img.chunks_mut(rows_per * w * 3).enumerate() {
                let me = &*self;
                s.spawn(move || {
                    for (ry, row) in chunk.chunks_mut(w * 3).enumerate() {
                        let y = ci * rows_per + ry;
                        for x in 0..w {
                            let c = me.shade(cam, own, selfmask, sc, x, y);
                            row[x * 3] = c[0];
                            row[x * 3 + 1] = c[1];
                            row[x * 3 + 2] = c[2];
                        }
                    }
                });
            }
        });
        img
    }

    fn shade(&self, cam: &Cam, own: Pose, selfmask: &[u8], sc: &Scene, x: usize, y: usize) -> [u8; 3] {
        let noise = |c: f64, k: u32| -> f64 { c + 6.0 * (hf(x as i32, y as i32, sc.seed.wrapping_add(k)) - 0.5) };
        if !selfmask.is_empty() && selfmask[(y / 8) * 160 + x / 8] != 0 {
            let v = 70.0 + 20.0 * hf((x / 5) as i32, (y / 5) as i32, 7);
            return q([noise(v, 1), noise(v, 2), noise(v + 4.0, 3)], sc.gain);
        }
        let dr = cam.ray(x as f64 + 0.5, y as f64 + 0.5);
        let d = own.dir_to_field(dr);
        let o = own.to_field(cam.pos);
        let mut best = Hit { t: f64::INFINITY, col: [0.0; 3] };
        // floor (and venue floor outside the field)
        if d[2] < -1e-9 {
            let t = -o[2] / d[2];
            let p = add(o, mul(d, t));
            let inside = p[0].abs() < HALF_IN && p[1].abs() < HALF_IN;
            let col = if inside {
                let tx = ((p[0] + 70.5) / 23.5).floor() as i32;
                let ty = ((p[1] + 70.5) / 23.5).floor() as i32;
                let mut v = 84.0 + 7.0 * (hf(tx, ty, 11) - 0.5) + 0.05 * p[1];
                for s in [-47.0, -23.5, 0.0, 23.5, 47.0] {
                    if (p[0] - s).abs() < 0.35 || (p[1] - s).abs() < 0.35 {
                        v += 22.0;
                    }
                }
                v += 4.0 * (hf((p[0] * 3.0) as i32, (p[1] * 3.0) as i32, 5) - 0.5);
                [v, v, v + 2.0]
            } else if p[0].abs() < HALF_IN + 1.0 && p[1].abs() < HALF_IN + 1.0 {
                [25.0, 25.0, 28.0] // wall base
            } else {
                let v = 150.0 + 18.0 * (hf((p[0] * 0.5) as i32, (p[1] * 0.5) as i32, 3) - 0.5);
                [v, v - 6.0, v - 12.0]
            };
            best = Hit { t, col };
        } else {
            // venue behind the field: bands of colour by elevation
            let e = d[2].clamp(-1.0, 1.0);
            let bandv = 120.0 + 60.0 * hf((d[1].atan2(d[0]) * 40.0) as i32, (e * 30.0) as i32, 9) - 30.0 * e;
            best = Hit { t: 1e9, col: [bandv, bandv - 5.0, bandv - 10.0] };
        }
        // wall rim (top rail of the clear wall)
        for (axis, side) in [(0usize, 1.0), (0, -1.0), (1, 1.0), (1, -1.0)] {
            if d[axis].abs() > 1e-9 {
                let t = (side * (HALF_IN + 0.5) - o[axis]) / d[axis];
                if t > 0.0 && t < best.t {
                    let p = add(o, mul(d, t));
                    let other = 1 - axis;
                    if p[2] > WALL_H && p[2] < WALL_H + 0.6 && p[other].abs() < HALF_IN + 1.0 {
                        best = Hit { t, col: [40.0, 40.0, 42.0] };
                    }
                }
            }
        }
        // HIVE frame
        for c in &self.frame {
            if let Some(t) = ray_cyl(o, d, c.a, c.b, c.r) {
                if t < best.t {
                    let v = 150.0 + 25.0 * (hf((x / 3) as i32, (y / 3) as i32, 17) - 0.5);
                    best = Hit { t, col: [v, v, v + 6.0] };
                }
            }
        }
        // HIVE cells: coloured panel + tag cluster plate
        let st = sc.tipped[0] as usize + 2 * sc.tipped[1] as usize;
        let tg = &self.tags_by_state[st];
        for cl in 0..4 {
            let t0 = &tg[cl * 4];
            let nrm = t0.n;
            let cc = [(t0.c[0] + tg[cl * 4 + 3].c[0]) * 0.5, t0.c[1], t0.c[2]];
            let den = dot(d, nrm);
            if den.abs() < 1e-9 {
                continue;
            }
            let t = dot(sub(cc, o), nrm) / den;
            if t <= 0.0 || t >= best.t {
                continue;
            }
            let p = add(o, mul(d, t));
            let dd = sub(p, cc);
            let lx = dot(dd, [1.0, 0.0, 0.0]);
            let ly = dot(dd, t0.up);
            if lx.abs() < 10.5 && ly.abs() < 4.3 {
                let mut col = if cl < 2 { [150.0, 35.0, 35.0] } else { [35.0, 60.0, 150.0] };
                if lx.abs() < 8.8 && ly.abs() < 2.6 {
                    col = [235.0, 235.0, 235.0];
                    for k in 0..4 {
                        if let Some(v) = self.tag_texture(&tg[cl * 4 + k], p) {
                            let g = 22.0 + 215.0 * v;
                            col = [g, g, g];
                        }
                    }
                }
                best = Hit { t, col };
            }
        }
        // balls
        for b in &sc.balls {
            if let Some(t) = ray_sphere(o, d, *b, BALL_R) {
                if t < best.t {
                    let p = add(o, mul(d, t));
                    let nrm = unit(sub(p, *b));
                    let sh = 0.65 + 0.35 * nrm[2].max(-0.2);
                    let l = [(p[0] - b[0]) * 7.0, (p[1] - b[1]) * 7.0, (p[2] - b[2]) * 7.0];
                    let hole = hf(l[0].round() as i32 * 5 + l[2].round() as i32, l[1].round() as i32 * 3 + l[2].round() as i32, 31) < 0.30
                        && ((l[0].fract().abs() - 0.5).abs() < 0.18 || (l[1].fract().abs() - 0.5).abs() < 0.18);
                    let k = if hole { 0.25 } else { 1.0 };
                    best = Hit { t, col: [235.0 * sh * k, 205.0 * sh * k, 28.0 * sh * k] };
                }
            }
        }
        // other robots
        for bot in &sc.bots {
            if let Some((t, nl, pl)) = ray_box(bot, o, d) {
                if t < best.t {
                    let mut col = [bot.body[0] as f64, bot.body[1] as f64, bot.body[2] as f64];
                    let shade = 0.75 + 0.25 * nl[2].max(0.0) + 0.1 * nl[0].abs();
                    if nl[2] < 0.5 {
                        // side face: coloured plate on the upper half, dark under-skirt on the lowest 1.5 in
                        let zz = pl[2];
                        let along = if nl[0].abs() > 0.5 { pl[1] } else { pl[0] };
                        if zz > 7.0 && zz < 12.5 && along.abs() < 5.0 {
                            col = [bot.plate[0] as f64, bot.plate[1] as f64, bot.plate[2] as f64];
                            if (along * 1.6).sin() > 0.9 && zz > 8.0 && zz < 11.0 {
                                col = [240.0, 240.0, 240.0];
                            }
                        }
                        if zz < 1.6 {
                            col = [18.0, 18.0, 20.0];
                        }
                    }
                    col = [col[0] * shade, col[1] * shade, col[2] * shade];
                    best = Hit { t, col };
                }
            }
        }
        q([noise(best.col[0], 1), noise(best.col[1], 2), noise(best.col[2], 3)], sc.gain)
    }
}

#[inline]
fn q(c: [f64; 3], gain: f64) -> [u8; 3] {
    [(c[0] * gain).clamp(0.0, 255.0) as u8, (c[1] * gain).clamp(0.0, 255.0) as u8, (c[2] * gain).clamp(0.0, 255.0) as u8]
}

fn ray_sphere(o: V3, d: V3, c: V3, r: f64) -> Option<f64> {
    let oc = sub(o, c);
    let b = dot(oc, d);
    let cc = dot(oc, oc) - r * r;
    let h = b * b - cc;
    if h < 0.0 {
        return None;
    }
    let t = -b - h.sqrt();
    if t > 0.0 {
        Some(t)
    } else {
        None
    }
}

fn ray_cyl(o: V3, d: V3, a: V3, b: V3, r: f64) -> Option<f64> {
    let ba = sub(b, a);
    let oa = sub(o, a);
    let baba = dot(ba, ba);
    let bard = dot(ba, d);
    let baoa = dot(ba, oa);
    let k2 = baba - bard * bard;
    if k2.abs() < 1e-12 {
        return None;
    }
    let k1 = baba * dot(oa, d) - baoa * bard;
    let k0 = baba * dot(oa, oa) - baoa * baoa - r * r * baba;
    let hh = k1 * k1 - k2 * k0;
    if hh < 0.0 {
        return None;
    }
    let t = (-k1 - hh.sqrt()) / k2;
    let y = baoa + t * bard;
    if t > 0.0 && y > 0.0 && y < baba {
        Some(t)
    } else {
        None
    }
}

/// (t, face normal in the robot's local frame, hit point in the robot's local frame with z up from the floor)
fn ray_box(b: &Bot, o: V3, d: V3) -> Option<(f64, V3, V3)> {
    let ol = b.pose.to_robot(o);
    let dl = b.pose.dir_to_robot(d);
    let lo = [-b.half[0], -b.half[1], 0.0];
    let hi = [b.half[0], b.half[1], b.h];
    let (mut tn, mut tf) = (-f64::INFINITY, f64::INFINITY);
    let mut nrm = [0.0; 3];
    for a in 0..3 {
        if dl[a].abs() < 1e-12 {
            if ol[a] < lo[a] || ol[a] > hi[a] {
                return None;
            }
            continue;
        }
        let (mut t1, mut t2) = ((lo[a] - ol[a]) / dl[a], (hi[a] - ol[a]) / dl[a]);
        let mut s = -1.0;
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
            s = 1.0;
        }
        if t1 > tn {
            tn = t1;
            nrm = [0.0; 3];
            nrm[a] = s;
        }
        tf = tf.min(t2);
        if tn > tf {
            return None;
        }
    }
    if tn <= 0.0 {
        return None;
    }
    Some((tn, nrm, add(ol, mul(dl, tn))))
}

// ----------------------------------------------------------------------------- JPEG round trip
pub fn jpeg_roundtrip(rgb: &[u8], w: usize, h: usize, quality: u8) -> (Vec<u8>, Vec<u8>) {
    let mut jpg = Vec::new();
    let enc = jpeg_encoder::Encoder::new(&mut jpg, quality);
    enc.encode(rgb, w as u16, h as u16, jpeg_encoder::ColorType::Rgb).unwrap();
    let mut dec = jpeg_decoder::Decoder::new(&jpg[..]);
    let px = dec.decode().unwrap();
    (jpg, px)
}
