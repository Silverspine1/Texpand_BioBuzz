//! libodo3.so: three-wheel arc odometry + track-width / perpendicular-offset tuning.
//!
//! Frame: x forward, y left, heading counter-clockwise positive (radians, not wrapped).
//! Pods: left and right are parallel to x, `track_cm` apart; the back pod measures y and sits
//! `perp_offset_cm` forward of the rotation centre (negative = behind it).
//! Tick directions are fixed in Java before the call: forward motion must increase left and right,
//! moving left must increase back, turning counter-clockwise must increase (right - left).

use std::ffi::c_void;
use std::f64::consts::TAU;
use std::panic::{catch_unwind, AssertUnwindSafe};

pub struct Odo {
    pub x: f64,
    pub y: f64,
    pub h: f64,
    pub cm_per_tick: f64,
    pub track_cm: f64,
    pub perp_offset_cm: f64,
    last: [i32; 3],
    init: bool,
    /// raw ticks [left, right, back] summed since tune_begin
    tune: [i64; 3],
}

impl Odo {
    pub fn new(cm_per_tick: f64, track_cm: f64, perp_offset_cm: f64) -> Option<Odo> {
        let mut o = Odo { x: 0.0, y: 0.0, h: 0.0, cm_per_tick: 0.0, track_cm: 0.0, perp_offset_cm: 0.0, last: [0; 3], init: false, tune: [0; 3] };
        if o.set_params(cm_per_tick, track_cm, perp_offset_cm) { Some(o) } else { None }
    }

    pub fn set_params(&mut self, cm_per_tick: f64, track_cm: f64, perp_offset_cm: f64) -> bool {
        if !(cm_per_tick.is_finite() && cm_per_tick > 0.0 && track_cm.is_finite() && track_cm > 0.0 && perp_offset_cm.is_finite()) {
            return false;
        }
        self.cm_per_tick = cm_per_tick;
        self.track_cm = track_cm;
        self.perp_offset_cm = perp_offset_cm;
        true
    }

    /// ticks = [left, right, back], raw encoder positions (int wrap-around is handled).
    pub fn update(&mut self, t: [i32; 3]) {
        if !self.init {
            self.last = t;
            self.init = true;
            return;
        }
        let d = [
            t[0].wrapping_sub(self.last[0]) as i64,
            t[1].wrapping_sub(self.last[1]) as i64,
            t[2].wrapping_sub(self.last[2]) as i64,
        ];
        self.last = t;
        for i in 0..3 {
            self.tune[i] += d[i];
        }
        let k = self.cm_per_tick;
        let (dl, dr, db) = (d[0] as f64 * k, d[1] as f64 * k, d[2] as f64 * k);
        let dth = (dr - dl) / self.track_cm;
        let fwd = 0.5 * (dl + dr);
        let strafe = db - self.perp_offset_cm * dth;
        // constant-curvature arc over the step
        let (s, c) = if dth.abs() < 1e-6 {
            (1.0 - dth * dth / 6.0, dth / 2.0)
        } else {
            (dth.sin() / dth, (1.0 - dth.cos()) / dth)
        };
        let lx = s * fwd - c * strafe;
        let ly = c * fwd + s * strafe;
        let (sh, ch) = self.h.sin_cos();
        self.x += ch * lx - sh * ly;
        self.y += sh * lx + ch * ly;
        self.h += dth;
    }

    pub fn set_pose(&mut self, x: f64, y: f64, h: f64) {
        self.x = x;
        self.y = y;
        self.h = h;
    }

    pub fn tune_begin(&mut self) {
        self.tune = [0; 3];
    }

    /// Turns measured since tune_begin with the current track width (signed, CCW positive).
    pub fn tune_turns(&self) -> f64 {
        (self.tune[1] - self.tune[0]) as f64 * self.cm_per_tick / self.track_cm / TAU
    }

    /// Track width that makes the rotation since tune_begin equal exactly `turns` full turns.
    /// The robot must end at the same heading it started at. NaN if there was no rotation.
    pub fn tune_track_width(&self, turns: f64) -> f64 {
        let diff = (self.tune[1] - self.tune[0]) as f64 * self.cm_per_tick;
        if !(turns.abs() >= 0.5) || diff.abs() < 1.0 {
            return f64::NAN;
        }
        diff.abs() / (TAU * turns.abs())
    }

    /// Back-pod forward offset that cancels the back pod's reading over the same spin (pure rotation
    /// has no sideways motion). NaN if there was no rotation.
    pub fn tune_perp_offset(&self, turns: f64) -> f64 {
        let diff = (self.tune[1] - self.tune[0]) as f64;
        if !(turns.abs() >= 0.5) || diff == 0.0 {
            return f64::NAN;
        }
        let dth = diff.signum() * TAU * turns.abs();
        self.tune[2] as f64 * self.cm_per_tick / dth
    }
}

// ---------------------------------------------------------------- JNI (no JNIEnv calls)
// Symbols are bound to the Java class org.firstinspires.ftc.teamcode.rustodo.RustOdoTuner:
// renaming or moving that class needs the same change here.
type Env = *mut c_void;
type Cls = *mut c_void;

fn guard<T>(fail: T, f: impl FnOnce() -> T) -> T {
    catch_unwind(AssertUnwindSafe(f)).unwrap_or(fail)
}

fn with<T>(h: i64, fail: T, f: impl FnOnce(&mut Odo) -> T) -> T {
    if h == 0 {
        return fail;
    }
    // SAFETY: h comes from nativeCreate and is freed only by nativeFree.
    guard(fail, || f(unsafe { &mut *(h as *mut Odo) }))
}

/// Returns a handle, 0 if the parameters are invalid.
#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeCreate(_e: Env, _c: Cls, cm_per_tick: f64, track_cm: f64, perp_cm: f64) -> i64 {
    guard(0, || match Odo::new(cm_per_tick, track_cm, perp_cm) {
        Some(o) => Box::into_raw(Box::new(o)) as i64,
        None => 0,
    })
}

/// 0 ok, -1 invalid parameters or handle (old parameters kept).
#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeSetParams(_e: Env, _c: Cls, h: i64, cm_per_tick: f64, track_cm: f64, perp_cm: f64) -> i32 {
    with(h, -1, |o| if o.set_params(cm_per_tick, track_cm, perp_cm) { 0 } else { -1 })
}

/// 0 ok, -1 error.
#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeUpdate(_e: Env, _c: Cls, h: i64, l: i32, r: i32, b: i32) -> i32 {
    with(h, -1, |o| {
        o.update([l, r, b]);
        0
    })
}

#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeX(_e: Env, _c: Cls, h: i64) -> f64 {
    with(h, f64::NAN, |o| o.x)
}

#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeY(_e: Env, _c: Cls, h: i64) -> f64 {
    with(h, f64::NAN, |o| o.y)
}

/// Radians, counter-clockwise positive, not wrapped.
#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeHeading(_e: Env, _c: Cls, h: i64) -> f64 {
    with(h, f64::NAN, |o| o.h)
}

#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeSetPose(_e: Env, _c: Cls, h: i64, x: f64, y: f64, hd: f64) {
    with(h, (), |o| o.set_pose(x, y, hd))
}

#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeTuneBegin(_e: Env, _c: Cls, h: i64) {
    with(h, (), |o| o.tune_begin())
}

#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeTuneTurns(_e: Env, _c: Cls, h: i64) -> f64 {
    with(h, f64::NAN, |o| o.tune_turns())
}

#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeTuneTrackWidth(_e: Env, _c: Cls, h: i64, turns: f64) -> f64 {
    with(h, f64::NAN, |o| o.tune_track_width(turns))
}

#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeTunePerpOffset(_e: Env, _c: Cls, h: i64, turns: f64) -> f64 {
    with(h, f64::NAN, |o| o.tune_perp_offset(turns))
}

#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeFree(_e: Env, _c: Cls, h: i64) {
    if h != 0 {
        guard((), || unsafe { drop(Box::from_raw(h as *mut Odo)) });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // goBILDA 4-bar pod: 19.89436789 ticks/mm
    const K: f64 = 1.0 / 198.9436789;

    /// Pod ticks for a robot moving (fwd, left) cm and rotating dth rad about its centre, in `n` steps,
    /// for a robot whose true track width is `track` and back pod sits `off` cm forward of the centre.
    fn drive(o: &mut Odo, acc: &mut [f64; 3], fwd: f64, left: f64, dth: f64, n: usize, track: f64, off: f64) {
        for _ in 0..n {
            let (f, l, a) = (fwd / n as f64, left / n as f64, dth / n as f64);
            acc[0] += (f - a * track / 2.0) / K;
            acc[1] += (f + a * track / 2.0) / K;
            acc[2] += (l + a * off) / K;
            o.update([acc[0].round() as i32, acc[1].round() as i32, acc[2].round() as i32]);
        }
    }

    #[test]
    fn tune_recovers_track_and_offset_from_a_wrong_guess() {
        let (track, off) = (27.31, -8.6);
        let mut o = Odo::new(K, 24.2, 9.4).unwrap();
        let mut acc = [1000.0, -50.0, 7.0];
        o.update([1000, -50, 7]);
        for &turns in &[5.0, -5.0, 3.0] {
            o.tune_begin();
            drive(&mut o, &mut acc, 0.0, 0.0, TAU * turns, 4000, track, off);
            let t = o.tune_track_width(turns);
            let p = o.tune_perp_offset(turns);
            assert!((t - track).abs() < 0.01, "track {t}");
            assert!((p - off).abs() < 0.01, "offset {p}");
        }
        // a 13 % wrong guess reads 5 real turns as ~5.6, so the turn count must come from the driver
        assert!((o.tune_turns() - 3.0 * track / 24.2).abs() < 0.01);
        // after applying the result the next spin reads the true count
        o.set_params(K, o.tune_track_width(3.0), o.tune_perp_offset(3.0));
        o.tune_begin();
        drive(&mut o, &mut acc, 0.0, 0.0, TAU * 5.0, 4000, track, off);
        assert!((o.tune_turns() - 5.0).abs() < 1e-3, "{}", o.tune_turns());
    }

    #[test]
    fn tuned_values_give_a_closed_square() {
        let (track, off) = (27.31, -8.6);
        let mut o = Odo::new(K, track, off).unwrap();
        let mut acc = [0.0; 3];
        o.update([0, 0, 0]);
        for _ in 0..4 {
            drive(&mut o, &mut acc, 100.0, 0.0, 0.0, 200, track, off);
            drive(&mut o, &mut acc, 0.0, 0.0, TAU / 4.0, 200, track, off);
        }
        drive(&mut o, &mut acc, 30.0, 40.0, 0.0, 200, track, off);
        assert!((o.x - 30.0).abs() < 0.05 && (o.y - 40.0).abs() < 0.05, "{} {}", o.x, o.y);
        assert!((o.h - TAU).abs() < 1e-3);
    }

    #[test]
    fn jni_entries_reject_bad_input() {
        let f = Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeCreate;
        let n = std::ptr::null_mut();
        assert_eq!(f(n, n, K, 0.0, 0.0), 0);
        assert_eq!(f(n, n, f64::NAN, 25.0, 0.0), 0);
        assert_eq!(Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeUpdate(n, n, 0, 1, 2, 3), -1);
        let h = f(n, n, K, 25.0, 0.0);
        assert_ne!(h, 0);
        assert_eq!(Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeSetParams(n, n, h, K, -1.0, 0.0), -1);
        assert!(Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeTuneTrackWidth(n, n, h, 5.0).is_nan());
        Java_org_firstinspires_ftc_teamcode_rustodo_RustOdoTuner_nativeFree(n, n, h);
    }
}
