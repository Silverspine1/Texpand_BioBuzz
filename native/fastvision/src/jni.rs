//! JNI entry points (org.firstinspires.ftc.teamcode.fastvision.FastVision). Only primitives cross the boundary: pixel
//! buffers are OpenCV Mats passed by Mat.dataAddr() (zero copy), results are written into a caller-owned CV_64F Mat. No
//! JNIEnv calls. Every entry point is wrapped in catch_unwind: a panic returns an error code and poisons the handle instead
//! of aborting the RC app. Computation only: no hardware access.
//!
//! A handle can be used from several threads at once (different cameras in parallel; one camera at a time).

use crate::geom::Pose;
use crate::pipeline::Config;
use crate::system::*;
use std::ffi::c_void;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, Ordering};

type Env = *mut c_void;
type Cls = *mut c_void;

struct Handle {
    sys: VisionSystem,
    w: usize,
    h: usize,
    poisoned: AtomicBool,
}

/// w, h: the image size of the cameras (1280 x 960 for the SVPRO modules; any 4:3 size works, the lens scales).
#[no_mangle]
pub extern "C" fn Java_org_firstinspires_ftc_teamcode_fastvision_FastVision_create(_e: Env, _c: Cls, w: i32, h: i32) -> i64 {
    if w < 160 || h < 120 || w > 4000 || h > 4000 {
        return 0;
    }
    catch_unwind(|| {
        let sys = VisionSystem::new(w as usize, h as usize, Config::default());
        Box::into_raw(Box::new(Handle { sys, w: w as usize, h: h as usize, poisoned: AtomicBool::new(false) })) as i64
    })
    .unwrap_or(0)
}

/// Call only after every thread has stopped using the handle.
#[no_mangle]
pub unsafe extern "C" fn Java_org_firstinspires_ftc_teamcode_fastvision_FastVision_destroy(_e: Env, _c: Cls, handle: i64) {
    if handle != 0 {
        drop(Box::from_raw(handle as *mut Handle));
    }
}

/// Stage switches. flags: bit0 balls, bit1 robots, bit2 tags, bit3 benchmark (no tag back-off), bit4 NO field prior
/// (nothing knows where the robot is: no wall pruning, no field filters, no tags).
#[no_mangle]
pub unsafe extern "C" fn Java_org_firstinspires_ftc_teamcode_fastvision_FastVision_configure(_e: Env, _c: Cls, handle: i64, flags: i32, hive_red_tipped: i32, hive_blue_tipped: i32) -> i32 {
    if handle == 0 {
        return -1;
    }
    let h = &*(handle as *const Handle);
    let r = catch_unwind(AssertUnwindSafe(|| {
        h.sys.configure(|c| {
            c.do_balls = flags & 1 != 0;
            c.do_robots = flags & 2 != 0;
            c.do_tags = flags & 4 != 0;
            c.no_prior = flags & 16 != 0;
            c.no_odom = flags & 32 != 0;
            c.tag_no_backoff = flags & 8 != 0;
        });
        h.sys.set_tipped([hive_red_tipped != 0, hive_blue_tipped != 0]);
    }));
    if r.is_ok() {
        0
    } else {
        -99
    }
}

/// Tunables. id 0 ball H low, 1 ball H high, 2 ball S min, 3 ball V min (OpenCV HSV scale), 4 robot floor tolerance (luma).
#[no_mangle]
pub unsafe extern "C" fn Java_org_firstinspires_ftc_teamcode_fastvision_FastVision_setParam(_e: Env, _c: Cls, handle: i64, id: i32, value: f64) -> i32 {
    if handle == 0 {
        return -1;
    }
    let h = &*(handle as *const Handle);
    let v = value.round() as i32;
    h.sys.configure(|c| match id {
        0 => c.ball_h_lo = v.clamp(0, 179),
        1 => c.ball_h_hi = v.clamp(0, 179),
        2 => c.ball_s_min = v.clamp(0, 255),
        3 => c.ball_v_min = v.clamp(0, 255),
        4 => {
            c.floor_tol_y = v.clamp(8, 80);
            c.floor_tol_c = (v as f64 * 0.7).round() as i32;
        }
        5 => c.tag_mode = v.clamp(0, 2) as u8,
        _ => {}
    });
    0
}

/// The field that exists, inches: x0 x1 y0 y1 (full field: -70.5 70.5 -70.5 70.5; a partial field has a wall along one side).
#[no_mangle]
pub unsafe extern "C" fn Java_org_firstinspires_ftc_teamcode_fastvision_FastVision_setField(_e: Env, _c: Cls, handle: i64, x0: f64, x1: f64, y0: f64, y1: f64) -> i32 {
    if handle == 0 || !(x1 > x0 + 20.0 && y1 > y0 + 20.0) {
        return -1;
    }
    let h = &*(handle as *const Handle);
    h.sys.configure(|c| c.field = [x0, x1, y0, y1]);
    0
}

/// What the robot detector decided for every lattice cell of the last frame of `cam`: out[0] = cell size in source pixels, then
/// (u, v, class) per cell: 1 floor, 2 NOT floor (the purple robot mask), 3 known element, 4 ball. Returns the cell count.
#[no_mangle]
pub unsafe extern "C" fn Java_org_firstinspires_ftc_teamcode_fastvision_FastVision_debugCells(
    _e: Env, _c: Cls, handle: i64, cam: i32, include_floor: i32, out: i64, cap_cells: i32,
) -> i32 {
    if handle == 0 || out == 0 || !(0..2).contains(&cam) || cap_cells <= 0 {
        return -1;
    }
    let h = &*(handle as *const Handle);
    let r = catch_unwind(AssertUnwindSafe(|| {
        let mut cells: Vec<[f32; 3]> = Vec::new();
        let size = h.sys.debug_cells(cam as usize, include_floor != 0, cap_cells as usize, &mut cells);
        let o = std::slice::from_raw_parts_mut(out as *mut f64, 1 + 3 * cap_cells as usize);
        o[0] = size as f64;
        for (i, c) in cells.iter().enumerate() {
            o[1 + 3 * i] = c[0] as f64;
            o[2 + 3 * i] = c[1] as f64;
            o[3 + 3 * i] = c[2] as f64;
        }
        cells.len() as i32
    }));
    r.unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn Java_org_firstinspires_ftc_teamcode_fastvision_FastVision_resetLocalizer(_e: Env, _c: Cls, handle: i64, x: f64, y: f64, th: f64) -> i32 {
    if handle == 0 {
        return -1;
    }
    let h = &*(handle as *const Handle);
    h.sys.reset_localizer(Pose { x, y, th });
    0
}

/// Checks shared by the frame entry points; returns the pixel slice and the output slice.
unsafe fn frame_args<'a>(handle: i64, cam: i32, img: i64, w: i32, h: i32, stride: i32, bpp: i32, out: i64) -> Result<(&'a Handle, &'a [u8], &'a mut [f64], usize, usize), i32> {
    if handle == 0 || img == 0 || out == 0 || !(0..2).contains(&cam) {
        return Err(-1);
    }
    let hd = &*(handle as *const Handle);
    if hd.poisoned.load(Ordering::Relaxed) {
        return Err(-9);
    }
    if w as usize != hd.w || h as usize != hd.h || stride < w * bpp || (bpp != 3 && bpp != 4) {
        return Err(-2);
    }
    let (w, h, stride) = (w as usize, h as usize, stride as usize);
    let px = std::slice::from_raw_parts(img as *const u8, stride * (h - 1) + w * bpp as usize);
    let outs = std::slice::from_raw_parts_mut(out as *mut f64, OUT_LEN);
    Ok((hd, px, outs, stride, bpp as usize))
}

fn finish(hd: &Handle, r: std::thread::Result<()>) -> i32 {
    match r {
        Ok(_) => 0,
        Err(_) => {
            hd.poisoned.store(true, Ordering::Relaxed);
            -99
        }
    }
}

/// Start of a frame of camera `cam`: odometry pose (x, y in inches, heading rad) and capture time [s]. Call once per frame,
/// then `processVision` and `processTags` (any order, on any threads).
#[no_mangle]
pub unsafe extern "C" fn Java_org_firstinspires_ftc_teamcode_fastvision_FastVision_begin(_e: Env, _c: Cls, handle: i64, cam: i32, ox: f64, oy: f64, oth: f64, t_s: f64) -> i32 {
    if handle == 0 || !(0..2).contains(&cam) {
        return -1;
    }
    let hd = &*(handle as *const Handle);
    finish(hd, catch_unwind(AssertUnwindSafe(|| hd.sys.begin(cam as usize, Pose { x: ox, y: oy, th: oth }, t_s))))
}

/// Job 1: balls and robots. img: Mat.dataAddr() of a w x h Mat (bpp 3 = RGB or 4 = RGBA), `stride` bytes per row. cam: 0 =
/// BACK, 1 = FRONT. out: dataAddr of a CV_64F Mat with at least OUT_LEN (1200) doubles, layout in system.rs::encode.
#[no_mangle]
pub unsafe extern "C" fn Java_org_firstinspires_ftc_teamcode_fastvision_FastVision_processVision(
    _e: Env, _c: Cls, handle: i64, cam: i32, img: i64, w: i32, h: i32, stride: i32, bpp: i32, out: i64,
) -> i32 {
    let (hd, px, outs, stride, bpp) = match frame_args(handle, cam, img, w, h, stride, bpp, out) {
        Ok(a) => a,
        Err(e) => return e,
    };
    finish(hd, catch_unwind(AssertUnwindSafe(|| {
        let cam = cam as usize;
        let res = if bpp == 3 { hd.sys.vision::<3>(cam, px, stride) } else { hd.sys.vision::<4>(cam, px, stride) };
        encode(&res, &hd.sys.est(), &hd.sys.cam(cam), outs);
    })))
}

/// Job 2: AprilTags and the pose fix (the fix corrects the odometry pose used as the next frame's prior). Same arguments.
#[no_mangle]
pub unsafe extern "C" fn Java_org_firstinspires_ftc_teamcode_fastvision_FastVision_processTags(
    _e: Env, _c: Cls, handle: i64, cam: i32, img: i64, w: i32, h: i32, stride: i32, bpp: i32, out: i64,
) -> i32 {
    let (hd, px, outs, stride, bpp) = match frame_args(handle, cam, img, w, h, stride, bpp, out) {
        Ok(a) => a,
        Err(e) => return e,
    };
    finish(hd, catch_unwind(AssertUnwindSafe(|| {
        let cam = cam as usize;
        let res = if bpp == 3 { hd.sys.tags::<3>(cam, px, stride, true) } else { hd.sys.tags::<4>(cam, px, stride, true) };
        encode(&res, &hd.sys.est(), &hd.sys.cam(cam), outs);
    })))
}

/// Both jobs one after the other on the calling thread (benchmark): same arguments as processVision plus the odometry pose.
#[no_mangle]
pub unsafe extern "C" fn Java_org_firstinspires_ftc_teamcode_fastvision_FastVision_process(
    _e: Env, _c: Cls, handle: i64, cam: i32, img: i64, w: i32, h: i32, stride: i32, bpp: i32, ox: f64, oy: f64, oth: f64, t_s: f64, out: i64,
) -> i32 {
    let (hd, px, outs, stride, bpp) = match frame_args(handle, cam, img, w, h, stride, bpp, out) {
        Ok(a) => a,
        Err(e) => return e,
    };
    let odom = Pose { x: ox, y: oy, th: oth };
    finish(hd, catch_unwind(AssertUnwindSafe(|| {
        let cam = cam as usize;
        let res = if bpp == 3 { hd.sys.process_full::<3>(cam, px, stride, odom, t_s) } else { hd.sys.process_full::<4>(cam, px, stride, odom, t_s) };
        encode(&res, &hd.sys.est(), &hd.sys.cam(cam), outs);
    })))
}
