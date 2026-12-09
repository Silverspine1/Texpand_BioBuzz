//! fastvision: ball vision, robot detection and AprilTag localisation for the HGM robot (two SVPRO IMX335 cameras).
//! Computation only: frames come in as pixel buffers, results go out as numbers. No hardware access.

#![allow(clippy::too_many_arguments, clippy::needless_range_loop)]

pub mod geom;
pub mod goal;
pub mod jni;
pub mod mountdata;
pub mod pipeline;
pub mod plan;
pub mod system;
pub mod tagdata;
pub mod tagsearch;
pub mod tagdb;
pub mod tags;

#[cfg(not(target_os = "android"))]
pub mod sim;
