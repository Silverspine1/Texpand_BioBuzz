# odo3: three-wheel odometry in Rust (JNI) + track-width tuner

OpMode: `TeamCode/.../teamcode/rustodo/RustOdoTuner.java` ("Rust Odo + Track Width Tuner", group Odometry).
It is a plain LinearOpMode, independent of OpModeEX and the Pinpoint `Odometry` subsystem. How to use it is
in the comment at the top of that file.

Library: `TeamCode/src/main/jniLibs/arm64-v8a/libodo3.so`, built from `src/lib.rs` here and packaged in the
APK (`jniLibs.useLegacyPackaging true` is already set in TeamCode/build.gradle).

Rule: Rust does maths only. Encoders are read in Java through the SDK; Rust never touches hardware.
Every JNI entry is wrapped in `catch_unwind` (`panic = "unwind"`), so a Rust bug returns an error value
instead of crashing the Robot Controller app.

## Rebuild after changing src/lib.rs

    cd native/odo3
    cargo test --release
    cargo build --release --target aarch64-linux-android
    cp target/aarch64-linux-android/release/libodo3.so ../../TeamCode/src/main/jniLibs/arm64-v8a/

Needs `rustup target add aarch64-linux-android` and the Android NDK r27c; the linker path is in
`.cargo/config.toml` (currently C:/Temp/ndk/x, a temporary location).

## Where this came from

The JNI pattern is copied from the bench project `C:\Users\Business Admin\Ai coded projects\FTC_NativeBench`
(`native/autobench`, `bench/AutoJni.java`); results and the legality notes are in the simulator repo,
`docs/ROBOT_NATIVE_RUST.md`. Legality of native code at competition is still pending FTC Q&A.
