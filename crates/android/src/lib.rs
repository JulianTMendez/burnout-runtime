//! The Android app: a NativeActivity whose `android_main` runs the viewer's driving mode with touch controls.

#[cfg(target_os = "android")]
#[no_mangle]
fn android_main(app: winit::platform::android::activity::AndroidApp) {
    viewer::android::main(app);
}
