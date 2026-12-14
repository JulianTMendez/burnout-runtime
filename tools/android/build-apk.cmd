@echo off
rem Builds the signed ARM64 release APK (target\release\apk\burnout_runtime.apk) with cargo-apk.
rem Needs: rustup target add aarch64-linux-android; cargo install cargo-apk; the Android SDK (platform 34,
rem build-tools) and NDK 27.3. Override the locations with ANDROID_HOME / ANDROID_NDK_ROOT.
rem Install and launch: adb install -r target\release\apk\burnout_runtime.apk
rem                     adb shell am start -n dev.burnout.runtime/android.app.NativeActivity
call "D:\toolchain\vcvars64.bat" >nul
set PATH=%USERPROFILE%\.cargo\bin;%PATH%
if "%ANDROID_HOME%"=="" set ANDROID_HOME=%LOCALAPPDATA%\Android\Sdk
if "%ANDROID_NDK_ROOT%"=="" set ANDROID_NDK_ROOT=%ANDROID_HOME%\ndk\27.3.13750724
cargo apk build -p burnout-android --release %*
