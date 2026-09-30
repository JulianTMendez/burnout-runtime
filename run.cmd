@echo off
rem Loads the MSVC linker environment, then forwards args to cargo.
call "D:\toolchain\vcvars64.bat" >nul
set PATH=%USERPROFILE%\.cargo\bin;%PATH%
cargo %*
