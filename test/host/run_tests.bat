@echo off
REM Host tests for the OBD2 parser and PID table, built with MSVC.
REM On Linux/macOS (or anywhere with gcc + make) use the Makefile instead.
REM
REM Usage:  test\host\run_tests.bat        from the project root

setlocal

set VCVARS="C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
if not exist %VCVARS% (
    echo ERROR: vcvars64.bat not found. Adjust VCVARS in this script.
    exit /b 1
)

call %VCVARS% >nul 2>&1
if errorlevel 1 (
    echo ERROR: failed to initialize the MSVC environment.
    exit /b 1
)

set ROOT=%~dp0..\..
if not exist "%~dp0build" mkdir "%~dp0build"

REM /wd4305 /wd4244: the PID table initializes float fields from double literals,
REM which is intentional and harmless
cl /nologo /std:c11 /W3 /wd4305 /wd4244 /wd4267 /Zi /Od ^
   /D_CRT_SECURE_NO_WARNINGS ^
   /FI msvc_compat.h ^
   /I "%~dp0stubs" /I "%ROOT%\main" ^
   /Fe:"%~dp0build\test_obd2.exe" /Fo:"%~dp0build\\" ^
   "%~dp0test_obd2.c" "%ROOT%\main\obd2.c"

if errorlevel 1 (
    echo.
    echo BUILD FAILED
    exit /b 1
)

echo.
"%~dp0build\test_obd2.exe"
exit /b %errorlevel%
