@echo off
rem Soft-read operating point: 3-bit read threshold spacing x LLR LUT, 5/9/7
rem widths, current default code, on Windows x64.
rem Usage:  run_floor.bat            (AVX2 build)
rem         run_floor.bat base       (baseline x86-64 build, for CPUs without AVX2)
rem Results go to results\soft_*.txt; failed frames to results\fail_soft_*.csv.
rem Every frame is reproducible from (sim_seed, frame, point) in the CSVs; all
rem configurations see the same frames at a point (same seed), so they compare
rem pairwise.
setlocal
cd /d "%~dp0"
set EXE=qcldpc_avx2.exe
set TESTS=qcldpc_tests_avx2.exe
if /i "%1"=="base" (
  set EXE=qcldpc.exe
  set TESTS=qcldpc_tests.exe
)
set CODE=--code nand18352_r090_z256.qc
set SOFT=--channel awgn --read-bits 3 --points 3.75,3.8,3.85,3.9,3.95 --frames 300000 --errors 200 --progress 60
if not exist results mkdir results

echo === 0. self-test (bit-exactness checks, a few minutes)
%TESTS% > results\selftest.txt 2>&1
if errorlevel 1 (
  echo SELF-TEST FAILED, see results\selftest.txt
  exit /b 1
)
findstr /c:"all tests passed" results\selftest.txt

echo === 1. current: thresholds 0.5 sigma apart, LUT 15,11,6,2
%EXE% sim %CODE% %SOFT% --step 0.5 --llr-lut 15,11,6,2,-2,-6,-11,-15 ^
  --log-failures results\fail_soft_s050_15-11-6-2.csv > results\soft_s050_15-11-6-2.txt
type results\soft_s050_15-11-6-2.txt

echo === 2. thresholds 0.4 sigma apart, LUT 15,9,5,2
%EXE% sim %CODE% %SOFT% --step 0.4 --llr-lut 15,9,5,2,-2,-5,-9,-15 ^
  --log-failures results\fail_soft_s040_15-9-5-2.csv > results\soft_s040_15-9-5-2.txt
type results\soft_s040_15-9-5-2.txt

echo === 3. thresholds 0.4 sigma apart, LUT 15,10,6,2
%EXE% sim %CODE% %SOFT% --step 0.4 --llr-lut 15,10,6,2,-2,-6,-10,-15 ^
  --log-failures results\fail_soft_s040_15-10-6-2.csv > results\soft_s040_15-10-6-2.txt
type results\soft_s040_15-10-6-2.txt

echo === 4. thresholds 0.35 sigma apart, LUT 15,8,5,2
%EXE% sim %CODE% %SOFT% --step 0.35 --llr-lut 15,8,5,2,-2,-5,-8,-15 ^
  --log-failures results\fail_soft_s035_15-8-5-2.csv > results\soft_s035_15-8-5-2.txt
type results\soft_s035_15-8-5-2.txt

echo === done. Send back the results folder.
endlocal
