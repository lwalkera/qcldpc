@echo off
rem Error-floor / quantisation campaign for the qcldpc model on Windows x64.
rem Usage:  run_floor.bat            (AVX2 build)
rem         run_floor.bat base       (baseline x86-64 build, for CPUs without AVX2)
rem Results go to results\*.txt; failed frames to results\fail_*.csv.
rem Every frame is reproducible from (sim_seed, frame, point) in the CSVs.
setlocal
cd /d "%~dp0"
set EXE=qcldpc_avx2.exe
set TESTS=qcldpc_tests_avx2.exe
if /i "%1"=="base" (
  set EXE=qcldpc.exe
  set TESTS=qcldpc_tests.exe
)
set CODE=--code nand18352_r090_z256.qc
if not exist results mkdir results

echo === 0. self-test (bit-exactness checks, about a minute)
%TESTS% > results\selftest.txt 2>&1
if errorlevel 1 (
  echo SELF-TEST FAILED, see results\selftest.txt
  exit /b 1
)
findstr /c:"all tests passed" results\selftest.txt

echo === 1. hard read, default 4/8/6 bits: deep FER runs (stops a point at 200 frame errors)
%EXE% sim %CODE% --points 0.0065,0.006,0.0055 --frames 1000000 --errors 200 --progress 60 ^
  --log-failures results\fail_hard_486.csv > results\hard_486.txt
type results\hard_486.txt

echo === 2. quantisation: wider widths 5/9/7 and float, same frames
%EXE% sim %CODE% --points 0.0075,0.007,0.0065 --frames 200000 --errors 200 --progress 60 ^
  --ch-bits 5 --app-bits 9 --c2v-bits 7 --log-failures results\fail_hard_597.csv > results\hard_597.txt
type results\hard_597.txt
%EXE% sim %CODE% --decoder float --points 0.0075,0.007,0.0065 --frames 200000 --errors 200 --progress 60 ^
  --log-failures results\fail_hard_float.csv > results\hard_float.txt
type results\hard_float.txt

echo === 3. 3-bit soft read, fixed linear LUT
%EXE% sim %CODE% --channel awgn --read-bits 3 --llr-lut 7,5,3,1,-1,-3,-5,-7 --points 4.0,4.1,4.2,4.3 ^
  --frames 200000 --errors 200 --progress 60 --log-failures results\fail_soft.csv > results\soft.txt
type results\soft.txt

echo === 4. parity-chain trapping sets: importance sampling (with and without post-processing)
%EXE% chains %CODE% --points 0.004,0.005,0.006 --k-min 3 --k-max 8 --frames 20000 > results\chains_fix.txt
type results\chains_fix.txt
%EXE% chains %CODE% --points 0.004,0.005,0.006 --k-min 3 --k-max 8 --frames 20000 --no-chain-fix > results\chains_nofix.txt
type results\chains_nofix.txt

echo === 5. trapping-set search (clusters up to 12 bits, 8 trials per block column)
%EXE% tsearch %CODE% --trials 8 --max-size 12 > results\tsearch.txt
type results\tsearch.txt

echo === done. Send back the results folder.
endlocal
