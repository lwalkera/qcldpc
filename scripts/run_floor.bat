@echo off
rem Confirmation campaign for the current default code (distinct shifts) and
rem widths (5/9/7), on Windows x64.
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

echo === 0. self-test (bit-exactness checks, a few minutes)
%TESTS% > results\selftest.txt 2>&1
if errorlevel 1 (
  echo SELF-TEST FAILED, see results\selftest.txt
  exit /b 1
)
findstr /c:"all tests passed" results\selftest.txt

echo === 1. hard read, default 5/9/7 widths: waterfall edge and deep FER (stops a point at 200 frame errors)
%EXE% sim %CODE% --points 0.0075,0.007,0.0065,0.006 --frames 1000000 --errors 200 --progress 60 ^
  --log-failures results\fail_hard_597.csv > results\hard_597.txt
type results\hard_597.txt

echo === 2. hard read, 4/8/6 widths at the waterfall edge (block-RAM-saving option)
%EXE% sim %CODE% --points 0.0075,0.007 --frames 300000 --errors 200 --progress 60 ^
  --ch-bits 4 --app-bits 8 --c2v-bits 6 --log-failures results\fail_hard_486.csv > results\hard_486.txt
type results\hard_486.txt

echo === 3. 3-bit soft read, fixed linear LUT (default for 5-bit channel LLRs)
%EXE% sim %CODE% --channel awgn --read-bits 3 --llr-lut 15,11,6,2,-2,-6,-11,-15 --points 4.0,4.1,4.2 ^
  --frames 300000 --errors 200 --progress 60 --log-failures results\fail_soft.csv > results\soft.txt
type results\soft.txt

echo === 4. trapping-set search (clusters up to 12 bits, 8 trials per block column)
%EXE% tsearch %CODE% --trials 8 --max-size 12 > results\tsearch.txt
type results\tsearch.txt

echo === done. Send back the results folder.
endlocal
