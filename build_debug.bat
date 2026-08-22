@echo off
rem 以 Debug 模式（含 -g 调试符号）重新配置并编译 navsim
setlocal
cd /d D:\Navigation
set "PATH=C:\msys64\ucrt64\bin;%PATH%"
cmake -S . -B out/mingw-debug -G "MinGW Makefiles" -DCMAKE_CXX_COMPILER=C:/msys64/ucrt64/bin/g++.exe -DCMAKE_BUILD_TYPE=Debug -DNAVSIM_BUILD_DESKTOP=OFF
if errorlevel 1 exit /b 1
cmake --build out/mingw-debug -j 4
exit /b %errorlevel%
