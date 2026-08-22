@echo off
setlocal
cd /d D:\Navigation
set "PATH=C:\msys64\ucrt64\bin;%PATH%"
cmake -S . -B out/mingw-release -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release -DNAVSIM_BUILD_DESKTOP=OFF -DCMAKE_CXX_COMPILER=C:/msys64/ucrt64/bin/g++.exe
if errorlevel 1 exit /b 1
cmake --build out/mingw-release -j 4
exit /b %errorlevel%
