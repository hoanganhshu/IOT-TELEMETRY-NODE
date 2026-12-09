@echo off
setlocal
set "PATH=%LOCALAPPDATA%\Microsoft\WinGet\Links;%PATH%"
if not exist build mkdir build

g++ -std=c++17 -Wall -Wextra -Werror -pthread -Iinclude tests\test_telemetry_node.cpp -o build\test_telemetry_node.exe
if %errorlevel% neq 0 exit /b %errorlevel%

g++ -std=c++17 -Wall -Wextra -Werror -pthread -Iinclude src\main_sim.cpp -o build\telemetry_sim.exe
if %errorlevel% neq 0 exit /b %errorlevel%

echo === Running Project 1 Unit ^& Integration Tests ===
build\test_telemetry_node.exe
if %errorlevel% neq 0 exit /b %errorlevel%

echo === Running Project 1 Multi-Threaded Simulation ===
build\telemetry_sim.exe
