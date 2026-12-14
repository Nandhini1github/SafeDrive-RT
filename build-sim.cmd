@echo off
setlocal
cd /d "%~dp0" || exit /b 1
if not defined QNX_SDP_ROOT set "QNX_SDP_ROOT=%USERPROFILE%\qnx800"
call "%QNX_SDP_ROOT%\qnxsdp-env.bat" || exit /b 1
if not exist build mkdir build
q++ -Vgcc_ntox86_64 -std=c++17 -Wall -Wextra safedrive_sim.cpp -o build\safedrive_sim
if errorlevel 1 exit /b 1
q++ -Vgcc_ntox86_64 -std=c++17 -D_QNX_SOURCE -Wall -Wextra safedrive_ipc.cpp -o build\safedrive_ipc -lslog2
exit /b %errorlevel%
