@echo off
rem Re-run only the C check inside env recon. Writes check_log.txt next to this file.
set CONDA=%USERPROFILE%\miniconda3\condabin\conda.bat
call "%CONDA%" run -n recon python "%~dp0check_c.py" > "%~dp0check_log.txt" 2>&1
type "%~dp0check_log.txt"
pause
