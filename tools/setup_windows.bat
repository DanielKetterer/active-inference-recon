@echo off
rem Set up the recon conda env with a C compiler, then check the C hot loops.
rem Writes a log next to this file: setup_log.txt
setlocal
set LOG=%~dp0setup_log.txt
set CONDA=%USERPROFILE%\miniconda3\condabin\conda.bat
echo Setup started %DATE% %TIME% > "%LOG%"
echo --- gcc on the Windows PATH before setup: >> "%LOG%"
where gcc >> "%LOG%" 2>&1
if not exist "%CONDA%" (echo conda not found at %CONDA% >> "%LOG%" & goto end)
echo --- conda envs: >> "%LOG%"
call "%CONDA%" env list >> "%LOG%" 2>&1
call "%CONDA%" env list | findstr /b /c:"recon " >nul
if errorlevel 1 (
  echo --- creating env recon >> "%LOG%"
  call "%CONDA%" create -y -n recon --override-channels -c conda-forge python=3.11 numpy scipy matplotlib pytest m2w64-gcc >> "%LOG%" 2>&1
) else (
  echo --- env recon exists, adding m2w64-gcc >> "%LOG%"
  call "%CONDA%" install -y -n recon --override-channels -c conda-forge m2w64-gcc >> "%LOG%" 2>&1
)
echo --- C check inside env recon: >> "%LOG%"
call "%CONDA%" run -n recon python "%~dp0check_c.py" >> "%LOG%" 2>&1
:end
echo Setup finished %DATE% %TIME% >> "%LOG%"
echo Done. See %LOG%
pause
