@echo off
setlocal
set "PYTHONUTF8=1"
set "PYTHONIOENCODING=utf-8"
set "INPUT=%~f1"
if not defined INPUT set "INPUT=%~dp0case56046.json"
pushd "%~dp0"
set "PLOT_PYTHON="
if exist "D:\anacoda\python.exe" call :check_python "D:\anacoda\python.exe"
if not defined PLOT_PYTHON if exist "%~dp0.venv\Scripts\python.exe" call :check_python "%~dp0.venv\Scripts\python.exe"
if not defined PLOT_PYTHON call :check_python "python"
if not defined PLOT_PYTHON (
    echo No Python environment with the required plotting libraries was found.
    echo Run this command in the plot_paths.py folder and try again:
    echo python -m pip install -r requirements.txt
    popd
    pause
    exit /b 1
)
echo Using Python: "%PLOT_PYTHON%"
"%PLOT_PYTHON%" plot_paths.py "%INPUT%" --lang zh --focus --intermediate 2
if errorlevel 1 goto failed
"%PLOT_PYTHON%" plot_paths.py "%INPUT%" --lang zh --focus --intermediate 3
if errorlevel 1 goto failed
echo Saved in figures.
popd
pause
exit /b 0
:failed
echo Check input and planner status. See README.md.
popd
pause
exit /b 1

:check_python
"%~1" -c "import matplotlib.pyplot, numpy, scipy.spatial, scipy.ndimage, numba" >nul 2>&1
if not errorlevel 1 set "PLOT_PYTHON=%~1"
exit /b 0
