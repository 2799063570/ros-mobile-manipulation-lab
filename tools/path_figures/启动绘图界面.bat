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
    echo Run this command in the path_gui.py folder and try again:
    echo python -m pip install -r requirements-gui.txt
    popd
    pause
    exit /b 1
)
for %%P in ("%PLOT_PYTHON%") do set "GUI_PYTHON=%%~dpPpythonw.exe"
if /i not "%PLOT_PYTHON%"=="python" if exist "%GUI_PYTHON%" (
    start "" "%GUI_PYTHON%" "%~dp0path_gui.py" "%INPUT%"
    popd
    exit /b 0
)
"%PLOT_PYTHON%" "%~dp0path_gui.py" "%INPUT%"
if errorlevel 1 pause
popd
exit /b

:check_python
"%~1" -c "from PyQt5 import QtWidgets; import matplotlib.pyplot, numpy, scipy.spatial, scipy.ndimage, numba" >nul 2>&1
if not errorlevel 1 set "PLOT_PYTHON=%~1"
exit /b 0
