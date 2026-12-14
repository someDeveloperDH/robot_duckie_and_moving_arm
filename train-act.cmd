@echo off
setlocal
set "ACT_TRAIN_SCRIPT=%~dp0act_train\train_act_g8.py"
if exist "%~dp0.venv\Scripts\python.exe" (
    "%~dp0.venv\Scripts\python.exe" -u "%ACT_TRAIN_SCRIPT%" %*
) else (
    where uv >nul 2>nul
    if errorlevel 1 (
        echo Install uv and make it available on PATH to set up ACT. 1>&2
        exit /b 1
    )
    uv run --no-project --python 3.13 -- python -u "%ACT_TRAIN_SCRIPT%" %*
)
exit /b %errorlevel%
