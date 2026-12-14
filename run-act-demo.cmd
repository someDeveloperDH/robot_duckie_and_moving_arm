@echo off
setlocal
if "%~1"=="" (
    call :demo view
) else (
    call :demo %*
)
exit /b %errorlevel%

:demo
call "%~dp0run.cmd" %* --act-model data3_10_act_ft_data2_10_act_ft_data1_10_act-020000
exit /b %errorlevel%
