@echo off
cd /d "%~dp0"
py -3 -m pip install -r requirements.txt
if errorlevel 1 goto failed
py -3 -m unittest discover -s tests -v
if errorlevel 1 goto failed
echo Setup and offline tests completed. Open worlds\sorting_cell.wbt in Webots.
pause
exit /b 0
:failed
echo Setup or tests failed. See the messages above.
pause
exit /b 1
