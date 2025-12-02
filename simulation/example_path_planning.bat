@echo off
REM 全局路径规划示例（Windows）

echo ======================================================================
echo Global Path Planning Example
echo ======================================================================
echo.
echo This example will demonstrate path planning on HD map:
echo   - Example 1: Short distance path
echo   - Example 2: Medium distance path
echo   - Example 3: Custom path (both lat/lon and UTM coordinates)
echo.
echo ======================================================================
echo.

D:\miniconda3\envs\onsite\python.exe simulation\example_path_planning.py

echo.
echo ======================================================================
echo Generated files:
echo   1. path_planning_example1.png
echo   2. path_planning_example2.png
echo   3. path_planning_example3_latlon.png
echo   4. path_planning_example3_utm.png
echo ======================================================================
echo.

pause
