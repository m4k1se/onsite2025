@echo off
REM 地图可视化示例（显示经纬度）

echo ======================================================================
echo 运行地图可视化示例 - 显示经纬度坐标
echo ======================================================================
echo.

D:\miniconda3\envs\onsite\python.exe simulation\example_visualize_map_latlon.py

echo.
echo ======================================================================
echo 生成的文件：
echo   1. map_with_latlon_coordinates.png - 完整地图（经纬度坐标）
echo   2. map_partial_with_latlon.png - 局部地图（前100条车道）
echo ======================================================================
echo.

pause
