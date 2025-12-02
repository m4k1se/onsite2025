@echo off
REM 仿真示例运行脚本（Windows）

REM 同济大学地图示例
REM 起点：同济大学西南角附近
REM 终点：同济大学东北角附近

D:\miniconda3\envs\onsite\python.exe simulation\main.py ^
    --map_path data\all_map_data_dict_tongji.pkl ^
    --zone_num 51 ^
    --start_lon 121.500 ^
    --start_lat 31.290 ^
    --end_lon 121.502 ^
    --end_lat 31.292 ^
    --reference_speed 10.0 ^
    --dt 0.05 ^
    --max_steps 10000 ^
    --output_dir results\tongji_test ^
    --save_trajectory

pause
