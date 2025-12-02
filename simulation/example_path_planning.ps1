# Global Path Planning Example - PowerShell Version

Write-Host "======================================================================" -ForegroundColor Cyan
Write-Host "Global Path Planning Example" -ForegroundColor Cyan
Write-Host "======================================================================" -ForegroundColor Cyan
Write-Host ""
Write-Host "This example demonstrates path planning on HD map:" -ForegroundColor Yellow
Write-Host "  - Example 1: Connected path test" -ForegroundColor Yellow
Write-Host "  - Example 2: Same path with UTM coordinates" -ForegroundColor Yellow
Write-Host "  - Example 3: Custom path (both lat/lon and UTM)" -ForegroundColor Yellow
Write-Host ""
Write-Host "======================================================================" -ForegroundColor Cyan
Write-Host ""

# Run Python script
& "D:\miniconda3\envs\onsite\python.exe" "simulation\example_path_planning.py"

Write-Host ""
Write-Host "======================================================================" -ForegroundColor Green
Write-Host "Generated files:" -ForegroundColor Green
Write-Host "  1. path_planning_example1.png" -ForegroundColor Yellow
Write-Host "  2. path_planning_example2_utm.png" -ForegroundColor Yellow
Write-Host "  3. path_planning_example3_latlon.png" -ForegroundColor Yellow
Write-Host "  4. path_planning_example3_utm.png" -ForegroundColor Yellow
Write-Host "======================================================================" -ForegroundColor Green
Write-Host ""

Write-Host "Press any key to exit..." -ForegroundColor Gray
$null = $Host.UI.RawUI.ReadKey("NoEcho,IncludeKeyDown")
