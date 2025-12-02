# Map Visualization Example - PowerShell Version

Write-Host "======================================================================" -ForegroundColor Cyan
Write-Host "Map Visualization Example - Lat/Lon Coordinates" -ForegroundColor Cyan
Write-Host "======================================================================" -ForegroundColor Cyan
Write-Host ""

# Run Python script
& "D:\miniconda3\envs\onsite\python.exe" "simulation\example_visualize_map_latlon.py"

Write-Host ""
Write-Host "======================================================================" -ForegroundColor Green
Write-Host "Generated files:" -ForegroundColor Green
Write-Host "  1. map_with_latlon_coordinates.png - Full map (lat/lon coordinates)" -ForegroundColor Yellow
Write-Host "  2. map_partial_with_latlon.png - Partial map (first 100 lanes)" -ForegroundColor Yellow
Write-Host "======================================================================" -ForegroundColor Green
Write-Host ""

Write-Host "Press any key to exit..." -ForegroundColor Gray
$null = $Host.UI.RawUI.ReadKey("NoEcho,IncludeKeyDown")
