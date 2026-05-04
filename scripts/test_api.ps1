# REST API 동작 확인 — 컨테이너가 떠 있는 상태에서 실행

Write-Host "=== Health check ===" -ForegroundColor Cyan
try {
    $r = Invoke-RestMethod -Uri "http://localhost:8080/api/v1/health" -TimeoutSec 5
    $r | ConvertTo-Json
} catch {
    Write-Host "FAILED: $_" -ForegroundColor Red
    exit 1
}

Write-Host ""
Write-Host "=== Cycle snapshot (idle expected) ===" -ForegroundColor Cyan
Invoke-RestMethod -Uri "http://localhost:8080/api/v1/cycle/snapshot" | ConvertTo-Json

Write-Host ""
Write-Host "=== Start cycle ===" -ForegroundColor Cyan
$r = Invoke-RestMethod -Uri "http://localhost:8080/api/v1/cycle/start" -Method POST
$r | ConvertTo-Json

Start-Sleep -Seconds 1

Write-Host ""
Write-Host "=== Cycle snapshot (running expected) ===" -ForegroundColor Cyan
Invoke-RestMethod -Uri "http://localhost:8080/api/v1/cycle/snapshot" | ConvertTo-Json

Write-Host ""
Write-Host "=== Robot state ===" -ForegroundColor Cyan
try {
    Invoke-RestMethod -Uri "http://localhost:8080/api/v1/robot/state" | ConvertTo-Json
} catch {
    Write-Host "robot state not yet available"
}

Write-Host ""
Write-Host "=== Visit http://localhost:8080/docs for full API ===" -ForegroundColor Green
