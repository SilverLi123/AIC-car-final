# One-click launcher for AIC Debug Studio on Windows / PowerShell.
$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $Root
$Port = if ($env:PORT) { $env:PORT } else { "8765" }
$Python = if ($env:PYTHON) { $env:PYTHON } else { "py" }

if (-not (Test-Path ".venv\Scripts\python.exe")) {
  & $Python -3 -m venv .venv
  & ".venv\Scripts\python.exe" -m pip install --upgrade pip
  & ".venv\Scripts\python.exe" -m pip install -r requirements-studio.txt
}
if (-not (Test-Path "web\dist\index.html")) {
  Push-Location web
  npm install --no-audit --no-fund
  npm run build
  Pop-Location
}
if (-not (Test-Path "sample_data\demo_ring_baseline")) {
  & ".venv\Scripts\python.exe" synthetic_studio.py --directory sample_data
}
Write-Host ""
Write-Host "AIC Debug Studio: http://127.0.0.1:$Port"
Write-Host "Press Ctrl+C to stop."
Start-Process "http://127.0.0.1:$Port"
& ".venv\Scripts\python.exe" -m uvicorn studio.server:app --host 127.0.0.1 --port $Port --log-level warning
