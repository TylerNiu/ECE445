param([string]$Port = 'COM12', [string]$PiAddress = '10.192.36.65')
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
$saved = Join-Path $PSScriptRoot 'config\resume.json'
$settings = Get-Content -LiteralPath $saved -Raw | ConvertFrom-Json
$calibration = Join-Path $PSScriptRoot $settings.calibration
if (-not (Test-Path -LiteralPath $calibration)) { throw "Saved alignment is missing: $calibration" }
try {
    $null = Invoke-WebRequest -Uri 'http://127.0.0.1:8765/status' -TimeoutSec 2 -UseBasicParsing
} catch {
    Write-Host 'Start the Pi camera and SSH tunnel using docs/resume.md, then run this again.'
    Write-Host "Pi address: $PiAddress (use its new address if it changed)."
    exit 1
}
python -m lamp_kinematics.workspace_app --port $Port --motor-panel --alignment --calibration $calibration
