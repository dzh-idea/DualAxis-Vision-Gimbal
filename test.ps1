param([string]$Python, [switch]$Arm, [string]$Cache)
$ErrorActionPreference = 'Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    if (-not $Python) {
        $Python = if (Test-Path -LiteralPath '.venv/Scripts/python.exe') {
            '.venv/Scripts/python.exe'
        } else { 'python' }
    }
    & $Python -X utf8 -B verify.py
    if ($LASTEXITCODE) { throw "Host verification failed ($LASTEXITCODE)" }
    if ($Arm) {
        $options = @()
        if ($Cache) { $options = @('--cache', $Cache) }
        & $Python -X utf8 -B firmware/build.py @options
        if ($LASTEXITCODE) { throw "Firmware verification failed ($LASTEXITCODE)" }
    }
} finally {
    Pop-Location
}
