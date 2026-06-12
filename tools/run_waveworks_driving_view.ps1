$ErrorActionPreference = "Stop"

$repoRoot = Split-Path -Parent $PSScriptRoot
$exePath = Join-Path $repoRoot "build-waveworks\Release\WaveWorksDrivingViewD3D11.exe"

if (-not (Test-Path -LiteralPath $exePath)) {
    throw "WaveWorksDrivingViewD3D11.exe was not found. Build it first with: cmake --build build-waveworks --config Release --target WaveWorksDrivingViewD3D11"
}

$workingDirectory = Split-Path -Parent $exePath

Push-Location $workingDirectory
try {
    & $exePath
}
finally {
    Pop-Location
}
