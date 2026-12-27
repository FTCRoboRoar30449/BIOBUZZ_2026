# Run Graphify against BIOBUZZ with all generated files outside the checkout.
$ErrorActionPreference = 'Stop'
$workspace = Split-Path -Parent $PSScriptRoot
$previousOutput = $env:GRAPHIFY_OUT
$previousBackend = $env:GRAPHIFY_BACKEND
Push-Location -LiteralPath (Join-Path $workspace 'BIOBUZZ_2026')
try {
    $env:GRAPHIFY_OUT = Join-Path $workspace 'graphify-out'
    $env:GRAPHIFY_BACKEND = 'none'
    & graphify.exe @args
    if ($LASTEXITCODE -ne 0) { throw "Graphify exited with code $LASTEXITCODE" }
} finally {
    $env:GRAPHIFY_OUT = $previousOutput
    $env:GRAPHIFY_BACKEND = $previousBackend
    Pop-Location
}
