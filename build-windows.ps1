# Build self-contained Windows x64 binaries using Go and MinGW-w64 (POSIX threads).
[CmdletBinding()]
param([string]$ToolchainBin, [switch]$Verify)

$ErrorActionPreference = 'Stop'
$oldPath = $env:Path
$oldCgo = $env:CGO_ENABLED
$oldOmp = $env:OMP_NUM_THREADS
$oldCC = $env:CC
$oldCxx = $env:CXX
Push-Location -LiteralPath $PSScriptRoot
try {
    if (!$ToolchainBin -and !(Get-Command g++.exe -ErrorAction SilentlyContinue)) {
        $ToolchainBin = Join-Path $env:TEMP 'cfx-winlibs\mingw64\bin'
    }
    if ($ToolchainBin) {
        $env:Path = (Resolve-Path -LiteralPath $ToolchainBin).Path + ';' + $env:Path
    }
    $env:CGO_ENABLED = '1'
    # Go parses CC/CXX as command lines. Let it resolve short names on the
    # same PATH even when the MinGW installation directory contains spaces.
    $env:CC = (Get-Command gcc.exe -CommandType Application | Select-Object -First 1).Name
    $cxx = Get-Command g++.exe -CommandType Application | Select-Object -First 1
    $env:CXX = $cxx.Name
    if (!$env:OMP_NUM_THREADS) { $env:OMP_NUM_THREADS = '6' }
    New-Item -ItemType Directory -Force -Path 'poc_fluid/build','pathfinder/native/build' | Out-Null
    $common = @('-O3','-std=c++17','-static','-s',"-ffile-prefix-map=$PSScriptRoot=.")
    $flags = $common + @('-mavx2','-mfma','-fopenmp','-Ipathfinder/native')
    foreach ($target in 'fluid_serve','audit_fluid','audit_volume') {
        & $cxx @flags "poc_fluid/$target.cpp" pathfinder/native/cfx_extents.cpp -o "poc_fluid/build/$target.exe" -lws2_32
        if ($LASTEXITCODE) { throw "$target build failed" }
    }
    & $cxx @common -mavx2 poc_fluid/audit_base64.cpp -o poc_fluid/build/audit_base64.exe
    if ($LASTEXITCODE) { throw 'Base64 audit build failed' }
    foreach ($target in 'audit_agents','audit_flow') {
        & $cxx @common -march=x86-64-v3 -fopenmp -Ipathfinder/native "pathfinder/native/tests/$target.cpp" pathfinder/native/cfx_extents.cpp -o "pathfinder/native/build/$target.exe"
        if ($LASTEXITCODE) { throw "$target build failed" }
    }
    $link = '-linkmode external -extldflags -static'
    go -C pathfinder/native test -trimpath -ldflags $link -count=1 .
    if ($LASTEXITCODE) { throw 'Native Go tests failed' }
    go -C pathfinder/native build -trimpath -buildvcs=false -ldflags "-s -w $link" -o build/cfx-nav.exe .
    if ($LASTEXITCODE) { throw 'Native Go build failed' }
    if ($Verify) {
        & .\pathfinder\native\build\audit_agents.exe
        if ($LASTEXITCODE) { throw 'Actor verification failed' }
        & .\pathfinder\native\build\audit_agents.exe --stress
        if ($LASTEXITCODE) { throw 'Actor thread or multi-instance verification failed' }
        & .\pathfinder\native\build\audit_flow.exe --stress
        if ($LASTEXITCODE) { throw 'Flow field verification failed' }
        & .\poc_fluid\build\audit_base64.exe
        if ($LASTEXITCODE) { throw 'Base64 verification failed' }
        & .\poc_fluid\build\audit_fluid.exe --ultra
        if ($LASTEXITCODE) { throw 'Offline verification failed' }
        & .\poc_fluid\build\audit_volume.exe poc_fluid/reference
        if ($LASTEXITCODE) { throw 'Volume verification failed' }
        python -B poc_fluid/audit_web_runtime.py --benchmark
        if ($LASTEXITCODE) { throw 'HTTP/SSE verification failed' }
        python -B poc_fluid/audit_web_runtime.py --benchmark --volume
        if ($LASTEXITCODE) { throw 'Volume HTTP/SSE verification failed' }
        python -B poc_fluid/audit_regions.py --benchmark
        if ($LASTEXITCODE) { throw 'Region snapshot verification failed' }
    }
} finally {
    $env:Path = $oldPath
    $env:CGO_ENABLED = $oldCgo
    $env:OMP_NUM_THREADS = $oldOmp
    $env:CC = $oldCC
    $env:CXX = $oldCxx
    Pop-Location
}
