# Standalone MinGW-w64 builds. No Go, OpenMP, GPU or server required.
[CmdletBinding()]
param([string]$ToolchainBin, [switch]$Verify, [switch]$Benchmark, [string]$EmCompiler)

$ErrorActionPreference = 'Stop'
$oldPath = $env:Path
Push-Location -LiteralPath $PSScriptRoot
try {
    if (!$ToolchainBin -and !(Get-Command g++.exe -ErrorAction SilentlyContinue)) {
        $ToolchainBin = Join-Path $env:TEMP 'cfx-winlibs\mingw64\bin'
    }
    if ($ToolchainBin) { $env:Path = (Resolve-Path -LiteralPath $ToolchainBin).Path + ';' + $env:Path }
    $tests = if ($Verify) { 'ON' } else { 'OFF' }
    $cc = (Get-Command gcc.exe).Source
    $cxx = (Get-Command g++.exe).Source
    foreach ($kind in 'shared','static') {
        $shared = if ($kind -eq 'shared') { 'ON' } else { 'OFF' }
        $bench = if ($Benchmark -and $kind -eq 'shared') { 'ON' } else { 'OFF' }
        $build = "build/$kind"
        cmake -S . -B $build -G Ninja "-DCMAKE_C_COMPILER=$cc" "-DCMAKE_CXX_COMPILER=$cxx" -DCMAKE_BUILD_TYPE=Release "-DBUILD_SHARED_LIBS=$shared" "-DCFX_NAV_TESTS=$tests" "-DCFX_NAV_BENCHMARK=$bench" -DCFX_NAV_EXAMPLES=ON
        if ($LASTEXITCODE) { throw "CMake configuration failed for $kind" }
        cmake --build $build --parallel 2
        if ($LASTEXITCODE) { throw "CMake build failed for $kind" }
        if ($Verify) {
            ctest --test-dir $build --output-on-failure
            if ($LASTEXITCODE) { throw "C++ regression failed for $kind" }
        }
    }
    if ($Verify) {
        $csc = Join-Path $env:SystemRoot 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
        if (Test-Path -LiteralPath $csc) {
            & $csc /nologo /optimize+ /platform:x64 /out:build\shared\Game.exe bindings\CfxNav.cs examples\Game.cs
            if ($LASTEXITCODE) { throw 'C# build failed' }
            & .\build\shared\Game.exe
            if ($LASTEXITCODE) { throw 'C# smoke failed' }
        }
        if (Get-Command python.exe -ErrorAction SilentlyContinue) {
            python -B examples/game.py build/shared/cfx_nav.dll
            if ($LASTEXITCODE) { throw 'ctypes smoke failed' }
        }
    }
    if ($EmCompiler) {
        python -B build_wasm.py --compiler $EmCompiler
        if ($LASTEXITCODE) { throw 'WebAssembly build failed' }
        if ($Verify) {
            node examples/game.mjs
            if ($LASTEXITCODE) { throw 'Node WebAssembly smoke failed' }
        }
    }
    if ($Benchmark) {
        & .\build\shared\bench_nav.exe
        if ($LASTEXITCODE) { throw 'SDK benchmark failed' }
        & .\build\shared\bench_jobs.exe
        if ($LASTEXITCODE) { throw 'Game job benchmark failed' }
    }
} finally {
    $env:Path = $oldPath
    Pop-Location
}
