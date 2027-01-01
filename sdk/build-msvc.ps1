# Run inside an x64 Visual Studio developer shell with CMake and Ninja on PATH.
[CmdletBinding()]
param([switch]$Verify, [switch]$Benchmark, [switch]$Rust, [string]$LlvmObjcopy)

$ErrorActionPreference = 'Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    Get-Command cl.exe, cmake.exe, ninja.exe | Out-Null
    $tests = if ($Verify) { 'ON' } else { 'OFF' }
    # Ninja's /showIncludes prefix can change between localized developer
    # shells. For verification, never link a stale client or SDK object
    # against newly installed headers.
    $clean = @()
    if ($Verify) { $clean = @('--clean-first') }
    foreach ($kind in 'msvc-release','msvc-static') {
        $shared = if ($kind -eq 'msvc-release') { 'ON' } else { 'OFF' }
        $bench = if ($Benchmark -and $shared -eq 'ON') { 'ON' } else { 'OFF' }
        $build = "build/$kind"
        $prefix = Join-Path $PSScriptRoot "$build/install"
        cmake -S . -B $build -G Ninja -DCMAKE_C_COMPILER=cl -DCMAKE_CXX_COMPILER=cl -DCMAKE_BUILD_TYPE=Release "-DBUILD_SHARED_LIBS=$shared" "-DCFX_NAV_TESTS=$tests" "-DCFX_NAV_BENCHMARK=$bench" -DCFX_NAV_EXAMPLES=ON
        if ($LASTEXITCODE) { throw "Configuration failed for $kind" }
        cmake --build $build --parallel 2 @clean
        if ($LASTEXITCODE) { throw "Build failed for $kind" }
        cmake --install $build --prefix $prefix
        if ($LASTEXITCODE) { throw "Install failed for $kind" }
        # MSVC emits the local object path in CodeView even in Release mode.
        # Optionally remove only that section from the redistributable archive.
        if ($LlvmObjcopy -and $kind -eq 'msvc-static') {
            $lib = Join-Path $prefix 'lib/cfx_nav.lib'
            $stripped = Join-Path $build 'cfx_nav_stripped.lib'
            & $LlvmObjcopy '--remove-section=.debug$S' $lib $stripped
            if ($LASTEXITCODE) { throw 'Cannot remove local CodeView paths' }
            Copy-Item -LiteralPath $stripped -Destination $lib
        }
        if ($Verify) {
            ctest --test-dir $build --output-on-failure
            if ($LASTEXITCODE) { throw "Native tests failed for $kind" }
            $game = "$build/consumer"
            cmake -S tests/consumer -B $game -G Ninja -DCMAKE_C_COMPILER=cl -DCMAKE_CXX_COMPILER=cl -DCMAKE_BUILD_TYPE=Release "-DCMAKE_PREFIX_PATH=$prefix"
            if ($LASTEXITCODE) { throw "Cannot import installed package for $kind" }
            cmake --build $game --parallel 2 --clean-first
            if ($LASTEXITCODE) { throw "Consumer build failed for $kind" }
            ctest --test-dir $game --output-on-failure
            if ($LASTEXITCODE) { throw "Consumer tests failed for $kind" }
        }
    }
    if ($Rust) {
        rustc --edition=2021 -D warnings -O examples/game.rs -L native=build/msvc-release/install/lib -o build/msvc-release/install/bin/game_rust.exe
        if ($LASTEXITCODE) { throw 'Rust build failed' }
        & .\build\msvc-release\install\bin\game_rust.exe
        if ($LASTEXITCODE) { throw 'Rust integration failed' }
    }
    if ($Benchmark) {
        & .\build\msvc-release\bench_nav.exe
        if ($LASTEXITCODE) { throw 'Benchmark failed' }
        & .\build\msvc-release\bench_jobs.exe
        if ($LASTEXITCODE) { throw 'Game job benchmark failed' }
    }
} finally {
    Pop-Location
}
