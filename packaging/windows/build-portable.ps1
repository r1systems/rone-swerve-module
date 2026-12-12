param(
    [string]$Python = "",
    [switch]$SkipDependencyInstall
)
$ErrorActionPreference = "Stop"
$Repository = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
if (-not $Python) { $Python = Join-Path $Repository ".venv\Scripts\python.exe" }
if (-not (Test-Path -LiteralPath $Python)) { throw "Python not found: $Python. Create the development .venv first or pass -Python." }

Push-Location $Repository
try {
    if (-not $SkipDependencyInstall) {
        & $Python -m pip install -r (Join-Path $PSScriptRoot "requirements-build.txt")
        if ($LASTEXITCODE -ne 0) { throw "Build dependency installation failed" }
    }
    # Build a separate package so an open development workbench cannot lock its .pyd.
    # Compilation requires MSVC Build Tools; users of the resulting EXE do not.
    & $Python -m pip wheel --no-deps --no-build-isolation --wheel-dir build\freeze-wheels .
    if ($LASTEXITCODE -ne 0) { throw "Native SDK wheel build failed" }
    $Wheel = Get-ChildItem -LiteralPath build\freeze-wheels -Filter rone_swerve-*.whl |
        Sort-Object LastWriteTime -Descending | Select-Object -First 1
    & $Python -m pip install --no-deps --upgrade --target build\freeze-site $Wheel.FullName
    if ($LASTEXITCODE -ne 0) { throw "Native SDK staging failed" }
    $PreviousPythonPath = $env:PYTHONPATH
    $env:PYTHONPATH = Join-Path $Repository "build\freeze-site"
    try {
        & $Python -m PyInstaller --noconfirm --clean --onefile --console `
            --name RONE-Workbench --distpath dist --workpath build\pyinstaller `
            --specpath build --paths (Join-Path $Repository "build\freeze-site") `
            --collect-data rone_swerve --hidden-import rone_swerve._native `
            --collect-submodules can --collect-submodules serial --collect-submodules usb `
            --collect-submodules gs_usb --copy-metadata python-can --copy-metadata pyserial `
            --copy-metadata pyusb --copy-metadata gs-usb `
            --add-data "$(Join-Path $Repository 'LICENSE');licenses/rone" `
            --add-data "$(Join-Path $Repository 'THIRD_PARTY_NOTICES.md');licenses" `
            scripts\rone_workbench.py
    }
    finally { $env:PYTHONPATH = $PreviousPythonPath }
    if ($LASTEXITCODE -ne 0) { throw "PyInstaller build failed" }
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot "README-WINDOWS.txt") -Destination dist\README-WINDOWS.txt -Force
    Copy-Item -LiteralPath LICENSE,THIRD_PARTY_NOTICES.md -Destination dist -Force
    $Executable = Join-Path $Repository "dist\RONE-Workbench.exe"
    $Hash = (Get-FileHash -LiteralPath $Executable -Algorithm SHA256).Hash.ToLowerInvariant()
    "$Hash  RONE-Workbench.exe" | Set-Content -LiteralPath dist\RONE-Workbench.sha256 -Encoding ascii
    Write-Host "Portable executable: $Executable"
}
finally { Pop-Location }
