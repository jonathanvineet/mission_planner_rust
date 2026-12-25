<#
.SYNOPSIS
  Build the Windows release: icon + version resource (rcedit), portable zip, Inno Setup installer.

.DESCRIPTION
  No build.rs / winres: the icon and VERSIONINFO are stamped onto the finished exe with
  rcedit (https://github.com/electron/rcedit), downloaded on demand. The installer is compiled
  with Inno Setup 6 (ISCC.exe; preinstalled on GitHub windows runners, or `choco install innosetup`).

.PARAMETER Version   Version string (default: workspace version from Cargo.toml). A leading v is stripped.
.PARAMETER NoBuild   Reuse target\release\missionplanner-rs.exe.
.PARAMETER Bin       Package this exe instead (local smoke tests).
#>
param(
    [string]$Version = "",
    [switch]$NoBuild,
    [string]$Bin = ""
)
$ErrorActionPreference = "Stop"

# In GitHub Actions, report failures as annotations (readable without downloading logs).
function Report([string]$Title, [string]$Text) {
    Write-Host $Text
    if ($env:GITHUB_ACTIONS) {
        $t = ($Text -replace '%', '%25' -replace "`r", '' -replace "`n", '%0A')
        if ($t.Length -gt 3500) { $t = $t.Substring($t.Length - 3500) }
        Write-Host "::error title=$Title::$t"
    }
}
# Run a native tool, keep its output, and fail with the tail of it.
function Invoke-Tool([string]$Name, [scriptblock]$Cmd) {
    $out = & $Cmd 2>&1 | ForEach-Object { "$_" }
    $code = $LASTEXITCODE
    $out | ForEach-Object { Write-Host $_ }
    if ($code -ne 0) {
        Report "$Name failed (exit $code)" (($out | Select-Object -Last 40) -join "`n")
        throw "$Name failed (exit $code)"
    }
}
trap {
    Report "build-windows.ps1" ("$($_.Exception.Message)`n$($_.InvocationInfo.PositionMessage)")
    break
}
$Pkg = Split-Path -Parent $PSScriptRoot
$Root = Split-Path -Parent $Pkg
$Dist = if ($env:DIST) { $env:DIST } else { Join-Path $Root "dist" }
New-Item -ItemType Directory -Force -Path $Dist | Out-Null

if (-not $Version) {
    $m = Select-String -Path (Join-Path $Root "Cargo.toml") -Pattern '^version\s*=\s*"([^"]+)"' | Select-Object -First 1
    $Version = $m.Matches[0].Groups[1].Value
}
$Version = $Version.TrimStart("v")
$VersionNum = ([regex]::Match($Version, '^\d+(\.\d+){0,2}')).Value
$VersionQuad = (($VersionNum.Split(".") + @("0", "0", "0"))[0..2] -join ".") + ".0"
Write-Host "==> Mission Planner RS $Version ($VersionQuad)"

Push-Location $Root
try {
    if (-not $Bin) {
        if (-not $NoBuild) {
            cargo build --release -p missionplanner
            if ($LASTEXITCODE -ne 0) { throw "cargo build failed" }
        }
        $TargetDir = if ($env:CARGO_TARGET_DIR) { $env:CARGO_TARGET_DIR } else { Join-Path $Root "target" }
        $Bin = Join-Path $TargetDir "release\missionplanner-rs.exe"
    }
    $Stage = Join-Path $Dist "MissionPlannerRS-$Version-windows-x86_64"
    if (Test-Path $Stage) { Remove-Item -Recurse -Force $Stage }
    New-Item -ItemType Directory -Force -Path $Stage | Out-Null
    $Exe = Join-Path $Stage "missionplanner-rs.exe"
    Copy-Item $Bin $Exe

    # --- icon + version resource
    $Rcedit = Join-Path $env:TEMP "rcedit-x64.exe"
    if (-not (Test-Path $Rcedit)) {
        Write-Host "==> downloading rcedit"
        Invoke-WebRequest -UseBasicParsing -Uri "https://github.com/electron/rcedit/releases/download/v2.0.0/rcedit-x64.exe" -OutFile $Rcedit
    }
    # No --set-requested-execution-level: Rust exes carry no manifest and rcedit crashes
    # (0xC0000409) editing a missing one; without a manifest asInvoker is the default anyway.
    # Stamping is cosmetic, so a failure falls back to the unstamped exe instead of failing
    # the release.
    $IconPath = Join-Path $Pkg "icon\out\icon.ico"
    try {
        Invoke-Tool "rcedit" { & $Rcedit $Exe `
            --set-icon $IconPath `
            --set-file-version $VersionQuad `
            --set-product-version $Version `
            --set-version-string "ProductName" "Mission Planner RS" `
            --set-version-string "FileDescription" "Mission Planner RS ground control station" `
            --set-version-string "CompanyName" "Mission Planner RS contributors" `
            --set-version-string "LegalCopyright" "GPL-3.0-or-later" `
            --set-version-string "OriginalFilename" "missionplanner-rs.exe" `
            --set-version-string "InternalName" "missionplanner-rs" }
    } catch {
        Write-Host "::warning title=rcedit::icon/version stamping failed; shipping the unstamped exe"
        Copy-Item -Force $Bin $Exe
    }

    Copy-Item (Join-Path $PSScriptRoot "README-windows.txt") (Join-Path $Stage "README.txt")
    if (Test-Path (Join-Path $Root "LICENSE")) { Copy-Item (Join-Path $Root "LICENSE") (Join-Path $Stage "LICENSE.txt") }

    # --- portable zip
    $Zip = Join-Path $Dist "MissionPlannerRS-$Version-windows-x86_64-portable.zip"
    if (Test-Path $Zip) { Remove-Item $Zip }
    Compress-Archive -Path (Join-Path $Stage "*") -DestinationPath $Zip
    Write-Host "==> $Zip"

    # --- installer
    $Iscc = (Get-Command iscc.exe -ErrorAction SilentlyContinue).Source
    if (-not $Iscc) { $Iscc = "${env:ProgramFiles(x86)}\Inno Setup 6\ISCC.exe" }
    if (Test-Path $Iscc) {
        $Icon = Join-Path $Pkg "icon\out\icon.ico"
        $Iss = Join-Path $PSScriptRoot "installer.iss"
        Invoke-Tool "ISCC" { & $Iscc "/DAppVersion=$Version" "/DAppVersionQuad=$VersionQuad" "/DStageDir=$Stage" "/DOutputDir=$Dist" "/DIconFile=$Icon" $Iss }
    } else {
        Write-Warning "Inno Setup not found; skipping installer (portable zip was built)"
    }
} finally {
    Pop-Location
}
