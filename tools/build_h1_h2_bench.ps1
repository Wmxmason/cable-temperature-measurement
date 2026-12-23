$ErrorActionPreference = "Stop"

$RepoRoot = Split-Path -Parent $PSScriptRoot
$ArmclExe = "C:\ti\ti-cgt-arm_18.12.5.LTS\bin\armcl.exe"
$ArmhexExe = "C:\ti\ti-cgt-arm_18.12.5.LTS\bin\armhex.exe"
$SdkRoot = "C:\ti\simplelink_cc13x0_sdk_4_20_02_07"
$CompilerOpt = "D:\cable temperature measurement\tirtos_builds_CC1310_LAUNCHXL_release_ccs\Debug\configPkg\compiler.opt"
$LinkerCmdGen = "D:\cable temperature measurement\tirtos_builds_CC1310_LAUNCHXL_release_ccs\Debug\configPkg\linker.cmd"
$LinkerCmdApp = Join-Path $RepoRoot "System\Config\CC1310_LAUNCHXL_TIRTOS.cmd"
$OutDir = Join-Path $RepoRoot "build\h1_h2_bench"
$ObjRoot = Join-Path $env:TEMP "ctm_bench_obj"

$BuildMatrix = @(
    @{ Name = "h1a_ntc_uart";       BenchMode = 0; UartLog = 1; XoscAlways = 1 },
    @{ Name = "h1b_standby_xosc1";  BenchMode = 3; UartLog = 0; XoscAlways = 1 },
    @{ Name = "h1b_standby_xosc0";  BenchMode = 3; UartLog = 0; XoscAlways = 0 },
    @{ Name = "h2_board_a_sensor";  BenchMode = 1; UartLog = 1; XoscAlways = 1 },
    @{ Name = "h2_board_b_relay";   BenchMode = 2; UartLog = 1; XoscAlways = 1 }
)

$Sources = @(
    (Join-Path $RepoRoot "Bsp\Src\RFQueue.c"),
    (Join-Path $RepoRoot "Bsp\Src\smartrf_settings.c"),
    (Join-Path $RepoRoot "Core\Src\ntc_curve.c"),
    (Join-Path $RepoRoot "Core\Src\proto_v3.c"),
    (Join-Path $RepoRoot "Driver\Src\ntc.c"),
    (Join-Path $RepoRoot "Driver\Src\rf_link.c"),
    (Join-Path $RepoRoot "System\Config\ccfg.c"),
    (Join-Path $RepoRoot "System\Src\CC1310_LAUNCHXL.c"),
    (Join-Path $RepoRoot "System\Src\CC1310_LAUNCHXL_fxns.c"),
    (Join-Path $RepoRoot "Tasks\Src\main_tirtos.c"),
    (Join-Path $RepoRoot "Tasks\Src\temperature_task.c"),
    (Join-Path $RepoRoot "Tasks\Src\rf_bench_task.c")
)

$Includes = @(
    $RepoRoot,
    (Join-Path $RepoRoot "Core\Inc"),
    (Join-Path $RepoRoot "Bsp\Inc"),
    (Join-Path $RepoRoot "Driver\Inc"),
    (Join-Path $RepoRoot "System\Inc"),
    (Join-Path $SdkRoot "source"),
    (Join-Path $SdkRoot "source\ti\posix\ccs"),
    "C:\ti\ti-cgt-arm_18.12.5.LTS\include"
)

$LinkLibs = @(
    "-lti/display/lib/display.aem3",
    "-lti/grlib/lib/ccs/m3/grlib.a",
    "-lthird_party/spiffs/lib/ccs/m3/spiffs_cc26xx.a",
    "-lti/drivers/rf/lib/rf_multiMode_cc13x0.aem3",
    "-lti/drivers/lib/drivers_cc13x0.aem3",
    "-lti/dpl/lib/dpl_cc13x0.aem3",
    "-l$LinkerCmdGen",
    "-lti/devices/cc13x0/driverlib/bin/ccs/driverlib.lib",
    "-llibc.a"
)

New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
New-Item -ItemType Directory -Force -Path $ObjRoot | Out-Null

function Invoke-StrictTool {
    param(
        [string]$Label,
        [string]$FilePath,
        [string[]]$Arguments
    )

    Write-Host "=== $Label ==="
    $output = & $FilePath @Arguments 2>&1
    $exitCode = $LASTEXITCODE
    if ($output) {
        $output | ForEach-Object { Write-Host $_ }
    }
    if ($exitCode -ne 0) {
        throw "$Label failed with exit code $exitCode"
    }
    $text = $output -join "`n"
    if ($text -match "(?i)\bwarning\s*#") {
        throw "$Label emitted warning(s); zero warnings required."
    }
    return $text
}

function Parse-MapMemory {
    param([string]$MapPath)

    $flashUsed = "N/A"
    $flashLen = "N/A"
    $sramUsed = "N/A"
    $sramLen = "N/A"

    foreach ($line in (Get-Content -Path $MapPath)) {
        if ($line -match '^\s*FLASH\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+') {
            $lenVal = [Convert]::ToUInt32($Matches[2], 16)
            $usedVal = [Convert]::ToUInt32($Matches[3], 16)
            $flashUsed = "$usedVal B (0x$($Matches[3]))"
            $flashLen = "$lenVal B"
        }
        elseif ($line -match '^\s*SRAM\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+') {
            $lenVal = [Convert]::ToUInt32($Matches[2], 16)
            $usedVal = [Convert]::ToUInt32($Matches[3], 16)
            $sramUsed = "$usedVal B (0x$($Matches[3]))"
            $sramLen = "$lenVal B"
        }
    }

    return [PSCustomObject]@{
        FlashUsed = $flashUsed
        FlashLen  = $flashLen
        SramUsed  = $sramUsed
        SramLen   = $sramLen
    }
}

$Summary = @()

foreach ($cfg in $BuildMatrix) {
    $name = $cfg.Name
    $objDir = Join-Path $ObjRoot $name
    if (Test-Path $objDir) {
        Remove-Item -Recurse -Force -Path $objDir
    }
    New-Item -ItemType Directory -Force -Path $objDir | Out-Null

    $compileArgs = @(
        "-mv7M3", "--code_state=16", "--float_support=vfplib", "-me"
    )
    foreach ($inc in $Includes) {
        $compileArgs += "--include_path=$inc"
    }
    $compileArgs += @(
        "--define=DeviceFamily_CC13X0",
        "--define=CTM_BENCH_MODE=$($cfg.BenchMode)",
        "--define=CTM_ENABLE_UART_LOG=$($cfg.UartLog)",
        "--define=CTM_RF_XOSC_ALWAYS_NEEDED=$($cfg.XoscAlways)",
        "-g",
        "--diag_warning=225",
        "--diag_warning=255",
        "--diag_wrap=off",
        "--display_error_number",
        "--gen_func_subsections=on",
        "--preproc_with_compile",
        "--obj_directory=$objDir",
        "--cmd_file=$CompilerOpt"
    )
    $compileArgs += $Sources

    [void](Invoke-StrictTool -Label "Compile $name" -FilePath $ArmclExe -Arguments $compileArgs)

    $objs = $Sources | ForEach-Object {
        Join-Path $objDir (([System.IO.Path]::GetFileNameWithoutExtension($_)) + ".obj")
    }

    $outPath = Join-Path $OutDir "$name.out"
    $mapPath = Join-Path $OutDir "$name.map"
    $hexPath = Join-Path $OutDir "$name.hex"

    $linkArgs = @(
        "-mv7M3", "--code_state=16", "--float_support=vfplib", "-me",
        "--define=DeviceFamily_CC13X0",
        "-g",
        "--diag_warning=225",
        "--diag_warning=255",
        "--diag_wrap=off",
        "--display_error_number",
        "--gen_func_subsections=on",
        "-z",
        "-m$mapPath",
        "-i$SdkRoot\source",
        "-i$SdkRoot\kernel\tirtos\packages",
        "-iC:\ti\ti-cgt-arm_18.12.5.LTS\lib",
        "--diag_wrap=off",
        "--display_error_number",
        "--warn_sections",
        "--rom_model",
        "-o", $outPath
    )
    $linkArgs += $objs
    $linkArgs += $LinkerCmdApp
    $linkArgs += $LinkLibs

    [void](Invoke-StrictTool -Label "Link $name" -FilePath $ArmclExe -Arguments $linkArgs)

    $hexArgs = @(
        "--intel",
        "--memwidth=8",
        "--romwidth=8",
        "-o", $hexPath,
        $outPath
    )
    [void](Invoke-StrictTool -Label "Hex $name" -FilePath $ArmhexExe -Arguments $hexArgs)

    $mem = Parse-MapMemory -MapPath $mapPath
    $outSize = (Get-Item -Path $outPath).Length
    $hexSize = (Get-Item -Path $hexPath).Length
    $mapSize = (Get-Item -Path $mapPath).Length

    $Summary += [PSCustomObject]@{
        Target    = $name
        FlashUsed = $mem.FlashUsed
        SramUsed  = $mem.SramUsed
        OutBytes  = $outSize
        HexBytes  = $hexSize
        MapBytes  = $mapSize
    }
}

$xosc1Hash = (Get-FileHash -Algorithm SHA256 -Path (Join-Path $OutDir "h1b_standby_xosc1.hex")).Hash
$xosc0Hash = (Get-FileHash -Algorithm SHA256 -Path (Join-Path $OutDir "h1b_standby_xosc0.hex")).Hash
if ($xosc1Hash -eq $xosc0Hash) {
    throw "h1b_standby_xosc1.hex and h1b_standby_xosc0.hex are identical; xoscHfAlwaysNeeded did not take effect!"
}

Write-Host ""
Write-Host "=== H1+H2 BENCH BUILD SUMMARY ($OutDir) ==="
$Summary | Format-Table -AutoSize | Out-String | Write-Host
Write-Host "xoscHfAlwaysNeeded=1 SHA256: $xosc1Hash"
Write-Host "xoscHfAlwaysNeeded=0 SHA256: $xosc0Hash"
Write-Host "ALL 5 H1+H2 BENCH IMAGES BUILT SUCCESSFULLY."
