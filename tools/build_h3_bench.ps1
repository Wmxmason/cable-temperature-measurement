$ErrorActionPreference = "Stop"

$RepoRoot = Split-Path -Parent $PSScriptRoot
$ArmclExe = "C:\ti\ti-cgt-arm_18.12.5.LTS\bin\armcl.exe"
$ArmhexExe = "C:\ti\ti-cgt-arm_18.12.5.LTS\bin\armhex.exe"
$ArmnmExe = "C:\ti\ti-cgt-arm_18.12.5.LTS\bin\armnm.exe"
$PythonExe = "python"
$SdkRoot = "C:\ti\simplelink_cc13x0_sdk_4_20_02_07"
$CompilerOpt = "D:\cable temperature measurement\tirtos_builds_CC1310_LAUNCHXL_release_ccs\Debug\configPkg\compiler.opt"
$LinkerCmdGen = "D:\cable temperature measurement\tirtos_builds_CC1310_LAUNCHXL_release_ccs\Debug\configPkg\linker.cmd"
$LinkerCmdApp = Join-Path $RepoRoot "System\Config\CC1310_LAUNCHXL_TIRTOS.cmd"
$OutDir = Join-Path $RepoRoot "build\h3_bench"
$ObjRoot = Join-Path $env:TEMP "ctm_h3_bench_obj"

$MaxFlashBytes = 92160
$MaxSramBytes = 14131
$NvsStartAddr = [uint32]0x0001A000
$NvsSizeBytes = [uint32]0x00004000
$NvsEndAddr = $NvsStartAddr + $NvsSizeBytes

$BuildMatrix = @(
    @{
        Name       = "h3_sensor_prod"
        Role       = "sensor"
        AppMode    = 0
        UartLog    = 0
        XoscAlways = 0
        DropL1N    = $null
    },
    @{
        Name       = "h3_sensor_debug"
        Role       = "sensor"
        AppMode    = 0
        UartLog    = 1
        XoscAlways = 0
        DropL1N    = $null
    },
    @{
        Name       = "h3_relay_stub"
        Role       = "relay"
        AppMode    = 1
        UartLog    = 1
        XoscAlways = 0
        DropL1N    = 3
    },
    @{
        Name       = "h3_relay_stub_nodrop"
        Role       = "relay"
        AppMode    = 1
        UartLog    = 1
        XoscAlways = 0
        DropL1N    = 0
    }
)

$CommonSources = @(
    (Join-Path $RepoRoot "Bsp\Src\RFQueue.c"),
    (Join-Path $RepoRoot "Bsp\Src\smartrf_settings.c"),
    (Join-Path $RepoRoot "Core\Src\proto_v3.c"),
    (Join-Path $RepoRoot "Driver\Src\rf_link.c"),
    (Join-Path $RepoRoot "System\Config\ccfg.c"),
    (Join-Path $RepoRoot "System\Src\CC1310_LAUNCHXL.c"),
    (Join-Path $RepoRoot "System\Src\CC1310_LAUNCHXL_fxns.c"),
    (Join-Path $RepoRoot "Tasks\Src\main_tirtos.c")
)

$SensorOnlySources = @(
    (Join-Path $RepoRoot "Core\Src\ntc_curve.c"),
    (Join-Path $RepoRoot "Driver\Src\ntc.c"),
    (Join-Path $RepoRoot "Driver\Src\nv_store.c"),
    (Join-Path $RepoRoot "Middlewares\Proto\Src\sensor_fsm.c"),
    (Join-Path $RepoRoot "Tasks\Src\sensor_task.c")
)

$RelayOnlySources = @(
    (Join-Path $RepoRoot "Tasks\Src\h3_relay_stub_task.c")
)

$Includes = @(
    $RepoRoot,
    (Join-Path $RepoRoot "Core\Inc"),
    (Join-Path $RepoRoot "Bsp\Inc"),
    (Join-Path $RepoRoot "Driver\Inc"),
    (Join-Path $RepoRoot "System\Inc"),
    (Join-Path $RepoRoot "Tasks\Inc"),
    (Join-Path $RepoRoot "Middlewares\Proto\Inc"),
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

    $flashUsed = $null
    $flashHex = "N/A"
    $sramUsed = $null
    $sramHex = "N/A"

    foreach ($line in (Get-Content -Path $MapPath)) {
        if ($line -match '^\s*FLASH\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+') {
            $flashUsed = [Convert]::ToUInt32($Matches[3], 16)
            $flashHex = $Matches[3]
        }
        elseif ($line -match '^\s*SRAM\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+') {
            $sramUsed = [Convert]::ToUInt32($Matches[3], 16)
            $sramHex = $Matches[3]
        }
    }

    if ($null -eq $flashUsed -or $null -eq $sramUsed) {
        throw "Failed to parse FLASH/SRAM usage from $MapPath"
    }

    return [PSCustomObject]@{
        FlashBytes = $flashUsed
        FlashText  = "$flashUsed B (0x$flashHex)"
        SramBytes  = $sramUsed
        SramText   = "$sramUsed B (0x$sramHex)"
    }
}

function Test-SensorNvsMap {
    param([string]$MapPath)

    $lines = Get-Content -Path $MapPath
    $flashBufFound = $false
    $overlaps = @()
    $inSectionMap = $false

    foreach ($line in $lines) {
        if ($line -match '^\s*SECTION ALLOCATION MAP\s*$') {
            $inSectionMap = $true
            continue
        }
        if ($inSectionMap -and $line -match '^\s*(MODULE SUMMARY|LINKER GENERATED|GLOBAL SYMBOLS)') {
            $inSectionMap = $false
        }

        if ($inSectionMap) {
            if ($line -match '^\s*([0-9a-fA-F]{8})\s+([0-9a-fA-F]{8})\s+(\S.*)') {
                $addr = [Convert]::ToUInt32($Matches[1], 16)
                $size = [Convert]::ToUInt32($Matches[2], 16)
                $rest = $Matches[3].Trim()
                if ($rest -match '\bflashBuf\b') {
                    if ($addr -eq $NvsStartAddr -and $size -eq $NvsSizeBytes) {
                        $flashBufFound = $true
                    }
                    else {
                        $overlaps += "flashBuf misplaced: addr=0x$($addr.ToString('x8')) size=0x$($size.ToString('x8'))"
                    }
                }
                elseif ($size -gt 0 -and $addr -lt $NvsEndAddr -and ($addr + $size) -gt $NvsStartAddr) {
                    if ($rest -notmatch '^\.TI\.bound:flashBuf' -and $rest -notmatch 'CC1310_LAUNCHXL\.obj \(\.TI\.bound:flashBuf\)') {
                        $overlaps += "overlap: 0x$($addr.ToString('x8'))+0x$($size.ToString('x8')) $rest"
                    }
                }
            }
        }
        if (-not $flashBufFound -and $line -match '^\s*\.TI\.bound:flashBuf\s+\d+\s+([0-9a-fA-F]{8})\s+([0-9a-fA-F]{8})\s+UNINITIALIZED') {
            $addr = [Convert]::ToUInt32($Matches[1], 16)
            $size = [Convert]::ToUInt32($Matches[2], 16)
            if ($addr -eq $NvsStartAddr -and $size -eq $NvsSizeBytes) {
                $flashBufFound = $true
            }
            else {
                throw "flashBuf section misplaced in ${MapPath}: addr=0x$($addr.ToString('x8')) size=0x$($size.ToString('x8'))"
            }
        }
    }

    if (-not $flashBufFound) {
        throw "flashBuf at 0x0001a000 (size 0x00004000) not found in $MapPath"
    }
    if ($overlaps.Count -gt 0) {
        throw "NVS region overlap detected in ${MapPath}: $($overlaps -join '; ')"
    }
    return "PASS (0x1A000..0x1DFFF)"
}

function Test-NoHeapSymbols {
    param(
        [string]$ObjDir,
        [string[]]$ObjNames,
        [bool]$ForbidUartInSensorTask
    )

    $forbidden = @("pthread_create", "Task_create", "ti_sysbios_knl_Task_create", "malloc", "calloc", "realloc", "free")
    foreach ($objName in $ObjNames) {
        $objPath = Join-Path $ObjDir $objName
        if (-not (Test-Path $objPath)) {
            throw "Expected object file missing for symbol audit: $objPath"
        }
        $nmOut = & $ArmnmExe $objPath 2>&1
        if ($LASTEXITCODE -ne 0) {
            throw "armnm failed on $objPath"
        }
        foreach ($line in $nmOut) {
            if ($line -match '^\s*[0-9a-fA-F]*\s+[A-Za-z]\s+(\S+)\s*$') {
                $sym = $Matches[1]
                foreach ($bad in $forbidden) {
                    if ($sym -ceq $bad) {
                        throw "Forbidden heap/dynamic-task symbol '$sym' referenced in $objPath"
                    }
                }
                if ($ForbidUartInSensorTask -and $objName -ceq "sensor_task.obj") {
                    if ($sym -ceq "UART_open" -or $sym -ceq "UART_write") {
                        throw "Forbidden UART symbol '$sym' referenced in production $objPath"
                    }
                }
            }
        }
    }
    if ($ForbidUartInSensorTask) {
        return "PASS (0 heap, 0 UART)"
    }
    return "PASS (0 heap)"
}

function Test-CcfgHex {
    param([string]$HexPath)

    $pyScript = @'
import sys

hex_path = sys.argv[1]
data = {}
base = 0
with open(hex_path, "r", encoding="ascii") as f:
    for line in f:
        line = line.strip()
        if not line.startswith(":"):
            continue
        raw = bytes.fromhex(line[1:])
        cnt = raw[0]
        addr = (raw[1] << 8) | raw[2]
        typ = raw[3]
        if typ == 4:
            base = ((raw[4] << 8) | raw[5]) << 16
        elif typ == 0:
            for i in range(cnt):
                data[base + addr + i] = raw[4 + i]

missing = [a for a in range(0x1FFA8, 0x20000) if a not in data]
if missing:
    raise SystemExit(f"Missing {len(missing)} CCFG byte(s), first=0x{missing[0]:05X}")

def word_le(start):
    return int.from_bytes(bytes(data[start + i] for i in range(4)), "little")

bl_cfg = word_le(0x1FFD8)
erase_cfg = word_le(0x1FFDC)
tap0 = word_le(0x1FFE4)
tap1 = word_le(0x1FFE8)
img_valid = word_le(0x1FFEC)

if tap0 != 0xFFC500C5:
    raise SystemExit(f"CCFG_TAP_DAP_0=0x{tap0:08X}, expected 0xFFC500C5")
if tap1 != 0xFF000000:
    raise SystemExit(f"CCFG_TAP_DAP_1=0x{tap1:08X}, expected 0xFF000000")
if (erase_cfg & 0x00000101) != 0x00000101:
    raise SystemExit(f"ERASE_CONF=0x{erase_cfg:08X} disables chip/bank erase")
if bl_cfg != 0x00FFFFFF:
    raise SystemExit(f"BL_CONFIG=0x{bl_cfg:08X}, expected 0x00FFFFFF")
if img_valid != 0x00000000:
    raise SystemExit(f"IMAGE_VALID_CONF=0x{img_valid:08X}, expected 0x00000000")

print(f"PASS (TAP0=0x{tap0:08X} TAP1=0x{tap1:08X} ERASE=0x{erase_cfg:08X})")
'@
    $out = $pyScript | & $PythonExe - $HexPath 2>&1
    if ($LASTEXITCODE -ne 0) {
        throw "CCFG hex audit failed for ${HexPath}: $($out -join ' ')"
    }
    return ($out -join " ").Trim()
}

$Summary = @()

foreach ($cfg in $BuildMatrix) {
    $name = $cfg.Name
    $objDir = Join-Path $ObjRoot $name
    if (Test-Path $objDir) {
        Remove-Item -Recurse -Force -Path $objDir
    }
    New-Item -ItemType Directory -Force -Path $objDir | Out-Null

    $sources = @() + $CommonSources
    if ($cfg.Role -eq "sensor") {
        $sources += $SensorOnlySources
    }
    else {
        $sources += $RelayOnlySources
    }

    $compileArgs = @(
        "-mv7M3", "--code_state=16", "--float_support=vfplib", "-me"
    )
    foreach ($inc in $Includes) {
        $compileArgs += "--include_path=$inc"
    }
    $compileArgs += @(
        "--define=DeviceFamily_CC13X0",
        "--define=CTM_APP_MODE=$($cfg.AppMode)",
        "--define=CTM_ENABLE_UART_LOG=$($cfg.UartLog)",
        "--define=CTM_RF_XOSC_ALWAYS_NEEDED=$($cfg.XoscAlways)"
    )
    if ($null -ne $cfg.DropL1N) {
        $compileArgs += "--define=CTM_H3_RELAY_DROP_L1_EVERY_N=$($cfg.DropL1N)"
    }
    $compileArgs += @(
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
    $compileArgs += $sources

    [void](Invoke-StrictTool -Label "Compile $name" -FilePath $ArmclExe -Arguments $compileArgs)

    $objs = $sources | ForEach-Object {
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
    if ($mem.FlashBytes -gt $MaxFlashBytes) {
        throw "$name FLASH usage $($mem.FlashBytes) B exceeds budget $MaxFlashBytes B"
    }
    if ($mem.SramBytes -gt $MaxSramBytes) {
        throw "$name SRAM usage $($mem.SramBytes) B exceeds budget $MaxSramBytes B"
    }

    if ($cfg.Role -eq "sensor") {
        $nvsCheck = Test-SensorNvsMap -MapPath $mapPath
        $heapCheck = Test-NoHeapSymbols -ObjDir $objDir -ObjNames @("main_tirtos.obj", "sensor_task.obj", "nv_store.obj") -ForbidUartInSensorTask ($cfg.UartLog -eq 0)
    }
    else {
        $nvsCheck = "N/A (relay)"
        $heapCheck = Test-NoHeapSymbols -ObjDir $objDir -ObjNames @("main_tirtos.obj", "h3_relay_stub_task.obj") -ForbidUartInSensorTask $false
    }
    $ccfgCheck = Test-CcfgHex -HexPath $hexPath

    $Summary += [PSCustomObject]@{
        Target    = $name
        FlashUsed = $mem.FlashText
        SramUsed  = $mem.SramText
        NvsCheck  = $nvsCheck
        HeapCheck = $heapCheck
        CcfgCheck = $ccfgCheck
        HexPath   = $hexPath
    }
}

Write-Host ""
Write-Host "=== H3 BENCH BUILD SUMMARY ($OutDir) ==="
$Summary | Format-Table -AutoSize | Out-String | Write-Host
Write-Host "ALL 4 H3 BENCH IMAGES BUILT AND AUDITED SUCCESSFULLY."
