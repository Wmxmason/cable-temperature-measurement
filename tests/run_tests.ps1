$ErrorActionPreference = "Stop"

$RepoRoot = Split-Path -Parent $PSScriptRoot
$GccExe = "C:\mingw64\bin\gcc.exe"
$ArmclExe = "C:\ti\ti-cgt-arm_18.12.5.LTS\bin\armcl.exe"
$SdkRoot = "C:\ti\simplelink_cc13x0_sdk_4_20_02_07"
$CompilerOpt = "D:\cable temperature measurement\tirtos_builds_CC1310_LAUNCHXL_release_ccs\Debug\configPkg\compiler.opt"
$PythonExe = "python"

$HostBinDir = Join-Path $env:TEMP "ctm_host_tests"
$ArmObjDir = Join-Path $env:TEMP "ctm_arm_check"

New-Item -ItemType Directory -Force -Path $HostBinDir | Out-Null
New-Item -ItemType Directory -Force -Path $ArmObjDir | Out-Null

function Invoke-Checked {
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
    return ($output -join "`n")
}

# 1. 80-column trailing comment check
[void](Invoke-Checked -Label "Style Check (80-col trailing comments)" -FilePath $PythonExe -Arguments @(
    (Join-Path $RepoRoot "tests\check_style_80col.py")
))
[void](Invoke-Checked -Label "Style Check (smartrf_settings_lrm)" -FilePath $PythonExe -Arguments @(
    (Join-Path $RepoRoot "tests\check_style_80col.py"),
    (Join-Path $RepoRoot "Bsp\Inc\smartrf_settings_lrm.h"),
    (Join-Path $RepoRoot "Bsp\Src\smartrf_settings_lrm.c")
))

# 2. Host GCC (-std=c99 -Wall -Wextra -Werror) unit and simulation tests
$GccCommonFlags = @("-std=c99", "-Wall", "-Wextra", "-Werror")

$NtcCurveExe = Join-Path $HostBinDir "ctm_ntc_curve_test.exe"
[void](Invoke-Checked -Label "Build ntc_curve_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        (Join-Path $RepoRoot "tests\ntc_curve_test.c"),
        (Join-Path $RepoRoot "Core\Src\ntc_curve.c"),
        "-lm", "-o", $NtcCurveExe
    )
))
[void](Invoke-Checked -Label "Run ntc_curve_test" -FilePath $NtcCurveExe -Arguments @())

$NtcDriverExe = Join-Path $HostBinDir "ctm_ntc_driver_test.exe"
[void](Invoke-Checked -Label "Build ntc_driver_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "tests\stubs"),
        "-I", (Join-Path $RepoRoot "Driver\Inc"),
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        (Join-Path $RepoRoot "tests\ntc_driver_test.c"),
        (Join-Path $RepoRoot "Driver\Src\ntc.c"),
        (Join-Path $RepoRoot "Core\Src\ntc_curve.c"),
        "-lm", "-o", $NtcDriverExe
    )
))
foreach ($scenario in @("normal", "average", "ntc-open", "supply-open", "pin-open", "pin-gate-fail", "supply-only")) {
    [void](Invoke-Checked -Label "Run ntc_driver_test ($scenario)" -FilePath $NtcDriverExe -Arguments @($scenario))
}

$TimeWrapExe = Join-Path $HostBinDir "ctm_time_wrap_test.exe"
[void](Invoke-Checked -Label "Build time_wrap_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        (Join-Path $RepoRoot "tests\time_wrap_test.c"),
        "-o", $TimeWrapExe
    )
))
[void](Invoke-Checked -Label "Run time_wrap_test" -FilePath $TimeWrapExe -Arguments @())

$ProtoV3Exe = Join-Path $HostBinDir "ctm_proto_v3_test.exe"
[void](Invoke-Checked -Label "Build proto_v3_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        (Join-Path $RepoRoot "tests\proto_v3_test.c"),
        (Join-Path $RepoRoot "Core\Src\proto_v3.c"),
        "-o", $ProtoV3Exe
    )
))
[void](Invoke-Checked -Label "Run proto_v3_test" -FilePath $ProtoV3Exe -Arguments @())

$SensorFsmExe = Join-Path $HostBinDir "ctm_sensor_fsm_test.exe"
[void](Invoke-Checked -Label "Build sensor_fsm_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        "-I", (Join-Path $RepoRoot "Middlewares\Proto\Inc"),
        (Join-Path $RepoRoot "tests\sensor_fsm_test.c"),
        (Join-Path $RepoRoot "Middlewares\Proto\Src\sensor_fsm.c"),
        (Join-Path $RepoRoot "Core\Src\proto_v3.c"),
        "-o", $SensorFsmExe
    )
))
[void](Invoke-Checked -Label "Run sensor_fsm_test" -FilePath $SensorFsmExe -Arguments @())

$RfLinkExe = Join-Path $HostBinDir "ctm_rf_link_test.exe"
[void](Invoke-Checked -Label "Build rf_link_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "tests\stubs"),
        "-I", (Join-Path $RepoRoot "Driver\Inc"),
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        (Join-Path $RepoRoot "tests\rf_link_test.c"),
        (Join-Path $RepoRoot "Driver\Src\rf_link.c"),
        "-o", $RfLinkExe
    )
))
[void](Invoke-Checked -Label "Run rf_link_test" -FilePath $RfLinkExe -Arguments @())

$RfSlotEngineExe = Join-Path $HostBinDir "ctm_rf_slot_engine_test.exe"
[void](Invoke-Checked -Label "Build rf_slot_engine_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "tests\stubs"),
        "-I", (Join-Path $RepoRoot "Bsp\Inc"),
        "-I", (Join-Path $RepoRoot "Driver\Inc"),
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        (Join-Path $RepoRoot "tests\rf_slot_engine_test.c"),
        (Join-Path $RepoRoot "Driver\Src\rf_slot_engine.c"),
        "-o", $RfSlotEngineExe
    )
))
[void](Invoke-Checked -Label "Run rf_slot_engine_test" -FilePath $RfSlotEngineExe -Arguments @())

$SmartrfLrmExe = Join-Path $HostBinDir "ctm_smartrf_lrm_test.exe"
[void](Invoke-Checked -Label "Build smartrf_lrm_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "tests\stubs"),
        "-I", (Join-Path $RepoRoot "Bsp\Inc"),
        "-I", (Join-Path $RepoRoot "Driver\Inc"),
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        (Join-Path $RepoRoot "tests\smartrf_lrm_test.c"),
        (Join-Path $RepoRoot "Bsp\Src\smartrf_settings_lrm.c"),
        "-o", $SmartrfLrmExe
    )
))
[void](Invoke-Checked -Label "Run smartrf_lrm_test" -FilePath $SmartrfLrmExe -Arguments @())

$RtcSubsecincExe = Join-Path $HostBinDir "ctm_rtc_subsecinc_test.exe"
[void](Invoke-Checked -Label "Build rtc_subsecinc_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "tests\stubs"),
        "-I", (Join-Path $RepoRoot "Driver\Inc"),
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        "-I", (Join-Path $RepoRoot "Middlewares\Relay\Inc"),
        (Join-Path $RepoRoot "tests\rtc_subsecinc_test.c"),
        (Join-Path $RepoRoot "Driver\Src\rtc_subsecinc.c"),
        "-o", $RtcSubsecincExe
    )
))
[void](Invoke-Checked -Label "Run rtc_subsecinc_test" -FilePath $RtcSubsecincExe -Arguments @())

$NvStoreExe = Join-Path $HostBinDir "ctm_nv_store_test.exe"
[void](Invoke-Checked -Label "Build nv_store_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "tests\stubs"),
        "-I", (Join-Path $RepoRoot "Driver\Inc"),
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        (Join-Path $RepoRoot "tests\nv_store_test.c"),
        (Join-Path $RepoRoot "Driver\Src\nv_store.c"),
        (Join-Path $RepoRoot "Core\Src\proto_v3.c"),
        "-o", $NvStoreExe
    )
))
[void](Invoke-Checked -Label "Run nv_store_test" -FilePath $NvStoreExe -Arguments @())

$IntraAreaMgrExe = Join-Path $HostBinDir "ctm_intra_area_mgr_test.exe"
[void](Invoke-Checked -Label "Build intra_area_mgr_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        "-I", (Join-Path $RepoRoot "Middlewares\Relay\Inc"),
        (Join-Path $RepoRoot "tests\intra_area_mgr_test.c"),
        (Join-Path $RepoRoot "Middlewares\Relay\Src\intra_area_mgr.c"),
        (Join-Path $RepoRoot "Core\Src\proto_v3.c"),
        "-o", $IntraAreaMgrExe
    )
))
[void](Invoke-Checked -Label "Run intra_area_mgr_test" -FilePath $IntraAreaMgrExe -Arguments @())

$AggQueueArbiterExe = Join-Path $HostBinDir "ctm_agg_queue_arbiter_test.exe"
[void](Invoke-Checked -Label "Build agg_queue_arbiter_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        "-I", (Join-Path $RepoRoot "Middlewares\Relay\Inc"),
        (Join-Path $RepoRoot "tests\agg_queue_arbiter_test.c"),
        (Join-Path $RepoRoot "Middlewares\Relay\Src\agg_queue_arbiter.c"),
        (Join-Path $RepoRoot "Middlewares\Relay\Src\intra_area_mgr.c"),
        (Join-Path $RepoRoot "Core\Src\proto_v3.c"),
        "-o", $AggQueueArbiterExe
    )
))
[void](Invoke-Checked -Label "Run agg_queue_arbiter_test" -FilePath $AggQueueArbiterExe -Arguments @())

$SyncRatRtcExe = Join-Path $HostBinDir "ctm_sync_rat_rtc_test.exe"
[void](Invoke-Checked -Label "Build sync_rat_rtc_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        "-I", (Join-Path $RepoRoot "Middlewares\Relay\Inc"),
        (Join-Path $RepoRoot "tests\sync_rat_rtc_test.c"),
        (Join-Path $RepoRoot "Middlewares\Relay\Src\sync_rat_rtc.c"),
        (Join-Path $RepoRoot "Core\Src\proto_v3.c"),
        "-lm", "-o", $SyncRatRtcExe
    )
))
[void](Invoke-Checked -Label "Run sync_rat_rtc_test" -FilePath $SyncRatRtcExe -Arguments @())

$BypassDedupFsmExe = Join-Path $HostBinDir "ctm_bypass_dedup_fsm_test.exe"
[void](Invoke-Checked -Label "Build bypass_dedup_fsm_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        "-I", (Join-Path $RepoRoot "Middlewares\Relay\Inc"),
        (Join-Path $RepoRoot "tests\bypass_dedup_fsm_test.c"),
        (Join-Path $RepoRoot "Middlewares\Relay\Src\bypass_dedup_fsm.c"),
        (Join-Path $RepoRoot "Core\Src\proto_v3.c"),
        "-o", $BypassDedupFsmExe
    )
))
[void](Invoke-Checked -Label "Run bypass_dedup_fsm_test" -FilePath $BypassDedupFsmExe -Arguments @())

$SchedCutoverExe = Join-Path $HostBinDir "ctm_sched_cutover_test.exe"
[void](Invoke-Checked -Label "Build sched_cutover_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        "-I", (Join-Path $RepoRoot "Middlewares\Relay\Inc"),
        (Join-Path $RepoRoot "tests\sched_cutover_test.c"),
        (Join-Path $RepoRoot "Middlewares\Relay\Src\sched_cutover.c"),
        (Join-Path $RepoRoot "Core\Src\proto_v3.c"),
        "-o", $SchedCutoverExe
    )
))
[void](Invoke-Checked -Label "Run sched_cutover_test" -FilePath $SchedCutoverExe -Arguments @())

$ChainSimExe = Join-Path $HostBinDir "ctm_chain_sim_test.exe"
[void](Invoke-Checked -Label "Build chain_sim_test" -FilePath $GccExe -Arguments (
    $GccCommonFlags + @(
        "-I", (Join-Path $RepoRoot "Core\Inc"),
        "-I", (Join-Path $RepoRoot "Middlewares\Proto\Inc"),
        "-I", (Join-Path $RepoRoot "Middlewares\Relay\Inc"),
        (Join-Path $RepoRoot "tests\chain_sim_test.c"),
        (Join-Path $RepoRoot "Middlewares\Relay\Src\intra_area_mgr.c"),
        (Join-Path $RepoRoot "Middlewares\Relay\Src\agg_queue_arbiter.c"),
        (Join-Path $RepoRoot "Middlewares\Relay\Src\sync_rat_rtc.c"),
        (Join-Path $RepoRoot "Middlewares\Relay\Src\bypass_dedup_fsm.c"),
        (Join-Path $RepoRoot "Middlewares\Relay\Src\sched_cutover.c"),
        (Join-Path $RepoRoot "Middlewares\Proto\Src\sensor_fsm.c"),
        (Join-Path $RepoRoot "Core\Src\proto_v3.c"),
        "-o", $ChainSimExe
    )
))
[void](Invoke-Checked -Label "Run chain_sim_test" -FilePath $ChainSimExe -Arguments @())

# 3. TI armcl 18.12.5.LTS Cortex-M3 cross-compile check (zero warnings)
$ArmSources = @(
    (Join-Path $RepoRoot "Bsp\Src\smartrf_settings_lrm.c")
)
foreach ($dir in @("Core\Src", "Driver\Src", "Tasks\Src", "Middlewares\Proto\Src", "Middlewares\Relay\Src")) {
    $fullDir = Join-Path $RepoRoot $dir
    if (Test-Path $fullDir) {
        $ArmSources += Get-ChildItem -Path $fullDir -Filter "*.c" | Sort-Object Name | ForEach-Object { $_.FullName }
    }
}

$ArmIncludes = @(
    $RepoRoot,
    (Join-Path $RepoRoot "Core\Inc"),
    (Join-Path $RepoRoot "Bsp\Inc"),
    (Join-Path $RepoRoot "Driver\Inc"),
    (Join-Path $RepoRoot "System\Inc"),
    (Join-Path $RepoRoot "Tasks\Inc"),
    (Join-Path $SdkRoot "source"),
    (Join-Path $SdkRoot "source\ti\posix\ccs"),
    "C:\ti\ti-cgt-arm_18.12.5.LTS\include"
)
foreach ($mwInc in @("Middlewares\Proto\Inc", "Middlewares\Relay\Inc")) {
    $fullInc = Join-Path $RepoRoot $mwInc
    if (Test-Path $fullInc) {
        $ArmIncludes += $fullInc
    }
}

$ArmArgs = @(
    "-mv7M3", "--code_state=16", "--float_support=vfplib", "-me"
)
foreach ($inc in $ArmIncludes) {
    $ArmArgs += "--include_path=$inc"
}
$ArmArgs += @(
    "--define=DeviceFamily_CC13X0",
    "-g",
    "--diag_warning=225",
    "--diag_warning=255",
    "--diag_wrap=off",
    "--display_error_number",
    "--gen_func_subsections=on",
    "--preproc_with_compile",
    "--obj_directory=$ArmObjDir",
    "--cmd_file=$CompilerOpt"
)
$ArmArgs += $ArmSources

$armOutput = Invoke-Checked -Label "TI armcl Cross-Compile Check ($($ArmSources.Count) files)" -FilePath $ArmclExe -Arguments $ArmArgs
if ($armOutput -match "(?i)\bwarning\s*#") {
    throw "TI armcl emitted compiler warnings; zero warnings required."
}

foreach ($uartMode in @(0, 1)) {
    $ArmVariantArgs = @(
        "-mv7M3", "--code_state=16", "--float_support=vfplib", "-me"
    )
    foreach ($inc in $ArmIncludes) {
        $ArmVariantArgs += "--include_path=$inc"
    }
    $ArmVariantArgs += @(
        "--define=DeviceFamily_CC13X0",
        "--define=CTM_ENABLE_UART_LOG=$uartMode",
        "-g",
        "--diag_warning=225",
        "--diag_warning=255",
        "--diag_wrap=off",
        "--display_error_number",
        "--gen_func_subsections=on",
        "--preproc_with_compile",
        "--obj_directory=$ArmObjDir",
        "--cmd_file=$CompilerOpt",
        (Join-Path $RepoRoot "Tasks\Src\temperature_task.c")
    )
    $variantOut = Invoke-Checked -Label "TI armcl Variant Check (CTM_ENABLE_UART_LOG=$uartMode)" -FilePath $ArmclExe -Arguments $ArmVariantArgs
    if ($variantOut -match "(?i)\bwarning\s*#") {
        throw "TI armcl emitted compiler warnings for CTM_ENABLE_UART_LOG=$uartMode."
    }
}

foreach ($uartMode in @(0, 1)) {
    $ArmSensorArgs = @(
        "-mv7M3", "--code_state=16", "--float_support=vfplib", "-me"
    )
    foreach ($inc in $ArmIncludes) {
        $ArmSensorArgs += "--include_path=$inc"
    }
    $ArmSensorArgs += @(
        "--define=DeviceFamily_CC13X0",
        "--define=CTM_ENABLE_UART_LOG=$uartMode",
        "-g",
        "--diag_warning=225",
        "--diag_warning=255",
        "--diag_wrap=off",
        "--display_error_number",
        "--gen_func_subsections=on",
        "--preproc_with_compile",
        "--obj_directory=$ArmObjDir",
        "--cmd_file=$CompilerOpt",
        (Join-Path $RepoRoot "Tasks\Src\sensor_task.c")
    )
    $sensorOut = Invoke-Checked -Label "TI armcl Variant Check (sensor_task.c CTM_ENABLE_UART_LOG=$uartMode)" -FilePath $ArmclExe -Arguments $ArmSensorArgs
    if ($sensorOut -match "(?i)\bwarning\s*#") {
        throw "TI armcl emitted compiler warnings for sensor_task.c CTM_ENABLE_UART_LOG=$uartMode."
    }
}

foreach ($appMode in @(0, 1, 3)) {
    $ArmAppArgs = @(
        "-mv7M3", "--code_state=16", "--float_support=vfplib", "-me"
    )
    foreach ($inc in $ArmIncludes) {
        $ArmAppArgs += "--include_path=$inc"
    }
    $ArmAppArgs += @(
        "--define=DeviceFamily_CC13X0",
        "--define=CTM_APP_MODE=$appMode",
        "-g",
        "--diag_warning=225",
        "--diag_warning=255",
        "--diag_wrap=off",
        "--display_error_number",
        "--gen_func_subsections=on",
        "--preproc_with_compile",
        "--obj_directory=$ArmObjDir",
        "--cmd_file=$CompilerOpt",
        (Join-Path $RepoRoot "Tasks\Src\main_tirtos.c")
    )
    $appOut = Invoke-Checked -Label "TI armcl Variant Check (CTM_APP_MODE=$appMode)" -FilePath $ArmclExe -Arguments $ArmAppArgs
    if ($appOut -match "(?i)\bwarning\s*#") {
        throw "TI armcl emitted compiler warnings for CTM_APP_MODE=$appMode."
    }
}

foreach ($h4Role in @(0, 1)) {
    foreach ($uartMode in @(0, 1)) {
        $ArmH4Args = @(
            "-mv7M3", "--code_state=16", "--float_support=vfplib", "-me"
        )
        foreach ($inc in $ArmIncludes) {
            $ArmH4Args += "--include_path=$inc"
        }
        $ArmH4Args += @(
            "--define=DeviceFamily_CC13X0",
            "--define=CTM_H4_ROLE=$h4Role",
            "--define=CTM_ENABLE_UART_LOG=$uartMode",
            "-g",
            "--diag_warning=225",
            "--diag_warning=255",
            "--diag_wrap=off",
            "--display_error_number",
            "--gen_func_subsections=on",
            "--preproc_with_compile",
            "--obj_directory=$ArmObjDir",
            "--cmd_file=$CompilerOpt",
            (Join-Path $RepoRoot "Tasks\Src\h4_bench_task.c")
        )
        $h4Out = Invoke-Checked -Label "TI armcl Variant Check (h4_bench_task.c ROLE=$h4Role UART=$uartMode)" -FilePath $ArmclExe -Arguments $ArmH4Args
        if ($h4Out -match "(?i)\bwarning\s*#") {
            throw "TI armcl emitted compiler warnings for h4_bench_task.c ROLE=$h4Role UART=$uartMode."
        }
    }
}

foreach ($dropN in @(0, 3)) {
    $ArmRelayArgs = @(
        "-mv7M3", "--code_state=16", "--float_support=vfplib", "-me"
    )
    foreach ($inc in $ArmIncludes) {
        $ArmRelayArgs += "--include_path=$inc"
    }
    $ArmRelayArgs += @(
        "--define=DeviceFamily_CC13X0",
        "--define=CTM_H3_RELAY_DROP_L1_EVERY_N=$dropN",
        "-g",
        "--diag_warning=225",
        "--diag_warning=255",
        "--diag_wrap=off",
        "--display_error_number",
        "--gen_func_subsections=on",
        "--preproc_with_compile",
        "--obj_directory=$ArmObjDir",
        "--cmd_file=$CompilerOpt",
        (Join-Path $RepoRoot "Tasks\Src\h3_relay_stub_task.c")
    )
    $relayOut = Invoke-Checked -Label "TI armcl Variant Check (h3_relay_stub_task.c DROP_L1_EVERY_N=$dropN)" -FilePath $ArmclExe -Arguments $ArmRelayArgs
    if ($relayOut -match "(?i)\bwarning\s*#") {
        throw "TI armcl emitted compiler warnings for h3_relay_stub_task.c DROP_L1_EVERY_N=$dropN."
    }
}

foreach ($benchMode in @(0, 1, 2, 3)) {
    $ArmBenchArgs = @(
        "-mv7M3", "--code_state=16", "--float_support=vfplib", "-me"
    )
    foreach ($inc in $ArmIncludes) {
        $ArmBenchArgs += "--include_path=$inc"
    }
    $ArmBenchArgs += @(
        "--define=DeviceFamily_CC13X0",
        "--define=CTM_BENCH_MODE=$benchMode",
        "-g",
        "--diag_warning=225",
        "--diag_warning=255",
        "--diag_wrap=off",
        "--display_error_number",
        "--gen_func_subsections=on",
        "--preproc_with_compile",
        "--obj_directory=$ArmObjDir",
        "--cmd_file=$CompilerOpt",
        (Join-Path $RepoRoot "Tasks\Src\main_tirtos.c")
    )
    $benchOut = Invoke-Checked -Label "TI armcl Variant Check (CTM_BENCH_MODE=$benchMode)" -FilePath $ArmclExe -Arguments $ArmBenchArgs
    if ($benchOut -match "(?i)\bwarning\s*#") {
        throw "TI armcl emitted compiler warnings for CTM_BENCH_MODE=$benchMode."
    }
}

foreach ($xoscMode in @(0, 1)) {
    $ArmXoscArgs = @(
        "-mv7M3", "--code_state=16", "--float_support=vfplib", "-me"
    )
    foreach ($inc in $ArmIncludes) {
        $ArmXoscArgs += "--include_path=$inc"
    }
    $ArmXoscArgs += @(
        "--define=DeviceFamily_CC13X0",
        "--define=CTM_RF_XOSC_ALWAYS_NEEDED=$xoscMode",
        "-g",
        "--diag_warning=225",
        "--diag_warning=255",
        "--diag_wrap=off",
        "--display_error_number",
        "--gen_func_subsections=on",
        "--preproc_with_compile",
        "--obj_directory=$ArmObjDir",
        "--cmd_file=$CompilerOpt",
        (Join-Path $RepoRoot "System\Src\CC1310_LAUNCHXL.c")
    )
    $xoscOut = Invoke-Checked -Label "TI armcl Variant Check (CTM_RF_XOSC_ALWAYS_NEEDED=$xoscMode)" -FilePath $ArmclExe -Arguments $ArmXoscArgs
    if ($xoscOut -match "(?i)\bwarning\s*#") {
        throw "TI armcl emitted compiler warnings for CTM_RF_XOSC_ALWAYS_NEEDED=$xoscMode."
    }
}

Write-Host "ALL CHECKS PASSED."
