<#
.SYNOPSIS
    Copperline router perf sampler — stage-level timings + sampled process counters.

.DESCRIPTION
    METHOD: "stage-level + sampled counters". This is NOT a CPU flamegraph and
    produces no call stacks. It has two independent signal sources:

      1. SAMPLED COUNTERS  — every -IntervalMs (default 20 ms) the sampler reads the
         router process's own kernel counters (GetProcessTimes / GetProcessMemoryInfo
         / GetProcessIoCounters via kernel32, with a Get-Process fallback) and each
         thread's cumulative CPU time. That yields a wall-clock time series of
         CPU seconds, RSS, thread count, I/O bytes and per-thread CPU deltas — from
         which cores-busy, memory growth and worker load spread can be derived.

      2. STAGE BUDGET — the router is invoked with --time-stages, which makes it emit
         two JSON lines on stderr:
             {"event":"stage_timings", ...}   engine stage wall times (escape_ms,
                                              guide_ms, graph_ms, astar_ms, verify_ms, ...)
             {"event":"cli_timings", ...}     CLI wrapper (import_ms, cli_verify_ms, ...)
         These are the router's own clock readings, not estimates.

    WHY NOT WPR / ETW: Windows Performance Recorder (wpr.exe) exists on this machine
    (C:\Windows\system32\wpr.exe) but `wpr -start CPU -filemode` fails with
    ERROR 0xc5585011 ("Failed to enable the policy to profile system performance")
    because ETW CPU profiling requires an elevated session. Independently, converting
    .etl to text needs WPAExporter (Windows Performance Toolkit), which is NOT
    installed: there is no WPAExporter.exe / xperf.exe under
    "C:\Program Files (x86)\Windows Kits" (only SDK bin/<ver>/{x64,x86,arm64}), and no
    Windows Performance Toolkit directory at all. tracerpt.exe exists but only dumps
    generic events, not the sampled-stack table WPA would build. So an .etl would be
    unreadable here — this script refuses to produce one and uses option B instead.
    See -Probe to re-check those preconditions on any machine.

    Every output is labelled with its method, so a reader can never mistake it for a
    call-stack profile.

.PARAMETER Board
    Corpus board id (see bench/corpus.json) or a path to a .kicad_pcb / .json board.

.PARAMETER OutDir
    Output root. Default: <repo>/bench/perf/out

.PARAMETER IntervalMs
    Sampling period in milliseconds (default 20) for process counters.

.PARAMETER ThreadSampleMs
    Period for per-thread CPU enumeration (default 250). Enumerating a live process's
    threads requires System.Diagnostics.Process.Refresh(), measured at ~24 ms per call
    on this machine, which would blow the 20 ms budget — so thread CPU is sampled at a
    slower cadence and the achieved rate is recorded in the output.

.PARAMETER NoHighResolution
    Do not raise the system timer resolution (timeBeginPeriod(1)) for the run.

.PARAMETER SelfTest
    Do not touch the router: sample a synthetic CPU-burning child for ~3 s. Proves the
    sampling path works end to end without waiting for a real route.

.PARAMETER Probe
    Print the profiler-capability probe (wpr / WPAExporter / xperf / admin / python)
    and exit.

.EXAMPLE
    pwsh bench/perf/sample.ps1 -Board drone-arm-main -TimeoutS 600

.EXAMPLE
    pwsh bench/perf/sample.ps1 -SelfTest
#>
[CmdletBinding()]
param(
    [string]$Board = "drone-arm-main",
    [string]$OutDir = "",
    [int]$IntervalMs = 20,
    [int]$ThreadSampleMs = 250,
    [int]$Threads = 8,
    [int]$Seed = 42,
    [double]$TimeoutS = 600,
    [int]$MemoryMb = 400,
    [int]$MaxEpochs = 0,
    [string]$Tag = "perf",
    [string]$Exe = "",
    [string[]]$ExtraArgs = @(),
    [switch]$NoHighResolution,
    [switch]$SelfTest,
    [switch]$Probe,
    [switch]$KeepBoardEcho
)

$ErrorActionPreference = "Stop"

# --------------------------------------------------------------------------
# Layout
# --------------------------------------------------------------------------
$scriptDir = if ($PSScriptRoot) { $PSScriptRoot } else { Split-Path -Parent $MyInvocation.MyCommand.Path }
$root = Split-Path -Parent (Split-Path -Parent $scriptDir)   # bench/perf -> bench -> repo
if ($OutDir -eq "") { $OutDir = Join-Path $scriptDir "out" }
$stamp = Get-Date -Format "yyyyMMdd-HHmmss"

function Write-Utf8([string]$Path, [string]$Text) {
    $enc = New-Object System.Text.UTF8Encoding($false)
    [System.IO.File]::WriteAllText($Path, $Text, $enc)
}

# --------------------------------------------------------------------------
# Capability probe
# --------------------------------------------------------------------------
function Get-ProfilerProbe {
    $id = [Security.Principal.WindowsIdentity]::GetCurrent()
    $pr = New-Object Security.Principal.WindowsPrincipal($id)
    $isAdmin = $pr.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)

    $wpr = (Get-Command wpr.exe -ErrorAction SilentlyContinue).Source
    $xperf = (Get-Command xperf.exe -ErrorAction SilentlyContinue).Source
    $wpaexp = (Get-Command wpaexporter.exe -ErrorAction SilentlyContinue).Source
    $wptDir = "C:\Program Files (x86)\Windows Kits\10\Windows Performance Toolkit"
    $wptPresent = Test-Path -LiteralPath $wptDir
    # Anything named *Exporter* inside the Kits tree counts as an extractor.
    $kitExporter = @()
    if (Test-Path -LiteralPath "C:\Program Files (x86)\Windows Kits") {
        $kitExporter = @(Get-ChildItem -LiteralPath "C:\Program Files (x86)\Windows Kits" -Recurse `
                -Include "WPAExporter.exe", "xperf.exe" -ErrorAction SilentlyContinue |
                Select-Object -First 5 -ExpandProperty FullName)
    }
    $tracerpt = (Get-Command tracerpt.exe -ErrorAction SilentlyContinue).Source
    $python = (Get-Command python -ErrorAction SilentlyContinue).Source

    [pscustomobject]@{
        user                  = $id.Name
        is_admin              = $isAdmin
        wpr                   = $wpr
        xperf                 = $xperf
        wpaexporter_on_path   = $wpaexp
        wpt_toolkit_dir       = $wptPresent
        kit_exporters_found   = @($kitExporter)
        tracerpt              = $tracerpt
        python                = $python
        etl_readable          = [bool]($wpaexp -or $xperf -or @($kitExporter).Count -gt 0)
        wpr_usable            = [bool]($wpr -and $isAdmin)
        chosen_option         = if ($wpr -and $isAdmin -and ($wpaexp -or $xperf -or @($kitExporter).Count -gt 0)) {
            "A (ETW via wpr, readable via WPAExporter/xperf)"
        } else { "B (stage-level timings + sampled process counters)" }
    }
}

if ($Probe) {
    Get-ProfilerProbe | Format-List
    return
}

# --------------------------------------------------------------------------
# P/Invoke: kernel counters. Falls back to Get-Process when unavailable.
# --------------------------------------------------------------------------
$NativeOk = $false
try {
    Add-Type -TypeDefinition @"
using System;
using System.Runtime.InteropServices;
public static class CopperlineProbe {
    [StructLayout(LayoutKind.Sequential)]
    public struct IO_COUNTERS {
        public ulong ReadOperationCount, WriteOperationCount, OtherOperationCount;
        public ulong ReadTransferCount, WriteTransferCount, OtherTransferCount;
    }
    [StructLayout(LayoutKind.Sequential)]
    public struct MEMORY_COUNTERS_EX {
        // PROCESS_MEMORY_COUNTERS_EX. PageFaultCount is a DWORD, NOT a SIZE_T.
        // Declaring it as ulong shifts every following field by 8 bytes, which makes
        // WorkingSetSize read QuotaPeakPagedPoolUsage instead — verified wrong.
        public uint cb;
        public uint PageFaultCount;
        public ulong PeakWorkingSetSize, WorkingSetSize;
        public ulong QuotaPeakPagedPoolUsage, QuotaPagedPoolUsage;
        public ulong QuotaPeakNonPagedPoolUsage, QuotaNonPagedPoolUsage;
        public ulong PagefileUsage, PeakPagefileUsage, PrivateUsage;
    }
    [DllImport("kernel32.dll", SetLastError = true)]
    public static extern bool GetProcessTimes(IntPtr h, out long creation, out long exit,
        out long kernel, out long user);
    [DllImport("kernel32.dll", SetLastError = true)]
    public static extern bool GetProcessIoCounters(IntPtr h, out IO_COUNTERS c);
    [DllImport("kernel32.dll", SetLastError = true)]
    public static extern bool K32GetProcessMemoryInfo(IntPtr h, ref MEMORY_COUNTERS_EX c, uint cb);
    [DllImport("winmm.dll")] public static extern uint timeBeginPeriod(uint p);
    [DllImport("winmm.dll")] public static extern uint timeEndPeriod(uint p);
}
"@ -ErrorAction Stop
    $NativeOk = $true
} catch {
    Write-Warning "P/Invoke unavailable ($($_.Exception.Message)); using Get-Process fallback."
}

function New-NativeSample { [pscustomobject]@{ } }  # placeholder type honouring strict mode

function Read-Counters {
    param([System.Diagnostics.Process]$Proc)
    $s = [ordered]@{
        cpu_s = $null; kernel_s = $null; user_s = $null
        rss_mb = $null; private_mb = $null; peak_rss_mb = $null
        read_mb = $null; write_mb = $null; read_ops = $null; write_ops = $null
        threads = $null; source = "none"
    }
    if ($NativeOk) {
        try {
            $h = $Proc.Handle
            $c = New-Object CopperlineProbe+IO_COUNTERS
            if ([CopperlineProbe]::GetProcessIoCounters($h, [ref]$c)) {
                $s.read_mb = [math]::Round($c.ReadTransferCount / 1MB, 3)
                $s.write_mb = [math]::Round($c.WriteTransferCount / 1MB, 3)
                $s.read_ops = [double]$c.ReadOperationCount
                $s.write_ops = [double]$c.WriteOperationCount
            }
            $m = New-Object CopperlineProbe+MEMORY_COUNTERS_EX
            $m.cb = [uint32][System.Runtime.InteropServices.Marshal]::SizeOf($m)
            if ([CopperlineProbe]::K32GetProcessMemoryInfo($h, [ref]$m, $m.cb)) {
                $s.rss_mb = [math]::Round($m.WorkingSetSize / 1MB, 3)
                $s.private_mb = [math]::Round($m.PrivateUsage / 1MB, 3)
                $s.peak_rss_mb = [math]::Round($m.PeakWorkingSetSize / 1MB, 3)
            }
            $tc = 0L; $te = 0L; $tk = 0L; $tu = 0L
            if ([CopperlineProbe]::GetProcessTimes($h, [ref]$tc, [ref]$te, [ref]$tk, [ref]$tu)) {
                $s.kernel_s = [math]::Round($tk / 1e7, 4)
                $s.user_s = [math]::Round($tu / 1e7, 4)
                $s.cpu_s = [math]::Round(($tk + $tu) / 1e7, 4)
            }
            $s.source = "kernel32"
        } catch { $s.source = "fallback" }
    }
    if ($s.source -ne "kernel32") {
        try {
            $Proc.Refresh()
            $s.cpu_s = [math]::Round($Proc.TotalProcessorTime.TotalSeconds, 4)
            $s.rss_mb = [math]::Round($Proc.WorkingSet64 / 1MB, 3)
            $s.private_mb = [math]::Round($Proc.PrivateMemorySize64 / 1MB, 3)
            $s.peak_rss_mb = [math]::Round($Proc.PeakWorkingSet64 / 1MB, 3)
            $s.source = "getprocess"
        } catch { $s.source = "gone" }
    }
    if ($null -eq $s.threads) {
        try { $s.threads = $Proc.Threads.Count } catch { }
    }
    [pscustomobject]$s
}

function Read-ThreadCpu {
    param([System.Diagnostics.Process]$Proc)
    $rows = @()
    try {
        $Proc.Refresh()
        foreach ($t in $Proc.Threads) {
            $cpu = $null
            try { $cpu = [math]::Round($t.TotalProcessorTime.TotalSeconds, 4) } catch { }
            $rows += [pscustomobject]@{ id = $t.Id; cpu_s = $cpu }
        }
    } catch { }
    $rows
}

# --------------------------------------------------------------------------
# Board resolution
# --------------------------------------------------------------------------
function Resolve-Board([string]$Spec) {
    if (Test-Path -LiteralPath $Spec) { return (Resolve-Path -LiteralPath $Spec).Path }
    $corpus = Join-Path $root "bench/corpus.json"
    if (Test-Path -LiteralPath $corpus) {
        $c = Get-Content -LiteralPath $corpus -Raw | ConvertFrom-Json
        foreach ($b in $c.boards) {
            if ($b.id -eq $Spec) {
                if (Test-Path -LiteralPath $b.path) { return $b.path }
                throw "corpus board '$Spec' points at a missing file: $($b.path)"
            }
        }
    }
    throw "board '$Spec' is neither an existing path nor an id in bench/corpus.json"
}

# --------------------------------------------------------------------------
# Core sampling loop: runs $ExePath with $ArgList, samples until exit.
# --------------------------------------------------------------------------
function Invoke-SampledRun {
    param(
        [string]$FilePath,
        [string[]]$ArgList,
        [string]$RunDir,
        [string]$Label
    )

    New-Item -ItemType Directory -Force -Path $RunDir | Out-Null
    $stdoutPath = Join-Path $RunDir "$Label.stdout"
    $stderrPath = Join-Path $RunDir "$Label.err"
    $samplesPath = Join-Path $RunDir "samples.csv"
    $threadsPath = Join-Path $RunDir "threads.csv"

    # Keep the argument string exactly as PowerShell would hand it to the child.
    $argStr = ($ArgList | ForEach-Object {
            if ($_ -match '[\s"]') { '"' + ($_ -replace '"', '\"') + '"' } else { $_ }
        }) -join ' '

    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = $FilePath
    $psi.Arguments = $argStr
    $psi.UseShellExecute = $false
    $psi.CreateNoWindow = $true
    $psi.WorkingDirectory = (Get-Location).Path
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true

    $proc = New-Object System.Diagnostics.Process
    $proc.StartInfo = $psi
    if (-not $proc.Start()) { throw "failed to start $FilePath" }

    # Async drains: without these the child blocks once a pipe buffer fills.
    $outWriter = New-Object System.IO.StreamWriter($stdoutPath, $false, (New-Object System.Text.UTF8Encoding($false)))
    $errWriter = New-Object System.IO.StreamWriter($stderrPath, $false, (New-Object System.Text.UTF8Encoding($false)))
    $outEvt = Register-ObjectEvent -InputObject $proc -EventName OutputDataReceived -Action {
        if ($null -ne $EventArgs.Data) { $Event.MessageData.WriteLine($EventArgs.Data) }
    } -MessageData $outWriter
    $errEvt = Register-ObjectEvent -InputObject $proc -EventName ErrorDataReceived -Action {
        if ($null -ne $EventArgs.Data) { $Event.MessageData.WriteLine($EventArgs.Data) }
    } -MessageData $errWriter
    $proc.BeginOutputReadLine()
    $proc.BeginErrorReadLine()

    $sampler = New-Object System.IO.StreamWriter($samplesPath, $false, (New-Object System.Text.UTF8Encoding($false)))
    $tWriter = New-Object System.IO.StreamWriter($threadsPath, $false, (New-Object System.Text.UTF8Encoding($false)))
    $sampler.WriteLine("t_ms,wall_s,cpu_s,cpu_delta_s,cpu_pct_of_machine,rss_mb,private_mb,peak_rss_mb,threads,read_mb,write_mb,read_ops,write_ops,source")
    $tWriter.WriteLine("t_ms,thread_id,cpu_s")

    $hiRes = $false
    if (-not $NoHighResolution -and $NativeOk) {
        try { if ([CopperlineProbe]::timeBeginPeriod(1) -eq 0) { $hiRes = $true } } catch { }
    }

    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $cores = [Environment]::ProcessorCount
    $prevCpu = $null; $prevT = 0.0
    $samples = New-Object System.Collections.ArrayList
    $threadFirst = @{}; $threadLast = @{}; $threadSamples = 0
    $lastPeak = 0.0
    $sampleCount = 0
    $gaps = New-Object System.Collections.ArrayList
    $lastTick = $null
    $nextThreadAt = 0.0
    $intervalMs = [math]::Max(1, $IntervalMs)
    $threadMs = [math]::Max($intervalMs, $ThreadSampleMs)

    try {
        while ($true) {
            $exited = $false
            try { $exited = $proc.HasExited } catch { $exited = $true }

            $c = Read-Counters -Proc $proc
            $t = $sw.Elapsed.TotalSeconds
            if ($null -ne $lastTick) { [void]$gaps.Add(1000.0 * ($t - $lastTick)) }
            $lastTick = $t
            if ($c.source -in @("kernel32", "getprocess")) {
                $delta = $null; $pct = $null
                if ($null -ne $c.cpu_s -and $null -ne $prevCpu) {
                    $delta = [math]::Max(0.0, $c.cpu_s - $prevCpu)
                    $dt = $t - $prevT
                    if ($dt -gt 0) { $pct = [math]::Round(100.0 * $delta / ($dt * $cores), 2) }
                }
                if ($null -ne $c.cpu_s) { $prevCpu = $c.cpu_s }
                $prevT = $t
                if ($null -ne $c.peak_rss_mb -and $c.peak_rss_mb -gt $lastPeak) { $lastPeak = $c.peak_rss_mb }

                $line = "{0:F1},{1:F3},{2},{3},{4},{5},{6},{7},{8},{9},{10},{11},{12},{13}" -f `
                    ($t * 1000), $t, $c.cpu_s, $delta, $pct, $c.rss_mb, $c.private_mb,
                    $c.peak_rss_mb, $c.threads, $c.read_mb, $c.write_mb, $c.read_ops, $c.write_ops, $c.source
                $sampler.WriteLine($line)
                [void]$samples.Add([pscustomobject]@{
                        t_ms = [math]::Round($t * 1000, 1); cpu_s = $c.cpu_s; rss_mb = $c.rss_mb
                        threads = $c.threads; cpu_pct = $pct
                    })
                $sampleCount++
            }

            # Per-thread cumulative CPU. Enumerating threads needs Process.Refresh(),
            # measured at ~24 ms on this machine — far above the 20 ms counter budget —
            # so this runs on its own slower cadence.
            if (-not $exited -and $t -ge $nextThreadAt) {
                $nextThreadAt = $t + ($threadMs / 1000.0)
                foreach ($th in (Read-ThreadCpu -Proc $proc)) {
                    if ($null -eq $th.cpu_s) { continue }
                    $tWriter.WriteLine(("{0:F1},{1},{2}" -f ($t * 1000), $th.id, $th.cpu_s))
                    if (-not $threadFirst.ContainsKey($th.id)) { $threadFirst[$th.id] = $th.cpu_s }
                    $threadLast[$th.id] = $th.cpu_s
                }
                $threadSamples++
            }

            if ($exited) { break }
            # Compensate for time spent collecting this tick, so the cadence stays near
            # IntervalMs instead of IntervalMs + collection cost.
            $workMs = 1000.0 * ($sw.Elapsed.TotalSeconds - $t)
            $sleepMs = $intervalMs - $workMs
            if ($sleepMs -gt 0.5) { [System.Threading.Thread]::Sleep([int][math]::Round($sleepMs)) }
        }
    } finally {
        $sw.Stop()
        if ($hiRes) { try { [CopperlineProbe]::timeEndPeriod(1) | Out-Null } catch { } }
        $sampler.Flush(); $sampler.Close(); $tWriter.Flush(); $tWriter.Close()
        try { $proc.WaitForExit(15000) | Out-Null } catch { }
        Start-Sleep -Milliseconds 250           # let the async drains flush
        Unregister-Event -SourceIdentifier $outEvt.Name -ErrorAction SilentlyContinue
        Unregister-Event -SourceIdentifier $errEvt.Name -ErrorAction SilentlyContinue
        $outWriter.Flush(); $outWriter.Close()
        $errWriter.Flush(); $errWriter.Close()

        # One final reading after exit, so peak/CPU are not truncated by the last tick.
        if ($proc.HasExited) {
            $final = Read-Counters -Proc $proc
            if ($null -ne $final.peak_rss_mb -and $final.peak_rss_mb -gt $lastPeak) { $lastPeak = $final.peak_rss_mb }
        }
    }

    $exitCode = $null
    try { $exitCode = $proc.ExitCode } catch { }

    $gapMean = $null; $gapP95 = $null; $gapMax = $null
    if ($gaps.Count -gt 0) {
        $gapMean = [math]::Round((($gaps | Measure-Object -Average).Average), 2)
        $sorted = @($gaps | Sort-Object)
        $gapP95 = [math]::Round($sorted[[math]::Min($sorted.Count - 1, [int]([math]::Floor(0.95 * $sorted.Count)))], 2)
        $gapMax = [math]::Round($sorted[-1], 2)
    }

    [pscustomobject]@{
        WallS        = [math]::Round($sw.Elapsed.TotalSeconds, 3)
        Exit         = $exitCode
        PeakRssMb    = $lastPeak
        Samples      = $sampleCount
        HiResTimer   = $hiRes
        CounterSource = if ($NativeOk) { "kernel32" } else { "getprocess" }
        GapMeanMs    = $gapMean
        GapP95Ms     = $gapP95
        GapMaxMs     = $gapMax
        StdoutPath   = $stdoutPath
        StderrPath   = $stderrPath
        SamplesPath  = $samplesPath
        ThreadsPath  = $threadsPath
        SampleSeries = $samples
        ThreadFirst  = $threadFirst
        ThreadLast   = $threadLast
        ThreadTicks  = $threadSamples
    }
}

# --------------------------------------------------------------------------
# Stage-timing extraction (the router's own clocks)
# --------------------------------------------------------------------------
function Read-StageEvents([string]$ErrPath) {
    $stages = $null; $cli = $null; $epochs = @()
    if (-not (Test-Path -LiteralPath $ErrPath)) { return [pscustomobject]@{ stages = $null; cli = $null; epochs = @() } }
    foreach ($line in [System.IO.File]::ReadLines($ErrPath)) {
        $s = $line.Trim()
        if (-not $s.StartsWith("{")) { continue }
        try { $o = $s | ConvertFrom-Json } catch { continue }
        switch ($o.event) {
            "stage_timings" { $stages = $o }
            "cli_timings" { $cli = $o }
            "epoch" { $epochs += $o }
        }
    }
    [pscustomobject]@{ stages = $stages; cli = $cli; epochs = $epochs }
}

function Get-StageTable($StageObj) {
    # Stage-timing keys fall into three classes and must NOT be summed together:
    #   wall    - sequential engine stages; their sum is the engine wall time.
    #   cpu_sum - accumulated per-worker-thread (atomic fetch_add), so with 8 threads
    #             the total can exceed the wall stage containing it. Never add to wall.
    #   counter - plain counts, not milliseconds at all (gb_calls, task_calls, ...).
    if ($null -eq $StageObj) { return @() }
    $wallKeys = @("escape_ms", "taskgen_ms", "batch_ms", "workers_ms", "arbiter_ms",
        "recovery_ms", "materialize_ms", "tuning_ms", "attribution_ms", "verify_ms",
        "optimizer_ms", "hash_ms")
    $cpuSumKeys = @("guide_ms", "graph_ms", "soft_ms", "astar_ms", "fill_ms",
        "gb_obstacles_ms", "gb_bases_ms", "gb_nodes_ms", "gb_edges_ms", "gb_via_ms",
        "gb_final_ms")

    $rows = @()
    foreach ($p in $StageObj.PSObject.Properties) {
        if ($p.Name -notlike "*_ms") { continue }   # drops event/gb_calls/task_calls/counts
        if (-not ($p.Value -is [double] -or $p.Value -is [int] -or $p.Value -is [long])) { continue }
        $cls = if ($wallKeys -contains $p.Name) { "wall" }
        elseif ($cpuSumKeys -contains $p.Name) { "cpu_sum" }
        else { "other" }
        $rows += [pscustomobject]@{
            name = $p.Name; ms = [double]$p.Value; cls = $cls
            share_pct = $null; share_of_wall_pct = $null
        }
    }
    $wallTotal = ($rows | Where-Object { $_.cls -eq "wall" } | Measure-Object -Property ms -Sum).Sum
    if ($null -eq $wallTotal) { $wallTotal = 0 }
    foreach ($cls in @("wall", "cpu_sum", "other")) {
        $group = @($rows | Where-Object { $_.cls -eq $cls })
        $groupTotal = ($group | Measure-Object -Property ms -Sum).Sum
        if ($null -eq $groupTotal) { $groupTotal = 0 }
        foreach ($r in $group) {
            if ($groupTotal -gt 0) { $r.share_pct = [math]::Round(100.0 * $r.ms / $groupTotal, 2) }
            if ($wallTotal -gt 0) { $r.share_of_wall_pct = [math]::Round(100.0 * $r.ms / $wallTotal, 2) }
        }
    }
    $rows | Sort-Object -Property ms -Descending
}

function Get-WallStageTotal($StageRows) {
    $w = @($StageRows | Where-Object { $_.cls -eq "wall" })
    if ($w.Count -eq 0) { return $null }
    ($w | Measure-Object -Property ms -Sum).Sum
}

# --------------------------------------------------------------------------
# Self test: sample a synthetic CPU burner (validates the sampling path only)
# --------------------------------------------------------------------------
if ($SelfTest) {
    $runDir = Join-Path $OutDir ("selftest-$stamp")
    New-Item -ItemType Directory -Force -Path $runDir | Out-Null
    $pwshExe = (Get-Command pwsh).Source
    $burn = '$t=[Diagnostics.Stopwatch]::StartNew(); $x=0; while($t.Elapsed.TotalSeconds -lt 3){ $x+=1 }; Write-Output "burned $x"'
    Write-Host "== self-test: sampling a 3 s synthetic CPU burner =="
    $res = Invoke-SampledRun -FilePath $pwshExe `
        -ArgList @("-NoProfile", "-NonInteractive", "-Command", $burn) -RunDir $runDir -Label "selftest"
    $summary = [ordered]@{
        schema        = "copperline/perf-sampler/1"
        kind          = "selftest"
        method        = "stage-level + sampled counters (no call stacks)"
        label         = "selftest"
        wall_s        = $res.WallS
        exit          = $res.Exit
        sample_count  = $res.Samples
        interval_ms   = $IntervalMs
        thread_sample_ms = $ThreadSampleMs
        hi_res_timer  = $res.HiResTimer
        counter_source = $res.CounterSource
        mean_interval_ms = $(if ($res.Samples -gt 1) { [math]::Round($res.WallS * 1000.0 / $res.Samples, 2) } else { $null })
        observed_gap_ms = [ordered]@{ mean = $res.GapMeanMs; p95 = $res.GapP95Ms; max = $res.GapMaxMs }
        peak_rss_mb   = $res.PeakRssMb
    }
    Write-Utf8 (Join-Path $runDir "summary.json") ($summary | ConvertTo-Json -Depth 6)
    Write-Host ("   samples={0}  wall={1}s  mean_interval={2}ms  gap_p95={3}ms  source={4}  hires={5}" -f `
            $res.Samples, $res.WallS, $summary.mean_interval_ms, $res.GapP95Ms, $res.CounterSource, $res.HiResTimer)
    Write-Host "   out: $runDir"
    if ($res.Samples -lt 3) { throw "self-test failed: only $($res.Samples) samples recorded" }
    Write-Host "   OK: sampling path works."
    return
}

# --------------------------------------------------------------------------
# Real run
# --------------------------------------------------------------------------
if ($Exe -eq "") { $Exe = Join-Path $root "build/router.exe" }
if (-not (Test-Path -LiteralPath $Exe)) { throw "router binary not found: $Exe" }

$boardPath = Resolve-Board $Board
$runDir = Join-Path $OutDir ("$Tag-$stamp")
New-Item -ItemType Directory -Force -Path $runDir | Out-Null
$label = "route"
$reportPath = Join-Path $runDir "$label.json"

$argList = @("route", $boardPath, "--json",
    "--threads", "$Threads", "--seed", "$Seed",
    "--timeout", "$TimeoutS", "--memory-budget-mb", "$MemoryMb",
    "--time-stages", "--report", $reportPath)
if (-not $KeepBoardEcho) { $argList += "--no-board-echo" }
if ($MaxEpochs -gt 0) { $argList += @("--max-epochs", "$MaxEpochs") }
if ($ExtraArgs.Count -gt 0) { $argList += $ExtraArgs }

Write-Host "== copperline perf sample =="
Write-Host "   board     : $boardPath"
Write-Host "   interval  : ${IntervalMs}ms"
Write-Host "   out       : $runDir"
Write-Host "   method    : stage-level timings (--time-stages) + sampled process counters"
Write-Host ""

$res = Invoke-SampledRun -FilePath $Exe -ArgList $argList -RunDir $runDir -Label $label
$ev = Read-StageEvents $res.StderrPath
$stageRows = Get-StageTable $ev.stages

# --------------------------------------------------------------------------
# Route report fields (never invent: missing -> $null)
# --------------------------------------------------------------------------
$rep = $null
if (Test-Path -LiteralPath $reportPath) {
    try { $rep = Get-Content -LiteralPath $reportPath -Raw | ConvertFrom-Json } catch { }
}

$stageSum = $null; $engineMs = $null
if ($stageRows.Count -gt 0) {
    # Wall stages only: their sum is the engine timeline. cpu_sum keys are added.
    $stageSum = Get-WallStageTotal $stageRows
    if ($stageSum -ne $null) { $stageSum = [math]::Round($stageSum, 3) }
    if ($null -ne $rep) { $engineMs = $rep.stats.time_ms }
}

# Which wall stage was running when the cpu_sum counters were accumulated? When the
# epoch loop never ran (workers_ms = 0) the graph builds happened during escape.
$cpuSumAttribution = "workers"
if ($stageRows.Count -gt 0) {
    $w = $stageRows | Where-Object { $_.name -eq "workers_ms" }
    if ($null -eq $w -or $w.ms -le 0) { $cpuSumAttribution = "escape" }
}

# Corpus group, so the unified report can rank boards the same way bench/run.ps1 does.
$group = $null
$corpusPath = Join-Path $root "bench/corpus.json"
if (Test-Path -LiteralPath $corpusPath) {
    try {
        $corpus = Get-Content -LiteralPath $corpusPath -Raw | ConvertFrom-Json
        $hit = $corpus.boards | Where-Object { $_.id -eq $Board } | Select-Object -First 1
        if ($null -ne $hit) { $group = $hit.group }
    } catch { }
}

# Per-thread CPU deltas: the "worker spread" view.
$threadRows = @()
foreach ($k in $res.ThreadLast.Keys) {
    $first = $res.ThreadFirst[$k]; $last = $res.ThreadLast[$k]
    $threadRows += [pscustomobject]@{
        thread_id = $k
        cpu_s     = [math]::Round($last, 4)
        cpu_delta_s = [math]::Round(($last - $first), 4)
    }
}
$threadRows = $threadRows | Sort-Object -Property cpu_delta_s -Descending
$workerCpu = ($threadRows | Measure-Object -Property cpu_delta_s -Sum).Sum

$meanInterval = $(if ($res.Samples -gt 1) { [math]::Round($res.WallS * 1000.0 / $res.Samples, 2) } else { $null })
$cpuTotal = $(if ($res.SampleSeries.Count -gt 0) { ($res.SampleSeries[-1]).cpu_s } else { $null })
$coresBusy = $(if ($null -ne $cpuTotal -and $res.WallS -gt 0) { [math]::Round($cpuTotal / $res.WallS, 2) } else { $null })

$summary = [ordered]@{
    schema          = "copperline/perf-sampler/1"
    kind            = "route-profile"
    id              = $Board
    board_id        = $Board
    board_path      = $boardPath
    group           = $group
    method          = "stage-level + sampled counters (no call stacks)"
    sampling        = [ordered]@{
        interval_ms          = $IntervalMs
        thread_interval_ms   = $ThreadSampleMs
        mean_interval_ms     = $meanInterval
        gaps_ms              = [ordered]@{ mean = $res.GapMeanMs; p95 = $res.GapP95Ms; max = $res.GapMaxMs }
        samples              = $res.Samples
        hi_res_timer         = $res.HiResTimer
        counter_source       = $res.CounterSource
        thread_ticks         = $res.ThreadTicks
    }
    wall_s          = $res.WallS
    peak_rss_mb     = $res.PeakRssMb
    cpu_s_total     = $cpuTotal
    cores_busy_avg  = $coresBusy
    exit            = $res.Exit
    # Route-report facts (null when the run produced no readable report).
    tasks_routed          = $(if ($null -ne $rep) { $rep.stats.tasks_routed } else { $null })
    tasks_total           = $(if ($null -ne $rep) { $rep.stats.tasks_total } else { $null })
    terminals_connected   = $(if ($null -ne $rep) { $rep.connected_terminals } else { $null })
    terminals_total       = $(if ($null -ne $rep) { $rep.total_terminals } else { $null })
    via_count             = $(if ($null -ne $rep) { $rep.stats.via_count } else { $null })
    length_mm             = $(if ($null -ne $rep) { $rep.stats.length_mm } else { $null })
    verifier_ok           = $(if ($null -ne $rep) { $rep.verifier_ok } else { $null })
    status                = $(if ($null -ne $rep) { $rep.status } else { $null })
    epochs                = $(if ($null -ne $rep) { $rep.stats.epochs } else { $null })
    engine_time_ms        = $engineMs
    # Wall stage sum only; cpu_sum keys are thread-summed and are NOT part of this.
    wall_stage_sum_ms     = $stageSum
    cpu_sum_attribution   = $cpuSumAttribution
    report                = $reportPath
    stage_timings         = $ev.stages
    cli_timings           = $ev.cli
    top_stages            = @($stageRows | Select-Object -First 14)
    threads_top           = @($threadRows | Select-Object -First 16)
}

Write-Utf8 (Join-Path $runDir "summary.json") ($summary | ConvertTo-Json -Depth 8)
if ($null -ne $ev.stages) { Write-Utf8 (Join-Path $runDir "stage_timings.json") ($ev.stages | ConvertTo-Json -Depth 4) }
if ($null -ne $ev.cli) { Write-Utf8 (Join-Path $runDir "cli_timings.json") ($ev.cli | ConvertTo-Json -Depth 4) }
if ($threadRows.Count -gt 0) {
    ($threadRows | ConvertTo-Csv) -join "`n" |
        ForEach-Object { Write-Utf8 (Join-Path $runDir "thread_summary.csv") $_ }
}

# --------------------------------------------------------------------------
# Console report
# --------------------------------------------------------------------------
Write-Host ""
Write-Host ("   wall={0}s  peak_rss={1}MB  exit={2}  samples={3} (mean {4}ms, p95 {5}ms)  cores_busy={6}" -f `
        $res.WallS, $res.PeakRssMb, $res.Exit, $res.Samples, $meanInterval, $res.GapP95Ms, $coresBusy)
if ($null -ne $rep) {
    Write-Host ("   status={0}  tasks={1}/{2}  terms={3}/{4}  epochs={5}  verifier_ok={6}" -f `
            $rep.status, $rep.stats.tasks_routed, $rep.stats.tasks_total,
            $rep.connected_terminals, $rep.total_terminals, $rep.stats.epochs, $rep.verifier_ok)
}
if ($stageRows.Count -gt 0) {
    Write-Host ""
    Write-Host "   stage-level budget (router's own --time-stages clocks):"
    $wallRows = @($stageRows | Where-Object { $_.cls -eq "wall" })
    $cpuRows = @($stageRows | Where-Object { $_.cls -eq "cpu_sum" })
    Write-Host "   -- sequential wall-clock stages (sum = engine timeline) --"
    $wallRows | ForEach-Object {
        Write-Host ("     {0,-18} {1,12:N1} ms  {2,6:N1}% of wall stages" -f $_.name, $_.ms, $_.share_pct)
    }
    Write-Host ("     {0,-18} {1,12:N1} ms" -f "(wall stages sum)", $stageSum)
    if ($cpuRows.Count -gt 0) {
        Write-Host ""
        Write-Host ("   -- thread-summed sub-phases (CPU-sum over workers; NOT wall time; " +
            "accumulated during '{0}') --" -f $cpuSumAttribution)
        $cpuRows | ForEach-Object {
            Write-Host ("     {0,-18} {1,12:N1} ms  {2,6:N1}% of CPU-sum, {3,6:N1}% of wall" -f `
                    $_.name, $_.ms, $_.share_pct, $_.share_of_wall_pct)
        }
    }
}
if ($threadRows.Count -gt 0) {
    Write-Host ""
    Write-Host ("   worker CPU spread (top 8 of {0} threads, delta over run):" -f $threadRows.Count)
    $threadRows | Select-Object -First 8 | ForEach-Object {
        $pct = $(if ($workerCpu -gt 0) { [math]::Round(100.0 * $_.cpu_delta_s / $workerCpu, 1) } else { $null })
        Write-Host ("     thread {0,-8} {1,9:N2} s  {2,5}%" -f $_.thread_id, $_.cpu_delta_s, $pct)
    }
}
Write-Host ""
Write-Host "   artifacts:"
Write-Host "     $runDir\summary.json"
Write-Host "     $runDir\samples.csv"
Write-Host "     $runDir\threads.csv"
if ($null -ne $ev.stages) { Write-Host "     $runDir\stage_timings.json" }
Write-Host ""
Write-Host "   NOTE: this is a stage-level + sampled-counter profile, not a call-stack"
Write-Host "         flamegraph. Per-function attribution requires ETW sampling, which"
Write-Host "         needs an elevated session and WPAExporter (see -Probe)."