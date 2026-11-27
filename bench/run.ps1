# Copperline corpus harness.
#
# Runs the router on every board in corpus.json and records a comparable row:
# wall seconds, peak RSS (MB), tasks routed / total, terminals connected / total,
# verifier ok, and the report path. Deterministic rows; one JSON file per run.
#
#   pwsh bench/run.ps1                 # all boards, 400MB, 600s each
#   pwsh bench/run.ps1 -Only esc       # one board by id
#   pwsh bench/run.ps1 -Epochs 60 -TimeoutS 600
#
param(
    [string]$Only = "",
    [int]$Epochs = 0,
    [double]$TimeoutS = 600,
    [int]$Threads = 8,
    [int]$MemoryMb = 400,
    [string]$Tag = "run",
    [string]$Exe = "build/router.exe"
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$bench = Join-Path $root "bench"
$outDir = Join-Path $bench "out"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

$corpus = Get-Content -LiteralPath (Join-Path $bench "corpus.json") -Raw | ConvertFrom-Json
$stamp = Get-Date -Format "yyyyMMdd-HHmmss"
$runDir = Join-Path $outDir "$Tag-$stamp"
New-Item -ItemType Directory -Force -Path $runDir | Out-Null

$rows = @()
foreach ($b in $corpus.boards) {
    if ($Only -ne "" -and $b.id -ne $Only) { continue }
    if (-not (Test-Path -LiteralPath $b.path)) {
        Write-Warning "missing board $($b.id): $($b.path)"
        continue
    }
    $rep = Join-Path $runDir "$($b.id).json"
    $err = Join-Path $runDir "$($b.id).err"
    $args = @("route", $b.path, "--json", "--no-board-echo",
              "--threads", $Threads, "--seed", 42,
              "--timeout", $TimeoutS, "--memory-budget-mb", $MemoryMb,
              "--report", $rep)
    if ($Epochs -gt 0) { $args += @("--max-epochs", $Epochs) }

    Write-Host "== $($b.id) =="
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $p = Start-Process -FilePath (Join-Path $root $Exe) -ArgumentList $args `
        -RedirectStandardOutput (Join-Path $runDir "$($b.id).stdout") `
        -RedirectStandardError $err -PassThru -NoNewWindow
    $peak = 0
    while (-not $p.HasExited) {
        Start-Sleep -Milliseconds 200
        try { $p.Refresh(); if ($p.WorkingSet64 -gt $peak) { $peak = $p.WorkingSet64 } } catch {}
    }
    $sw.Stop()
    $exit = $p.ExitCode
    $row = [ordered]@{
        id = $b.id
        group = $b.group
        wall_s = [math]::Round($sw.Elapsed.TotalSeconds, 1)
        peak_rss_mb = [math]::Round($peak / 1MB, 0)
        exit = $exit
        tasks_routed = $null; tasks_total = $null
        terminals_connected = $null; terminals_total = $null
        via_count = $null; length_mm = $null
        verifier_ok = $null; status = $null; epochs = $null
        report = $rep
    }
    if (Test-Path -LiteralPath $rep) {
        try {
            $j = Get-Content -LiteralPath $rep -Raw | ConvertFrom-Json
            $row.tasks_routed = $j.stats.tasks_routed
            $row.tasks_total = $j.stats.tasks_total
            $row.terminals_connected = $j.connected_terminals
            $row.terminals_total = $j.total_terminals
            $row.via_count = $j.stats.via_count
            $row.length_mm = $j.stats.length_mm
            $row.verifier_ok = $j.verifier_ok
            $row.status = $j.status
            $row.epochs = $j.stats.epochs
        } catch { Write-Warning "unreadable report for $($b.id)" }
    }
    $rows += [pscustomobject]$row
    Write-Host ("   {0}s  {1}MB  exit={2}  tasks={3}/{4}  terms={5}/{6}  ok={7}" -f `
        $row.wall_s, $row.peak_rss_mb, $row.exit, $row.tasks_routed, $row.tasks_total,
        $row.terminals_connected, $row.terminals_total, $row.verifier_ok)
}

$summary = Join-Path $runDir "summary.json"
$rows | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath $summary
Write-Host ""
$rows | Format-Table id, group, wall_s, peak_rss_mb, exit, tasks_routed, tasks_total,
    terminals_connected, terminals_total, verifier_ok -AutoSize | Out-String -Width 200 | Write-Host
Write-Host "summary: $summary"