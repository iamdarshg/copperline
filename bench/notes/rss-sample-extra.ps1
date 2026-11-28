# Sampled RSS harness for one short router run (read-only analysis, no rebuild).
# Usage: pwsh -File rss-sample.ps1 -Epochs 2 -Timeout 60 -Tag short
param(
  [int]$Epochs = 2,
  [int]$Timeout = 60,
  [string]$Tag = "short",
  [int]$Threads = 8,
  [int]$Budget = 400,
  [string]$Extra = ""
)
$ErrorActionPreference = "Continue"
$board = 'D:\CodeProjects\drone-arm\hardware\main\rev_b\main_rev_b.kicad_pcb'
$exe   = 'D:\CodeProjects\router\build\router.exe'
$out   = "D:\CodeProjects\router\bench\notes\run-$Tag"
New-Item -ItemType Directory -Force -Path $out | Out-Null

$args = @(
  'route', $board, '--json', '--no-board-echo',
  '--threads', "$Threads", '--seed', '42',
  '--timeout', "$Timeout", '--memory-budget-mb', "$Budget",
  '--max-epochs', "$Epochs", '--time-stages', '--progress',
  '--report', "$out\report.json"
)
if ($Extra -ne "") { $args += $Extra.Split(' ') }
$sw = [System.Diagnostics.Stopwatch]::StartNew()
$p = Start-Process -FilePath $exe -ArgumentList $args -PassThru -NoNewWindow `
      -RedirectStandardOutput "$out\stdout.txt" -RedirectStandardError "$out\stderr.txt"

$samples = New-Object System.Collections.Generic.List[object]
while (-not $p.HasExited) {
  $sw2 = $sw.Elapsed.TotalSeconds
  try {
    $proc = Get-Process -Id $p.Id -ErrorAction Stop
    $samples.Add([pscustomobject]@{
      t    = [math]::Round($sw2, 2)
      ws   = [math]::Round($proc.WorkingSet64 / 1MB, 1)
      priv = [math]::Round($proc.PrivateMemorySize64 / 1MB, 1)
    })
  } catch { }
  Start-Sleep -Milliseconds 200
}
$sw.Stop()
# final peak from the process object (authoritative peak working set)
$peak = $null
try { $peak = [math]::Round((Get-Process -Id $p.Id -ErrorAction SilentlyContinue).PeakWorkingSet64 / 1MB, 1) } catch {}

$samples | Export-Csv "$out\rss.csv" -NoTypeInformation
$max = ($samples | Measure-Object -Property ws -Maximum).Maximum
$maxp = ($samples | Measure-Object -Property priv -Maximum).Maximum
Write-Host "TAG=$Tag exit=$($p.ExitCode) wall_s=$([math]::Round($sw.Elapsed.TotalSeconds,1)) samples=$($samples.Count) peak_ws_sampled_mb=$max peak_priv_sampled_mb=$maxp"
