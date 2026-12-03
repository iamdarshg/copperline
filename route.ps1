<#
.SYNOPSIS
  Route one KiCad board with copperline, without taking over the desktop.

.DESCRIPTION
  Two things matter for run quality, and neither is obvious from --help:

  * THREADS. Worker count is derived from --memory-budget-mb, not from the
    machine (see include/router/parallel.h). At 400 MB the budget affords 3
    workers. Asking for more threads than the budget affords does nothing;
    asking for fewer than it affords throws away quality, because an epoch
    that cannot run its candidates in parallel makes fewer accepted moves in
    the same wall clock. Measured on the SDR board, 400 MB, 600 s:
        4 threads -> 861 / 1728 connected
        8 threads -> 1626 / 1728 connected
  * PRIORITY. The router saturates every core it is given. This script drops
    it to BelowNormal so the desktop stays responsive; throughput cost is
    small and the alternative is an unusable machine.

  Peak RSS is ~130 + 88 * workers MB, so 8 threads / 400 MB stays near 830 MB.
  Use -MemoryMb to cap it lower at the cost of workers.

.EXAMPLE
  .\route.ps1 -Board D:\CodeProjects\drone-arm\hardware\main\rev_b\main_rev_b.kicad_pcb

.EXAMPLE
  .\route.ps1 -Board .\board.kicad_pcb -Threads 4 -Timeout 900
#>
param(
  [Parameter(Mandatory=$true)][string]$Board,
  [string]$Output = "",
  [int]$Threads = 8,
  [int]$MemoryMb = 400,
  [int]$Timeout = 600,
  [int]$Seed = 42,
  [string]$Report = ""
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$exe  = Join-Path $root "build\router.exe"
if (-not (Test-Path -LiteralPath $exe)) { throw "router.exe not built; run: cmake --build build" }
if (-not (Test-Path -LiteralPath $Board)) { throw "board not found: $Board" }

$boardPath = (Resolve-Path -LiteralPath $Board).Path
if (-not $Output) {
  $Output = [IO.Path]::Combine([IO.Path]::GetDirectoryName($boardPath),
                               [IO.Path]::GetFileNameWithoutExtension($boardPath) + ".routed.kicad_pcb")
}
if (-not $Report) { $Report = [IO.Path]::ChangeExtension($Output, ".report.json") }

Write-Host ("routing  {0}" -f $boardPath)
Write-Host ("output   {0}" -f $Output)
Write-Host ("threads {0}  memory {1} MB  timeout {2} s  seed {3}" -f $Threads, $MemoryMb, $Timeout, $Seed)

$cliArgs = @("route", $boardPath, "--json", "--no-board-echo",
             "--threads", "$Threads", "--seed", "$Seed", "--timeout", "$Timeout",
             "--memory-budget-mb", "$MemoryMb", "--time-stages",
             "--report", $Report, "--output", $Output)

# Issue #61: Start-Process -ArgumentList joins the array into ONE command-line
# string, so a path containing a space ("C:\Users\Example User\board.kicad_pcb")
# is split into several arguments by the child's parser. Quoting every path by
# hand is easy to get wrong (embedded quotes, trailing backslashes), so drive the
# child through ProcessStartInfo.ArgumentList where the runtime has it: that API
# passes an argv vector and does the Windows quoting itself. Windows PowerShell
# 5.1 lacks ArgumentList, so fall back to an explicit, tested quoter.
$stdoutPath = [IO.Path]::ChangeExtension($Output, ".stdout.txt")
$stderrPath = [IO.Path]::ChangeExtension($Output, ".stderr.txt")

$psi = New-Object System.Diagnostics.ProcessStartInfo
$psi.FileName = $exe
$psi.UseShellExecute = $false
$psi.RedirectStandardOutput = $true
$psi.RedirectStandardError = $true
$psi.CreateNoWindow = $true

$hasArgumentList = $null -ne $psi.PSObject.Properties['ArgumentList']
if ($hasArgumentList) {
  foreach ($a in $cliArgs) { $psi.ArgumentList.Add([string]$a) }
} else {
  # Windows command-line quoting rules (the ones CommandLineToArgvW implements):
  # wrap in double quotes and backslash-escape any backslash that precedes a
  # quote, plus the quotes themselves.
  $quoted = foreach ($a in $cliArgs) {
    $s = [string]$a
    if ($s -notmatch '[\s"]') { $s; continue }
    $sb = New-Object System.Text.StringBuilder
    [void]$sb.Append('"')
    $slashes = 0
    foreach ($ch in $s.ToCharArray()) {
      if ($ch -eq '\') { $slashes++; continue }
      if ($ch -eq '"') {
        [void]$sb.Append('\' * (2 * $slashes + 1)).Append('"')
        $slashes = 0
        continue
      }
      if ($slashes -gt 0) { [void]$sb.Append('\' * $slashes); $slashes = 0 }
      [void]$sb.Append($ch)
    }
    if ($slashes -gt 0) { [void]$sb.Append('\' * (2 * $slashes)) }
    [void]$sb.Append('"')
    $sb.ToString()
  }
  $psi.Arguments = ($quoted -join ' ')
}

$p = [System.Diagnostics.Process]::Start($psi)
try { $p.PriorityClass = "BelowNormal" } catch { Write-Warning "could not lower priority: $_" }
$pumpOut = $p.StandardOutput.ReadToEndAsync()
$pumpErr = $p.StandardError.ReadToEndAsync()

$peak = 0
while (-not $p.HasExited) {
  try { $p.Refresh(); if ($p.WorkingSet64 -gt $peak) { $peak = $p.WorkingSet64 } } catch {}
  Start-Sleep -Milliseconds 500
}
$p.WaitForExit()
[void]$pumpOut.Wait([TimeSpan]::FromSeconds(30))
[void]$pumpErr.Wait([TimeSpan]::FromSeconds(30))
[IO.File]::WriteAllText($stdoutPath, $pumpOut.Result)
[IO.File]::WriteAllText($stderrPath, $pumpErr.Result)

$peakMb = [math]::Round($peak / 1MB, 1)
if (Test-Path -LiteralPath $Report) {
  $j = Get-Content -LiteralPath $Report -Raw | ConvertFrom-Json
  $unconn = @($j.verification.unconnected).Count
  Write-Host ""
  Write-Host ("status    {0}" -f $j.status)
  Write-Host ("connected {0} / {1}" -f $j.connected_terminals, $j.total_terminals)
  Write-Host ("unconnected {0}   clearance violations {1}   legal {2}" -f $unconn,
              @($j.verification.violations).Count, $j.verifier_legal)
  Write-Host ("peak RAM  {0} MB   exit {1}" -f $peakMb, $p.ExitCode)
  Write-Host ""
  Write-Host "NOTE: in the report verifier_ok means the IN-MEMORY board is clean." 
  Write-Host "      Always re-check the written file:  kicad-cli pcb drc `"$Output`""
} else {
  Write-Warning ("no report written (exit {0}); stderr: {1}" -f $p.ExitCode,
                 ([IO.Path]::ChangeExtension($Output, ".stderr.txt")))
}
exit $p.ExitCode
