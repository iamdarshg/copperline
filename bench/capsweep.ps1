$ErrorActionPreference = 'Stop'
Set-Location D:\CodeProjects\router
$board = 'D:\CodeProjects\drone-arm\hardware\main\rev_b\main_rev_b.kicad_pcb'
$out = 'bench\out\capsweep'
New-Item -ItemType Directory -Force -Path $out | Out-Null

$variants = @(
    @{ name = 'cap512_k24'; cfg = 'bench\cfg_cap512_k24.json' },
    @{ name = 'cap256_k12'; cfg = 'bench\cfg_cap256_k12.json' }
)

foreach ($v in $variants) {
    $j = Join-Path $out "$($v.name).json"
    $e = Join-Path $out "$($v.name).err"
    Write-Host "=== $($v.name) ==="
    $sw = [Diagnostics.Stopwatch]::StartNew()
    & .\build\router.exe route $board --json --threads 8 --seed 42 --max-epochs 60 `
        --timeout 420 --time-stages --memory-budget-mb 400 --config $($v.cfg) 1> $j 2> $e
    $sw.Stop()
    $code = $LASTEXITCODE
    $r = Get-Content $j -Raw | ConvertFrom-Json
    $st = (Select-String -Path $e -Pattern 'stage_timings' | Select-Object -First 1).Line
    $gb = if ($st -match '"gb_calls":(\d+)') { $matches[1] } else { '?' }
    $ed = if ($st -match '"gb_edges_total":(\d+)') { $matches[1] } else { '?' }
    $em = if ($st -match '"gb_edges_ms":([\d.]+)') { $matches[1] } else { '?' }
    $wk = if ($st -match '"workers_ms":([\d.]+)') { $matches[1] } else { '?' }
    Write-Host ("  wall={0:N1}s exit={1} tasks={2}/{3} terms={4}/{5} epochs={6}" -f `
        $sw.Elapsed.TotalSeconds, $code, $r.stats.tasks_routed, $r.stats.tasks_total, `
        $r.connected_terminals, $r.total_terminals, $r.stats.epochs)
    Write-Host "  gb_calls=$gb gb_edges=$ed gb_edges_ms=$em workers_ms=$wk"
}
Write-Host 'DONE'