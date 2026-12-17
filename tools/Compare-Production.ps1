# Compare two completed Measure-Production runs. Nearest-rank percentiles.
param([Parameter(Mandatory)][string]$Baseline, [Parameter(Mandatory)][string]$Candidate)
$ErrorActionPreference = 'Stop'

function Read-ProductionSamples([string]$Folder) {
    foreach ($d in 'Distance','Time') {
        foreach ($file in Get-ChildItem "$Folder/$d-*.csv" | Sort-Object Name) {
            foreach ($row in Import-Csv $file) {
                if ($row.status -ne 'Complete' -or [int]$row.failed_queries) { throw "Incomplete $file" }
                $mode = if ($file.Name -like '*-first-*') { 'first' } else { $row.mode }
                $label = "$d-$mode"
                if ($mode -in 'warm','cold') { $label += "-$($row.window_start_m)" }
                [pscustomobject]@{
                    Label = $label
                    Key = "$($file.Name)/$($row.iteration)/$($row.window_start_m)/$($row.accepted_start_m)/$($row.accepted_end_m)/$($row.reused_m)/$($row.work)"
                    Ms = [double]$row.consumer_ms
                    Bytes = [long]$row.allocated_B
                }
            }
        }
    }
    foreach ($row in Import-Csv "$Folder/scale.csv") {
        [pscustomobject]@{
            Label = if ($row.run -eq '0') { "$($row.fixture)-initial" } else { $row.fixture }
            Key = "$($row.fixture)/$($row.run)/$($row.events)/$($row.placements)/$($row.wheels)/$($row.error)"
            Ms = [double]$row.ms
            Bytes = [long]$row.bytes
        }
    }
    foreach ($row in (Get-Content "$Folder/kinematics.csv" | Where-Object { !($_.StartsWith('#')) } | ConvertFrom-Csv)) {
        [pscustomobject]@{
            Label = if ($row.run -eq '0') { "$($row.fixture)-initial" } else { $row.fixture }
            Key = "$($row.fixture)/$($row.items)/$($row.run)/$($row.work)/$($row.maximum_error)/$($row.simulated_seconds)"
            Ms = [double]$row.ms
            Bytes = [long]$row.allocated_bytes
        }
    }
}
$before = @(Read-ProductionSamples $Baseline)
$after = @(Read-ProductionSamples $Candidate)
if ($before.Count -eq 0 -or $before.Count -ne $after.Count) { throw 'Missing or unequal sample counts' }
for ($i = 0; $i -lt $before.Count; $i++) {
    if ($before[$i].Key -cne $after[$i].Key -or $before[$i].Label -cne $after[$i].Label) {
        throw "Coverage, work or observed error changed at $($before[$i].Key) vs $($after[$i].Key)"
    }
}
foreach ($side in 'before','after') {
    $rows = if ($side -eq 'before') { $before } else { $after }
    foreach ($g in $rows | Group-Object Label) {
        $times = @($g.Group.Ms | Sort-Object)
        $bytes = @($g.Group.Bytes | Sort-Object)
        $n = $times.Count
        [pscustomobject]@{
            Side = $side
            Fixture = $g.Name
            N = $n
            P50 = $times[[Math]::Ceiling(0.50*$n)-1]
            P95 = $times[[Math]::Ceiling(0.95*$n)-1]
            P99 = $times[[Math]::Ceiling(0.99*$n)-1]
            BytesP50 = $bytes[[Math]::Ceiling(0.50*$n)-1]
            Over50ms = @($times | Where-Object { $_ -gt 50 }).Count
        }
    }
}
