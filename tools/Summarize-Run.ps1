param([Parameter(Mandatory=$true)][string]$LogFile)
$ErrorActionPreference = 'Stop'
$path = (Resolve-Path -LiteralPath $LogFile).Path
$timeline = [Collections.Generic.List[string]]::new()
$columns = 'gateCmd near P N L R mm rgbL rgbR exits unknown red blue intake belt feeding rpm target ticks loopMs worstMs bedCmd bedEngaged pose tag turretDeg status fallback confirmed requested armed gate cmd rangeIn state pad key down color durationMs polls order note'.Split(' ')
$peakP = $peakN = $peakConfirmed = $peakUnknown = $peakRpmP = $peakRpmN = 0
$opens = $feeds = $passes = $presses = $samples = 0
$gate = $feed = $false
$end = 'No STOP record. Live, partial or legacy capture.'
$settings = ''
$lastMode = $lastNote = ''
$rows = foreach ($line in [IO.File]::ReadLines($path)) {
    if ($line -match '^(\d+) (.+)$') { $time = $Matches[1]; $body = $Matches[2] }
    elseif ($line -match '^\d\d-\d\d (\d\d:\d\d:\d\d\.\d+) .*?RoboRoar(?:\(\s*\d+\))?: (.+)$') {
        $time = $Matches[1]; $body = $Matches[2]
    } else { continue }
    $kind = ($body -split ' ',2)[0]
    $kv = @{}
    foreach ($pair in [regex]::Matches($body, '(?:^| )(\w+)=(\S+)')) { $kv[$pair.Groups[1].Value] = $pair.Groups[2].Value }
    if ($body -match ' note=(.*)$') { $kv['note'] = $Matches[1] }
    $samples++
    if ($body -match 'settings pct|^SETTINGS ') { $settings = $body }
    if ($kind -in 'STOP','LIMIT') { $end = $body }
    if ($kind -eq 'BUTTON' -and $kv.down -eq 'true') {
        $presses++
        $timeline.Add("$time  pad $($kv.pad) pressed $($kv.key)")
    }
    if ($kind -eq 'PASS') { $passes++ }
    if ($kind -in 'PASS','SCOOP','MARK','RESET','START','LIMIT','STOP') { $timeline.Add("$time  $body") }
    if ($kv.gateCmd) {
        if ($kind -ne $lastMode) { $timeline.Add("$time  $kind P=$($kv.P) N=$($kv.N)"); $lastMode = $kind }
        $open = $kv.gateCmd -eq 'open'
        if ($open -and !$gate) { $opens++; $gateStart = $time }
        if (!$open -and $gate) { $timeline.Add("$time  gate closed (opened at $gateStart)") }
        $gate = $open
        $feeding = $kv.feeding -eq 'true' -or $kind -match '(^|/)FEED$'
        if ($feeding -and !$feed) { $feeds++; $timeline.Add("$time  feed started") }
        $feed = $feeding
    }
    if ($kv.note -and $kv.note -ne $lastNote) { $lastNote = $kv.note; $timeline.Add("$time  $lastNote") }
    if ($kv.P -match '^\d+$') { $peakP = [Math]::Max($peakP,[int]$kv.P) }
    if ($kv.N -match '^\d+$') { $peakN = [Math]::Max($peakN,[int]$kv.N) }
    if ($kv.unknown -match '^\d+$') { $peakUnknown = [Math]::Max($peakUnknown,[int]$kv.unknown) }
    if ($kv.confirmed -match '^\d+$' -and [int]$kv.confirmed -gt $peakConfirmed) { $peakConfirmed = [int]$kv.confirmed }
    if ($kv.rpm -match '^(-?\d+)/(-?\d+)$') {
        $peakRpmP = [Math]::Max($peakRpmP,[int]$Matches[1])
        $peakRpmN = [Math]::Max($peakRpmN,[int]$Matches[2])
    }
    $row = [ordered]@{time=$time;event=$kind}
    foreach ($key in $columns) { $row[$key] = $kv[$key] }
    [pscustomobject]$row
}
if (!$samples) { Write-Warning "No complete RoboRoar records in $path"; return }
$rows | Export-Csv -NoTypeInformation -Encoding UTF8 -LiteralPath "$path.csv"
$summary = @(
    "$path"
    "$samples records | $end"
    "Peak counts P=$peakP N=$peakN unknown=$peakUnknown bedConfirmed=$peakConfirmed"
    "Peak forward RPM P=$peakRpmP N=$peakRpmN"
    "Buttons=$presses passes=$passes gate opens=$opens feed starts=$feeds"
    "Last settings $settings"
    "Zero means no positive value observed. Feed commands do not prove a shot."
)
($summary + $timeline.ToArray()) | Set-Content -LiteralPath "$path.summary.txt" -Encoding UTF8
$summary
$timeline | Select-Object -Last 8
