# Pull all sessions without changing the Hub. With -Csv, summarize an existing file offline.
param([string]$Serial, [string]$Csv, [string]$Destination = "$PSScriptRoot\..\..\Robot Hardware\ShotRoute")
$ErrorActionPreference = 'Stop'
if (!$Csv) {
    $adb = "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe"
    if (!(Test-Path -LiteralPath $adb)) { $adb = (Get-Command adb.exe).Source }
    $device = @()
    if ($Serial) { $device = @('-s',$Serial) }
    $out = New-Item -Path $Destination -ItemType Directory -Force
    & $adb @device pull '/sdcard/FIRST/ShotRoute/.' $out.FullName
    if ($LASTEXITCODE) {throw 'Could not pull sessions. Check adb devices and the Shot Route CSV path.'}
    $trace = Get-ChildItem -LiteralPath $out.FullName -Filter 'RR-*-ShotRoute_*.log' | Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if ($trace) {
        Write-Output "Latest intake, button and shot decisions $($trace.FullName)"
        $summary = Get-Content -LiteralPath $trace.FullName | Where-Object {$_ -match '^\d+ (SESSION |BUTTON |TRIAL |INDEX autoGate=)'}
        $summary | Select-Object -Last 25
    }
    $latest = Get-ChildItem -LiteralPath $out.FullName -Filter 'Route-*.csv' | Where-Object { $_.BaseName -match '^Route-\d+$' } | Sort-Object { [long]$_.BaseName.Substring(6) } -Descending | Select-Object -First 1
    $check = Get-ChildItem -LiteralPath $out.FullName -Filter 'Check-*.csv' | Where-Object { $_.BaseName -match '^Check-\d+$' } | Sort-Object { [long]$_.BaseName.Substring(6) } -Descending | Select-Object -First 1
    if ($check) {
        Write-Output "Latest stationary D-pad test $($check.FullName) (last reading per tap)"
        Import-Csv -LiteralPath $check.FullName | Group-Object step | ForEach-Object { $_.Group[-1] } |
            Format-Table step,elapsed_ms,cmd_cw_deg,encoder_cw_deg,error_deg,raw_ticks,servo,aligned -AutoSize
        if (!$latest) {return}
    }
    if (!$latest -and $trace) {return}
    if (!$latest) {throw 'No sessions found'}
    $Csv = $latest.FullName
}
Write-Output "Session $Csv"
$rows = @(Import-Csv -LiteralPath $Csv)
if ($rows.Count -and $rows[0].PSObject.Properties['cmd_cw_deg']) {
    $rows | Format-Table step,elapsed_ms,cmd_cw_deg,encoder_cw_deg,error_deg,raw_ticks,servo,aligned -AutoSize
    return
}
if ($rows.Count -and $rows[0].PSObject.Properties['frame_dir']) {
    $root = Split-Path -Parent (Resolve-Path -LiteralPath $Csv).Path
    $report = [IO.Path]::ChangeExtension((Resolve-Path -LiteralPath $Csv).Path, '.html')
    $page = [Text.StringBuilder]::new()
    [void]$page.AppendLine(@'
<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>BIOBUZZ | Shot review</title><style>
body{font:16px/1.5 Arial,sans-serif;color:#12243a;background:#eff3f6;max-width:1260px;margin:28px auto;padding:0 18px}
article{background:white;border-radius:14px;margin:20px 0;padding:20px}
h1,h2{margin:0 0 8px}p{color:#415267;margin:0 0 12px}section{display:flex;gap:10px;overflow:auto}
a{flex:0 0 290px;text-decoration:none;font-weight:bold;color:#135d57}img{width:100%;display:block;border-radius:8px}
</style><h1>Shot review</h1><p>Hub receipt time relative to feed start. Negative times show aim before feed. Scroll each strip sideways and select a frame for full size. Turret positive is clockwise.</p>
'@)
    foreach ($trial in $rows) {
        $title = "#$($trial.attempt) | $($trial.result) | $($trial.ball) | $($trial.alliance) $($trial.side) | stop $($trial.station)"
        $details = "Center ($($trial.x), $($trial.y)) at $($trial.heading) deg | turret $($trial.turret) deg, measured $($trial.turret_meas), error $($trial.turret_error) | hood $($trial.hood) deg | target $($trial.rpm) RPM, feed $($trial.rpm_feed) RPM | $($trial.volts_feed) V"
        if ($trial.preload_count -in '1','4') {
            $title += " | manual preload x$($trial.preload_count)"
            if ($trial.volley_hits -match '^[0-4]$') { $title += " | $($trial.volley_hits) scored" }
        }
        if ($trial.aim_mode) {
            $details += " | $($trial.aim_mode) | model hood $($trial.model_hood), turret $($trial.model_turret) deg | changes $($trial.hood_delta), $($trial.turret_delta) deg"
        }
        if ($trial.model_rpm) {
            $details += " | model RPM $($trial.model_rpm), change $($trial.rpm_delta) RPM"
        }
        if ($trial.ll_age_ms) {
            $details += " | Limelight age $($trial.ll_age_ms) ms, capture + targeting $($trial.ll_latency_ms) ms | ID/tx/ty (deg) $($trial.ll_tags)"
        }
        [void]$page.AppendLine("<article><h2>$([Net.WebUtility]::HtmlEncode($title))</h2><p>$([Net.WebUtility]::HtmlEncode($details))</p><section>")
        $images = @()
        $relative = $trial.frame_dir
        $legacy = "Route-$($trial.session)/shot-$($trial.attempt)"
        $byBall = "Route-$($trial.session)/$($trial.ball)/shot-$($trial.attempt)"
        if ($relative -cmatch '^Route-[0-9]+/((POLLEN|NECTAR)/)?shot-[0-9]+$' -and
                ($relative -ceq $legacy -or $relative -ceq $byBall)) {
            $dir = Join-Path $root $relative
            if (Test-Path -LiteralPath $dir -PathType Container) {
                $images = @(Get-ChildItem -LiteralPath $dir -File | Where-Object { $_.Name -cmatch '^feed_-?[0-9]+ms\.jpg$' } |
                    Sort-Object { [long]($_.BaseName -replace '^feed_|ms$','') })
            }
        }
        if (!$images.Count) { [void]$page.AppendLine('<p>No frames saved for this attempt.</p>') }
        foreach ($pic in $images) {
            $src = "$relative/$($pic.Name)"
            $delta = $pic.BaseName -replace '^feed_|ms$',''
            [void]$page.AppendLine("<a href='$src'><img loading='lazy' alt='Frame $delta ms' src='$src'>$delta ms</a>")
        }
        [void]$page.AppendLine('</section></article>')
    }
    [void]$page.AppendLine('</html>')
    [IO.File]::WriteAllText($report, $page.ToString(), [Text.UTF8Encoding]::new($false))
    Write-Output "Review $report"
}
$valid = @($rows | Where-Object { $_.result -in 'HIT','MISS','HIGH','LOW','LEFT','RIGHT' })
$volleys = @($rows | Where-Object { $_.result -eq 'VOLLEY' -and $_.preload_count -eq '4' -and $_.volley_hits -match '^[0-4]$' })
Write-Output "$($valid.Count) graded singles and $($volleys.Count) graded volleys in $($rows.Count) attempts. Excluded pending, no feed, aborted and failed trials."
if ($volleys.Count) {
    $volleys | Select-Object attempt,station,ball,rpm,rpm_feed,rpm_min,volley_hits | Format-Table -AutoSize
}
$valid | Group-Object alliance,side,station,ball | ForEach-Object {
    $results = @($_.Group | ForEach-Object { $_.result })
    $summary = [ordered]@{Group=$_.Name; Graded=$_.Count}
    foreach ($label in 'HIT','MISS','HIGH','LOW','LEFT','RIGHT') {
        $summary[$label] = @($results | Where-Object { $_ -eq $label }).Count
    }
    [pscustomobject]$summary
} | Format-Table -AutoSize
if ($valid.Count -and $valid[0].PSObject.Properties['turret_error']) {
    Write-Output 'Measured minus commanded angle at feed (degrees). Approach is the last direction of turret travel.'
    $culture = [Globalization.CultureInfo]::InvariantCulture
    $observed = foreach ($trial in $valid) {
        if (!$trial.turret_error -or $trial.turret_error -eq 'NaN') {continue}
        $angle = [double]::Parse($trial.turret, $culture)
        [pscustomobject]@{
            Ball = $trial.ball
            Nearest15 = 15 * [Math]::Round($angle / 15)
            Approach = if ($trial.lash_dir -eq '1') {'increasing'} else {'decreasing'}
            ErrorDeg = [double]::Parse($trial.turret_error, $culture)
            Result = $trial.result
        }
    }
    $observed | Group-Object Ball,Nearest15,Approach | ForEach-Object {
        [pscustomobject]@{
            'Ball, angle, approach' = $_.Name
            Graded = $_.Count
            MeanErrorDeg = [Math]::Round(($_.Group | Measure-Object ErrorDeg -Average).Average,2)
            Hits = @($_.Group | Where-Object { $_.Result -eq 'HIT' }).Count
            Left = @($_.Group | Where-Object { $_.Result -eq 'LEFT' }).Count
            Right = @($_.Group | Where-Object { $_.Result -eq 'RIGHT' }).Count
        }
    } | Format-Table -AutoSize
}
