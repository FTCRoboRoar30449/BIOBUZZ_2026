param(
    [string]$Serial='7c39aa9f19f0a212',
    [ValidatePattern('^Red-\d+$')][string]$Session,
    [string]$LocalSession
)
$ErrorActionPreference='Stop'
if($LocalSession){
    $dir=(Resolve-Path -LiteralPath $LocalSession).Path
} else {
    $adb=Join-Path $env:LOCALAPPDATA 'Android\Sdk\platform-tools\adb.exe'
    $root='/sdcard/FIRST/ShotPractice'
    if(!$Session){
        $Session=(& $adb -s $Serial shell ls $root |ForEach-Object {$_.Trim()} |
           Where-Object {$_ -match '^Red-\d+$'} |Sort-Object -Descending|Select-Object -First 1)
        if(!$Session){throw 'No practice session found on the Hub'}
    }
    $dir=Join-Path $PSScriptRoot "..\..\Robot Hardware\ShotRoute\Practice\$Session"
    $null=New-Item -ItemType Directory -Path $dir -Force
    foreach($name in 'results.csv','samples.csv'){
        $temp=Join-Path $dir "$name.partial"
        & $adb -s $Serial pull "$root/$Session/$name" $temp
        if($LASTEXITCODE){throw "Download failed for $name"}
        Move-Item -LiteralPath $temp -Destination (Join-Path $dir $name) -Force
    }
}
$latest=@{}
foreach($row in (Import-Csv -LiteralPath (Join-Path $dir 'results.csv'))){
    if($row.attempt -notmatch '^\d+$' -or $row.lane -notin 'POLLEN','NECTAR' -or
       $row.status -notin 'CONFIRMED','PENDING' -or $null -eq $row.dual_fed){throw 'Incomplete result. Pull again after STOP.'}
    $latest["$($row.attempt)-$($row.lane)"]=$row
}
if(!$latest.Count){ Write-Output "No completed attempts in $dir";return }
$latest.Values|Sort-Object {[int]$_.attempt},lane|Export-Csv (Join-Path $dir 'latest.csv') -NoTypeInformation -Encoding UTF8
foreach($ball in 'POLLEN','NECTAR'){
    $lane=@($latest.Values | Where-Object lane -eq $ball)
    $confirmed=@($lane|Where-Object status -eq 'CONFIRMED')
    $shots=[int]($confirmed|Measure-Object -Property launched -Sum).Sum
    $hits=[int]($confirmed|Measure-Object -Property scored -Sum).Sum
    [pscustomobject]@{lane=$ball;confirmed=$confirmed.Count;pending=$lane.Count-$confirmed.Count;
        launched=$shots;scored=$hits;percent=if($shots){[math]::Round(100*$hits/$shots,1)}}
}
Write-Host "Practice CSVs in $dir"
