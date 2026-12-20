param(
    [ValidateSet('Status','Read','Follow','Build','Deploy','Logs','Pull','Summary')]
    [string]$Action = 'Status',
    [string]$Apk,
    [string]$Serial = $env:ROBOROAR_HUB_SERIAL,
    [string]$Adb = "$env:USERPROFILE\AppData\Local\Android\Sdk\platform-tools\adb.exe",
    [string]$LogFile,
    [ValidateRange(1,24)][int]$Count = 1,
    [string]$OutputDir = "$PSScriptRoot\hub-logs"
)
$ErrorActionPreference = 'Stop'
if ($Action -eq 'Summary') {
    if (!$LogFile) { throw 'Supply -LogFile with the path of a saved log.' }
    & "$PSScriptRoot\tools\Summarize-Run.ps1" -LogFile $LogFile
    return
}
$package = 'com.qualcomm.ftcrobotcontroller'
if ($Action -eq 'Build') {
    Push-Location $PSScriptRoot
    try {
        if (!(Test-Path 'libs/ftc.debug.keystore')) { throw 'Restore the team debug key locally before building.' }
        if (!$env:JAVA_HOME) { $env:JAVA_HOME = "$env:ProgramFiles\Android\Android Studio\jbr" }
        & .\gradlew.bat :TeamCode:assembleDebug
        if ($LASTEXITCODE) { throw 'Build failed. No install attempted.' }
        Get-ChildItem TeamCode/build/outputs/apk/debug/*.apk | Get-FileHash
    } finally { Pop-Location }
    return
}

# Use Android Studio's existing ADB server. Only accept a single physical USB device.
$server = @('-H','127.0.0.1','-P','5037')
$usb = & $Adb @server -d get-serialno
if ($LASTEXITCODE -or !$usb -or $usb -eq 'unknown') { throw 'No unique authorized USB device.' }
if ($Serial -and $Serial -ne $usb) { throw 'Unexpected USB serial.' }
$target = $server + @('-s', $usb)
function Invoke-HubAdb {
    & $Adb @target @args
    if ($LASTEXITCODE) { throw "ADB failed ($LASTEXITCODE)." }
}
$model = Invoke-HubAdb shell getprop ro.product.model
$product = Invoke-HubAdb shell getprop ro.product.name
if ($model -ne 'Control Hub v1.0' -or $product -ne 'ch_v1_box') { throw "Unexpected USB device: $model" }

function Get-HubState {
    $processId = Invoke-HubAdb shell pidof $package
    if ($processId -notmatch '^\d+$') { throw 'Cannot identify the running Robot Controller.' }
    $event = Invoke-HubAdb logcat -d -v time RobotCore:I '*:S' |
        Where-Object { $_ -match "RobotCore\(\s*$processId\):" -and
            $_ -match 'Attempting to switch to OpMode|START - OPMODE|STOP - OPMODE' } |
        Select-Object -Last 1
    if (!$event) { return 'Unknown state' }
    return $event
}
function Assert-HubIdle {
    $event = Get-HubState
    if ($event -notmatch 'STOP - OPMODE|Attempting to switch to OpMode \$Stop\$Robot\$\s*$') {
        throw "Install blocked. Last event: $event"
    }
}
switch ($Action) {
    { $_ -in 'Logs','Pull' } {
        $folder = '/sdcard/FIRST/RoboRoarLogs'
        $names = @(Invoke-HubAdb shell "if [ -d $folder ]; then ls -1t $folder; fi" |
            Where-Object { $_ -cmatch '^RR-[0-9]+-[A-Za-z0-9_]+-[0-9]+[.]log$' })
        if ($Action -eq 'Logs') {
            if ($names.Count) { $names } else { 'No saved runs yet. Pull can capture the live buffer.' }
            break
        }
        if ($LogFile) {
            if ($LogFile -cnotin $names) { throw 'Select an exact filename from Hub.ps1 Logs.' }
            $names = @($LogFile)
        }
        $dest = Join-Path $OutputDir (Get-Date -Format 'yyyyMMdd-HHmmss-fff')
        New-Item -ItemType Directory -Path $dest -Force | Out-Null
        if (!$names.Count) {
            $file = Join-Path $dest 'RoboRoar-buffer.log'
            Invoke-HubAdb logcat -d -v time RoboRoar:I '*:S' |
                Where-Object { $_ -match '/RoboRoar\(' } | Set-Content -Encoding UTF8 -LiteralPath $file
            if (!(Test-Path -LiteralPath $file)) { 'No RoboRoar data yet.'; break }
            & "$PSScriptRoot\tools\Summarize-Run.ps1" -LogFile $file
            break
        }
        foreach ($name in ($names | Select-Object -First $Count)) {
            $file = Join-Path $dest $name
            Invoke-HubAdb pull "$folder/$name" $file
            & "$PSScriptRoot\tools\Summarize-Run.ps1" -LogFile $file
        }
        break
    }
    'Status' {
        Write-Output "$model / USB $usb"
        Invoke-HubAdb shell dumpsys package $package | Select-String 'versionName=|lastUpdateTime='
        Get-HubState
    }
    'Read' {
        Invoke-HubAdb logcat -d -v time RoboRoar:I RobotCore:I AndroidRuntime:E '*:S' |
            Where-Object { $_ -match 'RoboRoar|OPMODE|switch to OpMode|AndroidRuntime' } |
            Select-Object -Last 80
    }
    'Follow' { Invoke-HubAdb logcat -T 1 -v time RoboRoar:I AndroidRuntime:E '*:S' }
    'Deploy' {
        if (!$Serial -or !$Apk) { throw 'Specify -Serial from Status and -Apk for the verified build.' }
        $file = Get-Item -LiteralPath $Apk
        if ($file.Extension -ne '.apk') { throw 'Expected a Robot Controller APK.' }
        $sdk = Split-Path -Parent (Split-Path -Parent $Adb)
        $aapt = Get-ChildItem "$sdk/build-tools" -Recurse -Filter aapt.exe |
            Sort-Object FullName | Select-Object -Last 1
        if (!$aapt) { throw 'Android build tools are required for package verification.' }
        $metadata = & $aapt.FullName dump badging $file.FullName
        if ($LASTEXITCODE -or !($metadata -match "^package: name='$package' ")) {
            throw 'Expected the FTC Robot Controller package.'
        }
        $expected = (Get-FileHash -LiteralPath $file.FullName).Hash
        Assert-HubIdle
        Start-Sleep -Seconds 1
        Assert-HubIdle
        $result = Invoke-HubAdb install --no-streaming -r $file.FullName
        if (!($result -match '^Success')) { throw ($result -join ' ') }
        $remote = (Invoke-HubAdb shell pm path $package) -replace '^package:', ''
        if ($remote -notmatch '^/data/app/.+/base\.apk$') { throw 'Cannot identify installed APK.' }
        $check = [IO.Path]::GetTempFileName()
        try {
            Invoke-HubAdb pull $remote $check
            if ((Get-FileHash -LiteralPath $check).Hash -ne $expected) { throw 'APK verification failed.' }
        } finally { Remove-Item -LiteralPath $check }
        Write-Output "Verified installed SHA256 $expected"
        Invoke-HubAdb shell am start -n "$package/org.firstinspires.ftc.robotcontroller.internal.FtcRobotControllerActivity"
    }
}
