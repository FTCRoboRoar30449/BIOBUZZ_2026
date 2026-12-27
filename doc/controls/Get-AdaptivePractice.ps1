# Pull adaptive RED practice logs without touching the robot's live settings.
[CmdletBinding(DefaultParameterSetName='Hub')]
param(
    [Parameter(ParameterSetName='Hub')][string]$Serial='7c39aa9f19f0a212',
    [Parameter(ParameterSetName='Hub')][ValidatePattern('^Session-\d+$')][string]$Session,
    [Parameter(ParameterSetName='Hub')][switch]$All,
    [Parameter(ParameterSetName='Local',Mandatory=$true)][string]$LocalSession
)
$ErrorActionPreference='Stop'
$route=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..\Robot Hardware\ShotRoute')).Path
$options=@()
if ($LocalSession) {
    $options += @('--local',(Resolve-Path -LiteralPath $LocalSession).Path)
} else {
    if ($All -and $Session) { throw 'Choose either -Session or -All.' }
    $adb=Join-Path $env:LOCALAPPDATA 'Android\Sdk\platform-tools\adb.exe'
    $options += @('--adb',$adb,'--serial',$Serial)
    if ($All) { $options += '--all' }
    if ($Session) { $options += @('--session',$Session) }
}
& python "$route\BuildAdaptivePractice.py" @options
if ($LASTEXITCODE) { throw 'Adaptive practice import failed. Previously saved sessions remain on disk.' }
