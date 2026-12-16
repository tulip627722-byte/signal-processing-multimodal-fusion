[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'
$packageRoot = $PSScriptRoot

function Assert-File {
    param([Parameter(Mandatory = $true)][string]$Path)
    if (-not (Test-Path -LiteralPath $Path -PathType Leaf)) {
        throw "Required installer is missing: $Path"
    }
}

function Invoke-Redistributable {
    param([Parameter(Mandatory = $true)][string]$Path)
    Assert-File $Path
    Write-Host "Installing $([IO.Path]::GetFileName($Path))..."
    $process = Start-Process -FilePath $Path -ArgumentList '/install', '/quiet', '/norestart' -Wait -PassThru
    if ($process.ExitCode -notin 0, 1638, 3010) {
        throw "Installer failed with exit code $($process.ExitCode): $Path"
    }
}

$identity = [Security.Principal.WindowsIdentity]::GetCurrent()
$principal = [Security.Principal.WindowsPrincipal]::new($identity)
if (-not $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
    throw 'Run PowerShell as Administrator, then execute this script again.'
}

$vc2013 = Join-Path $packageRoot 'prerequisites\vcredist_x64_2013.exe'
$vcLatest = Join-Path $packageRoot 'prerequisites\vc_redist.x64_2015-2022.exe'
$cp210Inf = Join-Path $packageRoot 'drivers\cp210x\slabvcp.inf'
$orbbecInstaller = Join-Path $packageRoot 'drivers\orbbec\SensorDriver_V4.3.0.17.exe'

Invoke-Redistributable $vc2013
Invoke-Redistributable $vcLatest

Assert-File $cp210Inf
Write-Host 'Installing Silicon Labs CP210x serial driver...'
& pnputil.exe /add-driver $cp210Inf /install
if ($LASTEXITCODE -ne 0) {
    throw "CP210x driver installation failed with exit code $LASTEXITCODE."
}

Assert-File $orbbecInstaller
Write-Host 'Starting the signed Orbbec sensor driver installer...'
$orbbec = Start-Process -FilePath $orbbecInstaller -Wait -PassThru
if ($orbbec.ExitCode -notin 0, 3010) {
    throw "Orbbec driver installation returned exit code $($orbbec.ExitCode)."
}

Write-Host 'Prerequisites installed. Reconnect the devices before starting Acquire-realtime.exe.' -ForegroundColor Green
