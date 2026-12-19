# Bootstrap for a source checkout. The offline release skips this script entirely.
$ErrorActionPreference = 'Stop'
if (-not [Environment]::Is64BitOperatingSystem) { throw 'Windows x64 required.' }
$root = Split-Path -Parent $PSScriptRoot
$target = Join-Path $root 'runtime'
if (Test-Path -LiteralPath $target) {
    throw 'Incomplete runtime. Rename the runtime folder or extract the full ZIP into a new folder.'
}
$cache = Join-Path $root '.portable-build'
[IO.Directory]::CreateDirectory($cache) | Out-Null
$stage = Join-Path $cache ([guid]::NewGuid().ToString('N'))
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
$ProgressPreference = 'SilentlyContinue'

function Get-VerifiedFile($Name, $Url, $Digest) {
    $path = Join-Path $cache $Name
    if (!(Test-Path -LiteralPath $path) -or (Get-FileHash -LiteralPath $path).Hash -ne $Digest) {
        Write-Host "Downloading $Name..."
        Invoke-WebRequest -UseBasicParsing -Uri $Url -OutFile $path -TimeoutSec 180
        if ((Get-FileHash -LiteralPath $path).Hash -ne $Digest) { throw "SHA256 mismatch: $Name" }
    }
    return $path
}

$archive = Get-VerifiedFile 'python.zip' 'https://www.python.org/ftp/python/3.13.9/python-3.13.9-embed-amd64.zip' '91D828C2DA3A029B41699E918674A0CB379C02CF20DAB9C501306885F837402A'
$pip = Get-VerifiedFile 'pip-25.3-py3-none-any.whl' 'https://files.pythonhosted.org/packages/44/3c/d717024885424591d5376220b5e836c2d5293ce2011523c9de23ff7bf068/pip-25.3-py3-none-any.whl' '9655943313A94722B7774661C21049070F6BBB0A1516BF02F7C8D5D9201514CD'
Add-Type -AssemblyName System.IO.Compression.FileSystem
[IO.Compression.ZipFile]::ExtractToDirectory($archive, $stage)
$python = Join-Path $stage 'python.exe'
$lib = Join-Path $stage 'Lib'
$lock = Join-Path $PSScriptRoot 'requirements.lock'
$wheels = Join-Path $cache 'wheels'
[IO.Directory]::CreateDirectory($wheels) | Out-Null
$runPip = "import sys,runpy; sys.path.insert(0,sys.argv.pop(1)); runpy.run_module('pip',run_name='__main__')"
$opts = @('--only-binary=:all:', '--require-hashes', '-r', $lock)
$hashes = Get-ChildItem -LiteralPath $wheels -Filter '*.whl' | Get-FileHash | ForEach-Object Hash
$missing = Get-Content -LiteralPath $lock | Where-Object { ($_.Split(':')[-1]) -notin $hashes }
if ($missing) {
    & $python -B -X utf8 -c $runPip $pip --disable-pip-version-check download --retries 4 -d $wheels @opts
    if ($LASTEXITCODE) { throw 'Package download failed. Check network or use the offline ZIP.' }
}
& $python -B -X utf8 -c $runPip $pip --isolated --disable-pip-version-check install --no-index --find-links $wheels --no-compile --target $lib @opts
if ($LASTEXITCODE) { throw 'Package verification or installation failed.' }
# App-local C++ runtime. Avoid pip console scripts containing absolute build paths.
Get-ChildItem -LiteralPath (Join-Path $lib 'Scripts') -Filter '*.dll' | Copy-Item -Destination $stage
Get-ChildItem -LiteralPath $lib -Filter '*.dll' | Copy-Item -Destination $stage
Get-ChildItem -LiteralPath (Join-Path $lib 'Scripts') -File | Remove-Item
Set-Content -LiteralPath (Join-Path $stage 'python313._pth') -Encoding Ascii -Value @('python313.zip', '.', 'Lib')
& $python -B -X utf8 -c 'import cv2, numpy, serial, cv2_enumerate_cameras, matplotlib; from PySide6.QtWidgets import QApplication; from pymycobot import MyCobot280; from pupil_apriltags import Detector; Detector()'
if ($LASTEXITCODE) { throw 'Runtime self-test failed.' }
[IO.Directory]::Move($stage, $target)
Write-Host 'Portable Windows runtime ready.'
