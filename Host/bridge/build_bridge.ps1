$ErrorActionPreference = 'Stop'
$compiler = 'C:\Windows\Microsoft.NET\Framework\v4.0.30319\csc.exe'
if (-not (Test-Path -LiteralPath $compiler -PathType Leaf)) {
    throw 'The 32-bit .NET Framework C# compiler was not found.'
}

function Confirm-X86([string] $Path) {
    $bytes = [IO.File]::ReadAllBytes($Path)
    if ($bytes.Length -lt 64 -or $bytes[0] -ne 77 -or $bytes[1] -ne 90) {
        throw "Invalid DOS header: $Path"
    }
    $offset = [BitConverter]::ToInt32($bytes, 60)
    if ($offset -lt 64 -or $offset -gt $bytes.Length - 26 -or
        [BitConverter]::ToUInt32($bytes, $offset) -ne 0x4550 -or
        [BitConverter]::ToUInt16($bytes, $offset + 4) -ne 0x014c -or
        [BitConverter]::ToUInt16($bytes, $offset + 24) -ne 0x010b) {
        throw "Expected an x86 PE32 binary: $Path"
    }
}

$exe = Join-Path $PSScriptRoot 'ControlCanBridge.exe'
$source = Join-Path $PSScriptRoot 'ControlCanBridge.cs'
& $compiler /nologo /target:exe /platform:x86 /unsafe /optimize+ /codepage:65001 "/out:$exe" $source
if ($LASTEXITCODE -ne 0) { throw "C# compilation failed ($LASTEXITCODE)." }
Confirm-X86 $exe

$sourceDll = Join-Path $PSScriptRoot '../../output/XYZJog/ControlCAN.dll'
$targetDll = Join-Path $PSScriptRoot 'ControlCAN.dll'
if ((Test-Path -LiteralPath $sourceDll -PathType Leaf) -and
    -not (Test-Path -LiteralPath $targetDll)) {
    Confirm-X86 $sourceDll
    Copy-Item -LiteralPath $sourceDll -Destination $targetDll
}
Get-Item -LiteralPath $exe | Select-Object FullName, Length
