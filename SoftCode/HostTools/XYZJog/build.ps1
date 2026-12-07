param(
    [string] $ControlCanDll = (Join-Path ([Environment]::GetFolderPath('Desktop')) 'USB_CAN TOOL/ControlCAN.dll'),
    [string] $OutputDirectory = (Join-Path $PSScriptRoot '../../../output/XYZJog')
)

$ErrorActionPreference = 'Stop'
$compiler = Join-Path $env:WINDIR 'Microsoft.NET/Framework/v4.0.30319/csc.exe'
if (-not (Test-Path -LiteralPath $compiler -PathType Leaf)) {
    throw 'The .NET Framework C# compiler was not found.'
}
if (-not (Test-Path -LiteralPath $ControlCanDll -PathType Leaf)) {
    throw 'Pass the path to the vendor 32-bit ControlCAN.dll with -ControlCanDll.'
}

$dllPath = (Resolve-Path -LiteralPath $ControlCanDll).Path
$dllBytes = [IO.File]::ReadAllBytes($dllPath)
$peOffset = [BitConverter]::ToInt32($dllBytes, 60)
if ([BitConverter]::ToUInt16($dllBytes, $peOffset + 4) -ne 0x014c) {
    throw 'ControlCAN.dll must be a 32-bit x86 build.'
}

$out = [IO.Path]::GetFullPath($OutputDirectory)
[void][IO.Directory]::CreateDirectory($out)
$application = Join-Path $out 'XYZJog.exe'
$sources = 'ControlCan.cs', 'Fs02Controller.cs', 'MainForm.cs' | ForEach-Object {
    Join-Path $PSScriptRoot $_
}
& $compiler /nologo /target:winexe /platform:x86 /unsafe /optimize+ /codepage:65001 "/out:$application" /reference:System.Drawing.dll /reference:System.Windows.Forms.dll @sources
if ($LASTEXITCODE -ne 0) { throw "C# compilation failed ($LASTEXITCODE)." }

$destinationDll = Join-Path $out 'ControlCAN.dll'
if ($dllPath -ne $destinationDll) {
    Copy-Item -LiteralPath $dllPath -Destination $destinationDll
}
Get-Item -LiteralPath $application, $destinationDll | Select-Object FullName, Length
