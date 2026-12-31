# Builds the game that runs without the editor into <repository>\game\Windows (docs/standalone.md).
#   powershell -ExecutionPolicy Bypass -File UE\package.ps1
# Before: the sound library is built (ThirdParty\tanksnd\build\Release\tanksnd.lib), its data\interior is there,
# the UnrealEditor target is built from the same sources, and the editor is closed.
param(
	[string]$Engine = "D:\Epic Games\UE_5.9",
	[string]$Configuration = "Development"
)
$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $PSScriptRoot
$Project = Join-Path $PSScriptRoot "TankSim\TankSim.uproject"
$Game = Join-Path $Root "game"
$Uat = Join-Path $Engine "Engine\Build\BatchFiles\RunUAT.bat"
$Lib = Join-Path $Root "ThirdParty\tanksnd\build\Release\tanksnd.lib"
$Interior = Join-Path $Root "ThirdParty\tanksnd\data\interior\index.json"
foreach ($File in $Uat, $Lib, $Interior) {
	if (-not (Test-Path -LiteralPath $File)) { throw "missing: $File" }
}
& $Uat BuildCookRun "-project=$Project" -platform=Win64 "-clientconfig=$Configuration" -build -cook -stage -pak -iostore `
	-archive "-archivedirectory=$Game" -nocompileeditor -noP4 -utf8output -unattended
if ($LASTEXITCODE -ne 0) { throw "RunUAT ended with $LASTEXITCODE" }

$Out = Join-Path $Game "Windows"
Set-Content -Path (Join-Path $Out "Tiger131.bat") -Value "@start `"`" `"%~dp0TankSim.exe`" /Game/TankSim/Maps/Tiger131" -Encoding ascii
Set-Content -Path (Join-Path $Out "Tunisia.bat") -Value "@start `"`" `"%~dp0TankSim.exe`" /Game/TankSim/Maps/Tunisia" -Encoding ascii
$Size = (Get-ChildItem -LiteralPath $Out -Recurse -File | Measure-Object Length -Sum).Sum / 1GB
"packaged to {0}: {1:N2} GB" -f $Out, $Size
