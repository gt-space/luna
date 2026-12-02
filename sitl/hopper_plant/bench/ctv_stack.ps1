<#
.SYNOPSIS
  Starts, stops and inspects the simulated CTV stack from Windows, by running
  ctv_stack.sh inside WSL.

.DESCRIPTION
  The flight computer only builds on Linux, so the stack runs in WSL; this script
  turns Windows paths into WSL paths and calls ctv_stack.sh. Servo listens on
  port 7200, which WSL forwards to Windows, so the GUI connects to 127.0.0.1.

  After "start": open the GUI, connect to servo at 127.0.0.1, pick Umbilical,
  open Views > CTV. One flight per start; "restart" before the next one.

.EXAMPLE
  .\ctv_stack.ps1 start              # the 4 m hop
  .\ctv_stack.ps1 restart -Hop 1     # the 1 m hop

  Everything it flies is in this repo: the plant (sitl\hopper_plant\plants\plant_strut)
  and the hop's gains (sitl\hopper_plant\hops\<h>m\gains).

.EXAMPLE
  .\ctv_stack.ps1 status
  .\ctv_stack.ps1 logs fc
  .\ctv_stack.ps1 stop
#>
[CmdletBinding()]
param(
  [Parameter(Position = 0)]
  [ValidateSet('start', 'stop', 'restart', 'status', 'logs', 'gui')]
  [string]$Action = 'start',

  # for logs: servo, ec, bridge or fc
  [Parameter(Position = 1)]
  [string]$Log = 'fc',

  # the hop to fly, in metres: its gains are sitl\hopper_plant\hops\<Hop>m\gains
  [ValidateSet('1', '2', '4')]
  [string]$Hop = '4',

  # a gains folder other than the hop's
  [string]$GainsDir = $env:GAINS_DIR,

  # a plant folder other than this repo's sitl\hopper_plant\plants\plant_strut
  [string]$PlantCode = $env:HOPPER_PLANT_CODE,

  # the WSL distribution (default: your default distribution)
  [string]$Distro = '',

  # fly on the plant's true state instead of the navigation filter
  [switch]$TruthNav,

  # do not run cargo/make first
  [switch]$SkipBuild
)

$ErrorActionPreference = 'Stop'

if (-not (Get-Command wsl.exe -ErrorAction SilentlyContinue)) {
  throw 'wsl.exe not found: the simulated stack runs in WSL (install it with: wsl --install)'
}

$wsl = @()
if ($Distro) { $wsl += @('-d', $Distro) }

# A Windows path as WSL sees it
function ConvertTo-WslPath([string]$Path) {
  # forward slashes: wsl.exe hands the command to a Linux shell, which eats backslashes
  $full = (Resolve-Path -LiteralPath $Path).Path.Replace('\', '/')
  $out = & wsl.exe @wsl -- wslpath -a "'$full'"
  if ($LASTEXITCODE -ne 0 -or -not $out) { throw "wslpath could not convert $Path" }
  return ($out | Select-Object -First 1).Trim()
}

$script = ConvertTo-WslPath (Join-Path $PSScriptRoot 'ctv_stack.sh')

# The environment the script reads, passed through `env` so nothing depends on the WSL profile
$envArgs = @()
if ($Action -in @('start', 'restart')) {
  if (-not $GainsDir) { $GainsDir = Join-Path $PSScriptRoot "..\hops\$($Hop)m\gains" }
  $envArgs += "GAINS_DIR=$(ConvertTo-WslPath $GainsDir)"
  if ($PlantCode) { $envArgs += "HOPPER_PLANT_CODE=$(ConvertTo-WslPath $PlantCode)" }
  if ($TruthNav) { $envArgs += 'SIL_TRUTH_NAV=1' }
  if ($SkipBuild) { $envArgs += 'SKIP_BUILD=1' }
}

$argsList = @($Action)
if ($Action -eq 'logs') { $argsList += $Log }

& wsl.exe @wsl -- env @envArgs bash $script @argsList
exit $LASTEXITCODE
