[CmdletBinding()]
param(
    [Parameter(Mandatory)][ipaddress]$LanAddress,
    [Parameter(Mandatory)][string]$WebDirectory,
    [Parameter(Mandatory)][string]$LogDirectory,
    [switch]$Start
)

$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$web = Join-Path $repo 'web'
# This executable has an inbound TCP rule on the lab host's public profile.
# A different Node installation does not inherit that program rule.
$node = (Resolve-Path -LiteralPath (Join-Path $env:USERPROFILE `
    '.cache/codex-runtimes/codex-primary-runtime/dependencies/node/bin/node.exe')).Path
$dist = (Resolve-Path -LiteralPath $WebDirectory).Path
$logs = (Resolve-Path -LiteralPath $LogDirectory).Path
$index = Join-Path $dist 'index.html'
$exe = Join-Path $web 'node_modules/vite/bin/vite.js'
$config = Join-Path $web 'vite.teleop.config.ts'
if ($LanAddress.AddressFamily -ne [Net.Sockets.AddressFamily]::InterNetwork -or
    [ipaddress]::IsLoopback($LanAddress) -or $LanAddress.Equals([ipaddress]::Any)) {
    throw 'Specify the lab host LAN IPv4 address.'
}
foreach ($file in @($index, $exe, $config)) {
    if (-not (Test-Path -LiteralPath $file -PathType Leaf)) { throw "Missing file $file" }
}
$port = 8446
$result = [ordered]@{
    Url = "https://${LanAddress}:$port/"
    Node = $node
    WebIndexSha256 = (Get-FileHash -LiteralPath $index -Algorithm SHA256).Hash.ToLowerInvariant()
    Pid = $null
}
if ($Start) {
    $listeners = netstat.exe -ano
    if ($LASTEXITCODE -ne 0) { throw 'Could not check the local listening ports.' }
    if ($listeners | Select-String "TCP\s+\S+:$port\s+\S+\s+LISTENING\s+") {
        throw "Port $port already has a listener. Check its owner before replacing it."
    }
    $stdout = Join-Path $logs 'proxy.stdout.log'
    $stderr = Join-Path $logs 'proxy.stderr.log'
    if ((Test-Path -LiteralPath $stdout) -or (Test-Path -LiteralPath $stderr)) {
        throw 'Choose a fresh log directory to preserve the previous proxy evidence.'
    }
    $arguments = @('node_modules/vite/bin/vite.js', 'preview', '--config', 'vite.teleop.config.ts',
        '--configLoader', 'runner', '--outDir', ('"' + $dist + '"'), '--host', $LanAddress.ToString(),
        '--port', "$port", '--strictPort')
    $process = Start-Process -FilePath $node -ArgumentList $arguments -WorkingDirectory $web `
        -WindowStyle Hidden -RedirectStandardOutput $stdout -RedirectStandardError $stderr -PassThru
    $result.Pid = $process.Id
}
[pscustomobject]$result
