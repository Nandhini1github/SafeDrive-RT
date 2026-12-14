param(
    [ValidateSet('all','clear','approach','missing','stale')]
    [string]$Scenario = 'all',
    [switch]$Trace,
    [switch]$Ipc,
    [switch]$Timing
)
$ErrorActionPreference = 'Stop'
if ($Timing -and !$Ipc) { throw 'Use -Ipc with -Timing for guest timing measurements.' }
$program = 'safedrive_sim'
if ($Ipc) {
    $program = 'safedrive_ipc'
    if (!$PSBoundParameters.ContainsKey('Scenario')) { $Scenario = 'stale' }
    if ($Scenario -notin 'approach','stale') { throw 'IPC scenarios are approach and stale.' }
}
$binary = Join-Path $PSScriptRoot "build\$program"
if (!(Test-Path -LiteralPath $binary)) { throw 'Run .\build-sim.cmd first.' }
$auth = Join-Path $PSScriptRoot '.ssh-safedrive'
$options = @(
    '-i', "$auth\id_ed25519",
    '-o', "UserKnownHostsFile=`"$auth\known_hosts`"",
    '-o', 'StrictHostKeyChecking=yes', '-o', 'IdentitiesOnly=yes',
    '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
    '-o', 'Ciphers=aes128-ctr', '-o', 'MACs=hmac-sha2-256'
)
$target = 'root@127.0.0.1'
$stage = "/data/.$program-" + [guid]::NewGuid().ToString('N')
& scp -P 2222 @options $binary "${target}:$stage"
if ($LASTEXITCODE -ne 0) { throw 'Simulation transfer failed.' }
$arguments = $Scenario
if ($Trace) { $arguments += ' --trace' }
if ($Timing) { $arguments += ' --timing' }
& ssh -p 2222 @options $target "chmod 755 $stage && mv -f $stage /data/$program && /data/$program $arguments"
exit $LASTEXITCODE
