$ErrorActionPreference = 'Stop'
$Host.UI.RawUI.WindowTitle = 'SafeDrive | QNX guest controller'
$auth = Join-Path $PSScriptRoot '.ssh-safedrive'
$options = @(
    '-tt', '-p', '2222', '-i', "$auth\id_ed25519",
    '-o', "UserKnownHostsFile=`"$auth\known_hosts`"", '-o', 'StrictHostKeyChecking=yes',
    '-o', 'IdentitiesOnly=yes', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
    '-o', 'Ciphers=aes128-ctr', '-o', 'MACs=hmac-sha2-256'
)
& ssh @options root@127.0.0.1 'hostname && uname -sr && echo "Waiting for new QNX controller decisions. Press Ctrl+C to end viewing." && slog2info -W -b safedrive'
exit $LASTEXITCODE
