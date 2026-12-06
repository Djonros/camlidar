# Camlidar license issuing (docs/monetization.md).
#
# Two modes:
#   1) Interactive wizard (no arguments): asks for the license type, the
#      buyer's device code, the expiry and the output file, then issues
#      and self-verifies the license.
#   2) CLI passthrough (5 arguments), for scripted use:
#      make-license <onetime|subscription> <device-code|none> <issued|none>
#                   <expiry|none> <out-file>
#
# make-license.bat is a thin launcher for this script so the wizard also
# works on double-click.

$ErrorActionPreference = 'Stop'

$scriptDir = $PSScriptRoot
if (-not $scriptDir) {
    $scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
}

$tool = Join-Path $scriptDir '..\build\win-x64\tools\license-tool\license-tool.exe'
$pub = Join-Path $scriptDir 'license-pub.hex'
$priv = Join-Path $scriptDir 'license-priv.hex'

$interactive = $args.Count -eq 0

function Fail($message) {
    Write-Host "error: $message"
    if ($interactive) {
        Read-Host 'Press Enter to close' | Out-Null
    }
    exit 2
}

if (-not (Test-Path $tool)) {
    Fail "license-tool.exe not found: $tool; build it first: cmake --build build\win-x64 --target license-tool"
}
if (-not (Test-Path $pub)) {
    Fail "public key not found: $pub"
}
if (-not (Test-Path $priv)) {
    Fail "private key not found: $priv (expected next to make-license.bat; never commit it)"
}

# "xxxxxxxx-xxxxxxxx-xxxxxxxx-xxxxxxxx" or raw hex; dashes, colons and
# spaces are ignored (same rule as the core's parse_device_arg).
function Normalize-Device($input_code) {
    $hex = ($input_code -replace '[-:\s]', '').ToLowerInvariant()
    if ($hex -notmatch '^[0-9a-f]{32}$') {
        return $null
    }
    return $hex
}

function ConvertTo-Unix([string]$value, [string]$what) {
    if ($value -eq 'none') { return 'none' }
    if ($value -eq 'now') {
        return [string][int][double]::Parse(
            (Get-Date (Get-Date).ToUniversalTime() -UFormat %s))
    }
    if ($value -match '^\d+$') { return $value }
    $parsed = [datetime]::MinValue
    if ([datetime]::TryParseExact(
            $value, 'yyyy-MM-dd',
            [System.Globalization.CultureInfo]::InvariantCulture,
            [System.Globalization.DateTimeStyles]::AssumeUniversal -bor
            [System.Globalization.DateTimeStyles]::AdjustToUniversal,
            [ref]$parsed)) {
        return [string][int](([DateTimeOffset]$parsed).ToUnixTimeSeconds())
    }
    Fail "$what must be unix seconds, YYYY-MM-DD, now or none; got '$value'"
}

function Issue([string]$product, [string]$device, [string]$issued, [string]$expiry,
               [string]$outFile) {
    $issuedUnix = ConvertTo-Unix $issued 'issued'
    $expiryUnix = ConvertTo-Unix $expiry 'expiry'

    $outDir = Split-Path -Parent $outFile
    if ($outDir -and -not (Test-Path $outDir)) {
        New-Item -ItemType Directory -Path $outDir | Out-Null
    }

    & $tool issue $product $device $issuedUnix $expiryUnix $pub $priv $outFile
    $rc = $LASTEXITCODE
    if ($rc -ne 0) {
        Write-Host "license issuing failed, exit code $rc"
        if ($interactive) {
            Read-Host 'Press Enter to close' | Out-Null
        }
        exit $rc
    }
    Write-Host ''
    Write-Host "Done. Email the file to the buyer: $outFile"
}

if (-not $interactive) {
    if ($args.Count -ne 5) {
        Write-Host "usage: make-license <onetime|subscription> <device-code|none> <issued|none> <expiry|none> <out-file>"
        Write-Host '   or run without arguments for the interactive wizard.'
        exit 2
    }
    $device = if ($args[1] -eq 'none') { 'none' } else { (Normalize-Device $args[1]) }
    if (-not $device) {
        Fail "device code must be 32 hex chars (dashes/colons/spaces allowed); got '$($args[1])'"
    }
    Issue $args[0] $device $args[2] $args[3] $args[4]
    exit 0
}

# ---------------- interactive wizard ----------------
Write-Host 'Camlidar license wizard'
Write-Host '======================='
Write-Host ''

$product = 'onetime'
$reply = Read-Host 'License type: 1) one-time  2) subscription  [1]'
if ($reply.Trim() -eq '2') { $product = 'subscription' }

$device = $null
while (-not $device) {
    $raw = Read-Host "Buyer's device code from the email (32 hex chars)"
    if (-not $raw) { continue }
    $device = Normalize-Device $raw
    if (-not $device) {
        Write-Host "  not a valid device code: 32 hex chars expected, got '$raw'"
    }
}

$expiry = 'none'
if ($product -eq 'subscription') {
    $default = (Get-Date (Get-Date).ToUniversalTime()).AddYears(1).ToString('yyyy-MM-dd')
    $raw = Read-Host "Expiry date YYYY-MM-DD UTC (empty = $default)"
    $expiry = if ($raw) { $raw.Trim() } else { $default }
}

$devShort = ($device -replace '[-:\s]', '').Substring(0, 8)
$stamp = Get-Date (Get-Date).ToUniversalTime() -UFormat '%Y%m%d-%H%M'
$licensesDir = Join-Path $scriptDir 'licenses'
$defaultOut = Join-Path $licensesDir "camlidar-$devShort-$stamp.license"
$raw = Read-Host "Output file (empty = $defaultOut)"
$outFile = if ($raw) { $raw.Trim() } else { $defaultOut }

Issue $product $device 'now' $expiry $outFile
Read-Host 'Press Enter to close' | Out-Null
