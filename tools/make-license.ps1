# Выпуск лицензий Camlidar (docs/monetization.md).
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
        Read-Host 'Нажмите Enter, чтобы закрыть' | Out-Null
    }
    exit 2
}

if (-not (Test-Path $tool)) {
    Fail "license-tool.exe не найден: $tool; сначала соберите: cmake --build build\win-x64 --target license-tool"
}
if (-not (Test-Path $pub)) {
    Fail "публичный ключ не найден: $pub"
}
if (-not (Test-Path $priv)) {
    Fail "приватный ключ не найден: $priv (ожидается рядом с make-license.bat; никогда не коммитить)"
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
    Fail "$what должно быть unix-секунды, YYYY-MM-DD, now или none; получено '$value'"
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
        Write-Host "не удалось создать лицензию, код выхода $rc"
        if ($interactive) {
            Read-Host 'Нажмите Enter, чтобы закрыть' | Out-Null
        }
        exit $rc
    }
    Write-Host ''
    Write-Host "Готово. Отправьте файл покупателю: $outFile"
}

if (-not $interactive) {
    if ($args.Count -ne 5) {
        Write-Host "usage: make-license <onetime|subscription> <device-code|none> <issued|none> <expiry|none> <out-file>"
        Write-Host '   или запустите без аргументов для интерактивного мастера.'
        exit 2
    }
    $device = if ($args[1] -eq 'none') { 'none' } else { (Normalize-Device $args[1]) }
    if (-not $device) {
        Fail "код устройства должен быть 32 hex-символа (дефисы/двоеточия/пробелы допустимы); получено '$($args[1])'"
    }
    Issue $args[0] $device $args[2] $args[3] $args[4]
    exit 0
}

# ---------------- interactive wizard ----------------
Write-Host 'Мастер лицензий Camlidar'
Write-Host '======================='
Write-Host ''

# Terms sold on the site (site/index.html). 4 = no expiry, for own devices.
$product = 'subscription'
$months = 0
while ($true) {
    $reply = Read-Host 'Срок: 1) 1 месяц  2) 6 месяцев  3) 1 год  4) без срока'
    if ($reply) { $reply = $reply.Trim() }
    if ($reply -eq '1') { $months = 1; break }
    if ($reply -eq '2') { $months = 6; break }
    if ($reply -eq '3') { $months = 12; break }
    if ($reply -eq '4') { $product = 'onetime'; break }
    Write-Host '  введите 1, 2, 3 или 4'
}

$device = $null
while (-not $device) {
    $raw = Read-Host "Код устройства покупателя из письма (32 hex-символа)"
    if (-not $raw) { continue }
    $device = Normalize-Device $raw
    if (-not $device) {
        Write-Host "  это не код устройства: нужно 32 hex-символа, получено '$raw'"
    }
}

$expiry = 'none'
if ($product -eq 'subscription') {
    # Expiry is midnight UTC: one extra day keeps the paid term whole.
    $default = (Get-Date).ToUniversalTime().AddMonths($months).AddDays(1).ToString('yyyy-MM-dd')
    $raw = Read-Host "Срок действия YYYY-MM-DD UTC (пусто = $default)"
    $expiry = if ($raw) { $raw.Trim() } else { $default }
}

$devShort = ($device -replace '[-:\s]', '').Substring(0, 8)
$stamp = Get-Date (Get-Date).ToUniversalTime() -UFormat '%Y%m%d-%H%M'
$licensesDir = Join-Path $scriptDir 'licenses'
$defaultOut = Join-Path $licensesDir "camlidar-$devShort-$stamp.license"
$raw = Read-Host "Файл результата (пусто = $defaultOut)"
$outFile = if ($raw) { $raw.Trim() } else { $defaultOut }

Issue $product $device 'now' $expiry $outFile
Read-Host 'Нажмите Enter, чтобы закрыть' | Out-Null
