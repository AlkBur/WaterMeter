# Build a single Intel HEX image: application + NV pages 121..126.
# NV pages are appended at 0x3C800 (page 121), page 127 (IEEE) is never written.
param(
    [Parameter(Mandatory = $true)] [string] $AppHex,
    [Parameter(Mandatory = $true)] [string] $NvDir,
    [Parameter(Mandatory = $true)] [string] $OutHex
)

$ErrorActionPreference = 'Stop'

function Get-HexBytes([string] $line) {
    $bytes = New-Object System.Collections.Generic.List[byte]
    for ($i = 1; $i -lt $line.Length; $i += 2) {
        $bytes.Add([Convert]::ToByte($line.Substring($i, 2), 16))
    }
    return $bytes.ToArray()
}

function New-Record([int] $upper, [int] $offset, [byte[]] $data) {
    $b = New-Object System.Collections.Generic.List[byte]
    $b.Add([byte]$data.Length)
    $b.Add([byte](($offset -shr 8) -band 0xFF))
    $b.Add([byte]($offset -band 0xFF))
    $b.Add([byte]0)
    foreach ($x in $data) { $b.Add($x) }
    $sum = 0
    foreach ($x in $b) { $sum = ($sum + $x) -band 0xFF }
    $b.Add([byte]((0x100 - $sum) -band 0xFF))
    return ':' + (($b | ForEach-Object { '{0:X2}' -f $_ }) -join '')
}

function New-UpperRecord([int] $upper) {
    $b = [byte[]](2, 0, 0, 4, (($upper -shr 8) -band 0xFF), ($upper -band 0xFF))
    $sum = 0
    foreach ($x in $b) { $sum = ($sum + $x) -band 0xFF }
    $b += [byte]((0x100 - $sum) -band 0xFF)
    return ':' + (($b | ForEach-Object { '{0:X2}' -f $_ }) -join '')
}

$appLines = Get-Content $AppHex
$out = New-Object System.Collections.Generic.List[string]

# Copy application records, drop the EOF record.
$eofLine = $null
$appUpper = 0
$appMax = -1
foreach ($line in $appLines) {
    if ($line.Length -lt 11) { continue }
    $bytes = Get-HexBytes $line
    $type = $bytes[3]
    $addr = (([int]$bytes[1]) -shl 8) -bor [int]$bytes[2]
    if ($type -eq 4) { $appUpper = (([int]$bytes[4]) -shl 8) -bor [int]$bytes[5] }
    if ($type -eq 0) {
        $end = ($appUpper * 65536) + $addr + $bytes[0] - 1
        if ($end -gt $appMax) { $appMax = $end }
    }
    if ($type -eq 1) { $eofLine = $line; continue }
    if ($type -ne 5) { $out.Add($line) }
}
if ($appMax -ge 0x3C800) {
    throw ("Application ends at 0x{0:X}, which overlaps NV at 0x3C800" -f $appMax)
}

# Append NV pages 121..126 as 16-byte records.
$base = 0x3C800
$page = 121
while ($page -le 126) {
    $path = Join-Path $NvDir ("nv{0}.bin" -f $page)
    if (-not (Test-Path $path)) {
        throw "Missing $path"
    }
    $data = [System.IO.File]::ReadAllBytes($path)
    if ($data.Length -ne 2048) {
        throw "$path is $($data.Length) bytes, expected 2048"
    }
    $pageBase = $base + (($page - 121) * 2048)
    $offset = 0
    $currentUpper = -1
    while ($offset -lt $data.Length) {
        $len = [Math]::Min(16, $data.Length - $offset)
        $addr = $pageBase + $offset
        $upper = $addr -shr 16
        if ($upper -ne $currentUpper) {
            $out.Add((New-UpperRecord $upper))
            $currentUpper = $upper
        }
        $chunk = New-Object byte[] $len
        [Array]::Copy($data, $offset, $chunk, 0, $len)
        $out.Add((New-Record $upper ($addr -band 0xFFFF) $chunk))
        $offset += $len
    }
    $page++
}

$out.Add(':00000001FF')
Set-Content -Path $OutHex -Value $out -Encoding Ascii

# Static validation of every record, address range and checksum.
$upper = 0
$min = [int]::MaxValue
$max = -1
$bad = 0
foreach ($line in $out) {
    $bytes = Get-HexBytes $line
    $sum = 0
    foreach ($x in $bytes) { $sum = ($sum + $x) -band 0xFF }
    if ($sum -ne 0) { $bad++ }
    $len = $bytes[0]
    $type = $bytes[3]
    $addr = (([int]$bytes[1]) -shl 8) -bor [int]$bytes[2]
    if ($type -eq 4) { $upper = (([int]$bytes[4]) -shl 8) -bor [int]$bytes[5] }
    if ($type -eq 0) {
        $a = ($upper * 65536) + $addr
        if ($a -lt $min) { $min = $a }
        if (($a + $len - 1) -gt $max) { $max = $a + $len - 1 }
    }
}
if ($bad -ne 0) { throw "$bad HEX record(s) have a bad checksum" }
if ($max -ge 0x3F800) { throw 'Output reaches page 127 (IEEE), refusing' }

"OK: {0} bytes, range 0x{1:X}..0x{2:X}, checksum errors: {3}" -f (Get-Item $OutHex).Length, $min, $max, $bad
