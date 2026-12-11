# Wireless firmware update for bridge_standalone over Bluetooth Classic ("E46 OBDII").
# Laptop must be paired with "E46 OBDII" (outgoing BT COM port, COM5 on this laptop).
# Engine OFF (ignition on). Close any OBD app on the head unit first (only one Bluetooth serial client at a time).
# Usage:  powershell -ExecutionPolicy Bypass -File ota_flash.ps1 [-Port COM5] [-Bin <path to .bin>]
param(
  [string]$Port = 'COM5',
  [string]$Bin = "$PSScriptRoot\build\esp32.esp32.esp32\bridge_standalone.ino.bin"
)
$ErrorActionPreference = 'Stop'
$Key = 'CHANGE_ME_RANDOM_16'          # must match OTA_KEY in bridge_standalone.ino
$Chunk = 504                       # must match OTA_CHUNK

$data = [IO.File]::ReadAllBytes($Bin)
$md5 = ([BitConverter]::ToString([Security.Cryptography.MD5]::Create().ComputeHash($data)) -replace '-', '').ToLower()
Write-Host "Firmware: $Bin ($($data.Length) bytes, md5 $md5)"
Write-Host "Opening $Port (Bluetooth connect can take ~10 s)..."

$sp = New-Object IO.Ports.SerialPort $Port, 115200
$sp.ReadTimeout = 20000; $sp.WriteTimeout = 20000; $sp.NewLine = "`n"
$sp.Open()
Start-Sleep -Milliseconds 800
$sp.DiscardInBuffer()

function Read-Reply {
  while ($true) {
    $l = $sp.ReadLine().Trim([char]13, [char]10, ' ', '>')
    if ($l -match '^(OTA |K$)') { return $l }
  }
}

try {
  $sp.Write("`r#OTA $Key $($data.Length) $md5`r")
  $r = Read-Reply
  if ($r -ne 'OTA READY') { throw "Board said: $r" }
  $sw = [Diagnostics.Stopwatch]::StartNew()
  for ($off = 0; $off -lt $data.Length; $off += $Chunk) {
    $n = [Math]::Min($Chunk, $data.Length - $off)
    $sp.Write($data, $off, $n)
    $r = Read-Reply
    if ($r -ne 'K') { throw "Board said: $r" }
    if ((($off / $Chunk) % 100) -eq 0) {
      $pct = [int](100 * ($off + $n) / $data.Length)
      Write-Progress -Activity 'Flashing E46 bridge over Bluetooth' -Status "$pct %  ($([int]$sw.Elapsed.TotalSeconds) s)" -PercentComplete $pct
    }
  }
  Write-Progress -Activity 'Flashing E46 bridge over Bluetooth' -Completed
  $r = Read-Reply
  Write-Host $r
  if ($r -notlike 'OTA OK*') { throw "Update failed, the old firmware is still running" }
  Write-Host "Done in $([int]$sw.Elapsed.TotalSeconds) s. The board reboots (exhaust self-test CLOSE-OPEN-CLOSE)."
} finally {
  $sp.Close()
}
