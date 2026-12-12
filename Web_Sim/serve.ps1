param([int]$Port = 8787, [switch]$OpenBrowser)
$ErrorActionPreference = 'Stop'
$dashboardRoot = [System.IO.Path]::GetFullPath($PSScriptRoot)
$listener = New-Object System.Net.Sockets.TcpListener([System.Net.IPAddress]::Loopback, $Port)
$listener.Start()
Write-Host "Robot dashboard: http://localhost:$Port/"
Write-Host 'Keep this window open. Ctrl+C to stop.'
if ($OpenBrowser) { Start-Process "http://localhost:$Port/" }
try {
 while ($true) {
  $client = $listener.AcceptTcpClient()
  try {
   $client.ReceiveTimeout = 3000
   $stream = $client.GetStream()
   $reader = New-Object System.IO.StreamReader($stream, [System.Text.Encoding]::ASCII, $false, 1024, $true)
   $request = $reader.ReadLine()
   if (-not $request) { continue }
   do { $header = $reader.ReadLine() } while ($header)
   $parts = $request.Split(' ')
   $relative = [System.Uri]::UnescapeDataString(($parts[1].Split('?')[0])).TrimStart('/')
   if (-not $relative) { $relative = 'index.html' }
   $target = [System.IO.Path]::GetFullPath((Join-Path $dashboardRoot $relative))
   $allowed = $target.StartsWith($dashboardRoot + [System.IO.Path]::DirectorySeparatorChar, [System.StringComparison]::OrdinalIgnoreCase)
   $mime = @{'.html'='text/html; charset=utf-8';'.js'='text/javascript; charset=utf-8';'.css'='text/css; charset=utf-8';'.ico'='image/x-icon';'.png'='image/png';'.jpg'='image/jpeg'}
   $extension = [System.IO.Path]::GetExtension($target)
   if ($parts[0] -eq 'GET' -and $allowed -and $mime.ContainsKey($extension) -and [System.IO.File]::Exists($target)) {
    $body = [System.IO.File]::ReadAllBytes($target)
    $responseHeader = "HTTP/1.1 200 OK`r`nContent-Type: $($mime[$extension])`r`nContent-Length: $($body.Length)`r`nCache-Control: no-store`r`nConnection: close`r`nX-Content-Type-Options: nosniff`r`n`r`n"
   } else {
    $body = [System.Text.Encoding]::UTF8.GetBytes('Not found')
    $responseHeader = "HTTP/1.1 404 Not Found`r`nContent-Length: $($body.Length)`r`nConnection: close`r`n`r`n"
   }
   $bytes = [System.Text.Encoding]::ASCII.GetBytes($responseHeader)
   $stream.Write($bytes,0,$bytes.Length)
   $stream.Write($body,0,$body.Length)
   $reader.Dispose()
  } catch { Write-Warning $_.Exception.Message }
  finally { $client.Close() }
 }
} finally { $listener.Stop() }
