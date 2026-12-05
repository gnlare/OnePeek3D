# Downloads third-party dependencies into ./third_party
#   GLFW 3.4 (prebuilt, VS2022 /MT static lib), ufbx (ufbx.c/.h), stb_easy_font.h
$ErrorActionPreference = 'Stop'
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12

$root = $PSScriptRoot
$tp   = Join-Path $root 'third_party'
$tmp  = Join-Path $env:TEMP 'view3d_deps'
New-Item -ItemType Directory -Force "$tp\glfw\lib", "$tp\ufbx", "$tp\stb", $tmp | Out-Null

Write-Host '[1/3] GLFW 3.4 ...'
$zip = Join-Path $tmp 'glfw.zip'
Invoke-WebRequest -Uri 'https://github.com/glfw/glfw/releases/download/3.4/glfw-3.4.bin.WIN64.zip' -OutFile $zip
Expand-Archive -Path $zip -DestinationPath $tmp -Force
$g = Join-Path $tmp 'glfw-3.4.bin.WIN64'
Copy-Item "$g\include" "$tp\glfw" -Recurse -Force
Copy-Item "$g\lib-vc2022\glfw3_mt.lib" "$tp\glfw\lib\glfw3_mt.lib" -Force

Write-Host '[2/3] ufbx ...'
Invoke-WebRequest -Uri 'https://raw.githubusercontent.com/ufbx/ufbx/master/ufbx.c' -OutFile "$tp\ufbx\ufbx.c"
Invoke-WebRequest -Uri 'https://raw.githubusercontent.com/ufbx/ufbx/master/ufbx.h' -OutFile "$tp\ufbx\ufbx.h"

Write-Host '[3/3] stb_easy_font ...'
Invoke-WebRequest -Uri 'https://raw.githubusercontent.com/nothings/stb/master/stb_easy_font.h' -OutFile "$tp\stb\stb_easy_font.h"

Remove-Item $tmp -Recurse -Force -ErrorAction SilentlyContinue
Write-Host 'Done. Open OnePeek3D.sln and build (x64).'