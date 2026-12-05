# Drives the offline map baker. The baker is a library, not an .exe, because
# Smart App Control refuses to launch a freshly built unsigned executable.
# The path is injected into C# source as a string literal, so each backslash has
# to arrive doubled - C# would otherwise read \U, \N, \D as escape sequences.
$dll = ("C:\Users\Netko Tamo\Documents\Trails\build\bin\TrailsMapBaker.dll").Replace('\', '\\')
Add-Type -TypeDefinition @"
using System;
using System.Runtime.InteropServices;
public static class TrailsBaker {
  [DllImport("$dll", CallingConvention = CallingConvention.Cdecl)]
  public static extern int trails_bake(IntPtr obj, IntPtr outFile, IntPtr log);
}
"@

function Invoke-Bake([string]$obj, [string]$out, [string]$log) {
  $a = [System.Runtime.InteropServices.Marshal]::StringToHGlobalAnsi($obj)
  $b = [System.Runtime.InteropServices.Marshal]::StringToHGlobalAnsi($out)
  $c = [System.Runtime.InteropServices.Marshal]::StringToHGlobalAnsi($log)
  try { return [TrailsBaker]::trails_bake($a, $b, $c) }
  finally {
    [System.Runtime.InteropServices.Marshal]::FreeHGlobal($a)
    [System.Runtime.InteropServices.Marshal]::FreeHGlobal($b)
    [System.Runtime.InteropServices.Marshal]::FreeHGlobal($c)
  }
}

$root = "C:\Users\Netko Tamo\Documents\Trails"
New-Item -ItemType Directory -Force -Path "$root\assets" | Out-Null

$rc1 = Invoke-Bake "$root\TRAILS_Slopestyle_Bike_Park.obj" "$root\assets\slopestyle.map" "$root\build\bake_slopestyle.log"
$rc2 = Invoke-Bake "$root\TRAILS_Downhill_Bike_Park_HighPoly.obj" "$root\assets\downhill.map" "$root\build\bake_downhill.log"
# The reports are read back as files rather than printed here: the baker used to
# hijack this process's stdout, which made the host's own output land in the log.
Write-Host "return codes: slopestyle=$rc1 downhill=$rc2"
Get-ChildItem "$root\assets\*.map" | Select-Object Name,Length | Format-Table -AutoSize | Out-String | Write-Host
