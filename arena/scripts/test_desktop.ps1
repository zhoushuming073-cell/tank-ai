param(
    [Parameter(Mandatory)] [string] $Arena,
    [Parameter(Mandatory)] [string] $RegisteredData,
    [Parameter(Mandatory)] [string] $LocalData,
    [switch] $FreeForAll,
    [string] $Screenshot
)

$ErrorActionPreference = 'Stop'

Add-Type @'
using System;
using System.Runtime.InteropServices;
using System.Text;

public static class ArenaWindow {
    [DllImport("user32.dll")]
    public static extern IntPtr GetDlgItem(IntPtr parent, int id);

    [DllImport("user32.dll")]
    public static extern bool IsWindowEnabled(IntPtr window);

    [StructLayout(LayoutKind.Sequential)]
    public struct ClientRect {
        public int Left, Top, Right, Bottom;
    }

    [DllImport("user32.dll")]
    public static extern bool GetClientRect(IntPtr window, out ClientRect bounds);

    [DllImport("user32.dll")]
    public static extern bool PrintWindow(IntPtr window, IntPtr dc, uint flags);

    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    public static extern IntPtr FindWindowEx(IntPtr parent, IntPtr after, string kind, string text);

    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    public static extern IntPtr SendMessage(IntPtr window, uint message, IntPtr arg, IntPtr data);

    [DllImport("user32.dll", CharSet = CharSet.Unicode, EntryPoint = "SendMessageW")]
    private static extern IntPtr ReadMessage(IntPtr window, uint message, IntPtr count, StringBuilder text);

    public static string Read(IntPtr window) {
        var text = new StringBuilder(512);
        ReadMessage(window, 0x000D, (IntPtr)text.Capacity, text);
        return text.ToString();
    }
}
'@

$folder = Join-Path $LocalData 'TankAIArena'
New-Item -ItemType Directory -Force $folder | Out-Null
if ($FreeForAll) {
    @'
import hashlib, io, json, pathlib, sys, zipfile

data, dest = map(pathlib.Path, sys.argv[1:])
source = next((data / "plugins").glob("*/*/package.zip"))
with zipfile.ZipFile(source) as archive:
    contents = {name: archive.read(name) for name in archive.namelist()}
    original = json.loads(contents.pop("manifest.json"))
for index in range(1, 11):
    manifest = dict(original, id=f"smoke-tank-{index:02}", name=f"Smoke Tank {index:02}")
    version = dest / "plugins" / manifest["id"] / manifest["version"]
    version.mkdir(parents=True)
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w", zipfile.ZIP_DEFLATED) as package:
        package.writestr("manifest.json", json.dumps(manifest))
        for name, content in contents.items():
            package.writestr(name, content)
    blob = buffer.getvalue()
    (version / "package.zip").write_bytes(blob)
    (version / "plugin.json").write_text(
        json.dumps({"manifest": manifest, "sha256": hashlib.sha256(blob).hexdigest()}),
        encoding="utf-8",
    )
'@ | python - $RegisteredData $folder
    if ($LASTEXITCODE -ne 0) { throw 'Failed to prepare ten contestant fixtures' }
} else {
    Copy-Item -Recurse (Join-Path $RegisteredData 'plugins') (Join-Path $folder 'plugins')
}
$previousLocalData = $env:LOCALAPPDATA
$process = $null
try {
    $env:LOCALAPPDATA = $LocalData
    $process = Start-Process -FilePath $Arena -PassThru
    $deadline = (Get-Date).AddSeconds(20)
    do {
        Start-Sleep -Milliseconds 125
        $process.Refresh()
        if ($process.HasExited) { throw "Desktop exited with $($process.ExitCode)" }
        $window = $process.MainWindowHandle
    } until ($window -ne [IntPtr]::Zero -or (Get-Date) -ge $deadline)
    if ($window -eq [IntPtr]::Zero) { throw 'Arena desktop window did not open' }

    $battlefield = [ArenaWindow]::FindWindowEx($window, [IntPtr]::Zero, 'TankArenaBattlefield', $null)
    if ($battlefield -eq [IntPtr]::Zero) { throw 'Battlefield canvas missing' }

    $watch = [ArenaWindow]::GetDlgItem($window, 107)
    if ($watch -eq [IntPtr]::Zero) { throw 'Live spectator status missing' }
    $client = [ArenaWindow+ClientRect]::new()
    if (![ArenaWindow]::GetClientRect($window, [ref]$client)) { throw 'Cannot measure Arena window' }
    function Click-Console($x, $y) {
        [void][ArenaWindow]::SendMessage($window, 0x0202, [IntPtr]::Zero, [IntPtr](($y -shl 16) -bor $x))
    }
    if (!$FreeForAll) { Click-Console ($client.Right - 70) 74 }

    $start = [ArenaWindow]::GetDlgItem($window, 102)
    if ($start -eq [IntPtr]::Zero -or ![ArenaWindow]::IsWindowEnabled($start)) {
        throw 'Start button did not accept the registered contestant'
    }
    [void][ArenaWindow]::SendMessage($window, 0x0111, [IntPtr]102, $start)

    $seen = @{}
    $captured = $false
    $lastStatus = ""
    $deadline = (Get-Date).AddSeconds(30)
    do {
        Start-Sleep -Milliseconds 115
        $text = [ArenaWindow]::Read($watch)
        $lastStatus = $text
        if ($FreeForAll -and $text -match '同图混战\s+([0-9]+\.[0-9]{2}) 秒\s+存活 (\d+)/10') {
            if (!$seen.ContainsKey('ffa')) { $seen['ffa'] = [Collections.Generic.HashSet[string]]::new() }
            [void]$seen['ffa'].Add($Matches[1])
            if ($Screenshot -and !$captured -and [double]::Parse($Matches[1], [cultureinfo]::InvariantCulture) -ge 3.0) {
                $bounds = [ArenaWindow+ClientRect]::new()
                if (![ArenaWindow]::GetClientRect($battlefield, [ref]$bounds)) { throw 'Cannot measure the battlefield canvas' }
                $bitmap = [System.Drawing.Bitmap]::new($bounds.Right, $bounds.Bottom)
                $graphics = [System.Drawing.Graphics]::FromImage($bitmap)
                try {
                    $dc = $graphics.GetHdc()
                    try {
                        if (![ArenaWindow]::PrintWindow($battlefield, $dc, 1)) { throw 'Cannot capture the live battlefield' }
                    } finally {
                        $graphics.ReleaseHdc($dc)
                    }
                    $pixel = $bitmap.GetPixel(6, 6)
                    if ($pixel.R -ne 234 -or $pixel.G -ne 234 -or $pixel.B -ne 234) {
                        throw "Battlefield expected #EAEAEA at the edge. Got $pixel"
                    }
                    $hasWall = $false
                    for ($y = 16; $y -lt $bounds.Bottom - 45 -and !$hasWall; $y += 3) {
                        for ($x = 16; $x -lt $bounds.Right - 16; $x += 3) {
                            $ink = $bitmap.GetPixel($x, $y)
                            if ($ink.R -eq 43 -and $ink.G -eq 43 -and $ink.B -eq 43) {
                                $hasWall = $true
                                break
                            }
                        }
                    }
                    if (!$hasWall) { throw 'Battlefield capture lacks the maze strokes' }
                    $bitmap.Save($Screenshot, [System.Drawing.Imaging.ImageFormat]::Png)
                    $captured = $true
                } finally {
                    $graphics.Dispose()
                    $bitmap.Dispose()
                }
            }
        }
        if (!$FreeForAll -and $text -match '第 (\d+) 局\s+([0-9]+\.[0-9]{2}) 秒') {
            $round = $Matches[1]
            if (!$seen.ContainsKey($round)) { $seen[$round] = [Collections.Generic.HashSet[string]]::new() }
            [void]$seen[$round].Add($Matches[2])
        }
        $modeKey = if ($FreeForAll) { 'ffa' } else { '1' }
        $ready = $seen.ContainsKey($modeKey) -and $seen[$modeKey].Count -ge 5 -and (!$Screenshot -or $captured)
    } until ($ready -or (Get-Date) -ge $deadline)

    if (!$ready) { throw "Live match did not display enough frames. Last status: $lastStatus" }
    if (![ArenaWindow]::IsWindowEnabled($start)) {
        Click-Console ($client.Right - 70) 118
        $deadline = (Get-Date).AddSeconds(12)
        while (![ArenaWindow]::IsWindowEnabled($start) -and (Get-Date) -lt $deadline) {
            Start-Sleep -Milliseconds 100
        }
    }
    if (![ArenaWindow]::IsWindowEnabled($start)) { throw 'Stop did not return the console to idle' }
    Write-Host "Desktop displayed $($seen[$modeKey].Count) distinct frame times and returned to idle."
} finally {
    if ($process -and !$process.HasExited) { Stop-Process -Id $process.Id -Force }
    $env:LOCALAPPDATA = $previousLocalData
}
