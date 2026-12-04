param(
    [Parameter(Mandatory)] [string] $Arena,
    [Parameter(Mandatory)] [string] $RegisteredData,
    [Parameter(Mandatory)] [string] $LocalData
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
Copy-Item -Recurse (Join-Path $RegisteredData 'plugins') (Join-Path $folder 'plugins')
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
    Write-Host "Spectator status before match: $([ArenaWindow]::Read($watch))"

    $start = [ArenaWindow]::GetDlgItem($window, 102)
    if ($start -eq [IntPtr]::Zero -or ![ArenaWindow]::IsWindowEnabled($start)) {
        throw 'Start button did not accept the registered contestant'
    }
    [void][ArenaWindow]::SendMessage($window, 0x0111, [IntPtr]102, $start)

    $seen = @{}
    $lastStatus = ""
    $resultFile = $null
    $deadline = (Get-Date).AddSeconds(35)
    do {
        Start-Sleep -Milliseconds 115
        $text = [ArenaWindow]::Read($watch)
        if ($text -ne $lastStatus) {
            $lastStatus = $text
        }
        if ($text -match '第 (\d+) 局\s+([0-9]+\.[0-9]{2}) 秒') {
            $round = $Matches[1]
            if (!$seen.ContainsKey($round)) { $seen[$round] = [Collections.Generic.HashSet[string]]::new() }
            [void]$seen[$round].Add($Matches[2])
        }
        $matchFolder = Join-Path $folder 'matches'
        if (Test-Path $matchFolder) {
            $resultFile = Get-ChildItem $matchFolder -Recurse -Filter result.json | Select-Object -First 1
        }
    } until (($resultFile -and [ArenaWindow]::IsWindowEnabled($start)) -or (Get-Date) -ge $deadline)

    if (!$resultFile) { throw "Desktop match did not save its result. Last status: $lastStatus" }
    foreach ($round in '1','2') {
        if (!$seen.ContainsKey($round) -or $seen[$round].Count -lt 5) {
            throw "Round $round did not display a moving match clock. Last status: $lastStatus"
        }
    }
    $result = Get-Content $resultFile.FullName -Raw | ConvertFrom-Json
    if ($result.games.Count -ne 2 -or ($result.games | Where-Object { $_.applied_ticks -eq 0 -or $_.faults.Where({ $null -ne $_ }).Count -gt 0 })) {
        throw 'Desktop self-match did not complete both games without faults'
    }
    Write-Host "Desktop ran both rounds and displayed $($seen['1'].Count) and $($seen['2'].Count) distinct frame times."
} finally {
    if ($process -and !$process.HasExited) { Stop-Process -Id $process.Id -Force }
    $env:LOCALAPPDATA = $previousLocalData
}
