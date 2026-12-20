# Switches the Steam copy of Space Calibrator to this fork, or back to the original.
# Run it with "INSTALL - double-click me.cmd" or "UNDO - go back to the original.cmd".
param(
    [Parameter(Mandatory = $true)][ValidateSet('Fork', 'Original')][string]$To,
    # These are found automatically. They can be set for testing or unusual setups
    [string]$InstallDir,
    [string]$Package,
    [string]$BackupRoot = (Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'Space Calibrator backup'),
    [string]$ConfigFile = (Join-Path $env:APPDATA 'space-calibrator\config.json')
)
$ErrorActionPreference = 'Stop'
$appId = '3368750'
$exeName = 'SpaceCalibrator.exe'
# not a default above, where Windows PowerShell doesn't know the script's folder yet
if (-not $Package) { $Package = Join-Path (Split-Path -Parent $PSScriptRoot) '01spacecalibrator' }

# The app and the driver are replaced together, so both have to be there
function Test-Install([string]$Dir) {
    (Test-Path -LiteralPath "$Dir\$exeName") -and (Test-Path -LiteralPath "$Dir\bin\win64\driver_01spacecalibrator.dll")
}
# Steam can be anywhere, and can have libraries on several drives
function Find-Install {
    $steam = (Get-ItemProperty 'HKCU:\Software\Valve\Steam' -ErrorAction SilentlyContinue).SteamPath
    if (-not $steam) { $steam = (Get-ItemProperty 'HKLM:\SOFTWARE\WOW6432Node\Valve\Steam' -ErrorAction SilentlyContinue).InstallPath }
    $libraries = @($steam | Where-Object { $_ })
    $list = "$steam\steamapps\libraryfolders.vdf"
    if ($steam -and (Test-Path -LiteralPath $list)) {
        $libraries += [regex]::Matches([IO.File]::ReadAllText($list), '"path"\s+"([^"]+)"') | ForEach-Object { $_.Groups[1].Value.Replace('\\', '\') }
    }
    foreach ($library in $libraries) {
        # not Join-Path, which fails for a drive that isn't connected
        $manifest = "$library\steamapps\appmanifest_$appId.acf"
        if (-not (Test-Path -LiteralPath $manifest)) { continue }
        $name = [regex]::Match([IO.File]::ReadAllText($manifest), '"installdir"\s+"([^"]+)"').Groups[1].Value
        $dir = "$library\steamapps\common\$name"
        if ($name -and (Test-Install $dir)) { return $dir.Replace('/', '\') }
    }
    # SteamVR's own list of drivers
    $paths = Join-Path $env:LOCALAPPDATA 'openvr\openvrpaths.vrpath'
    if (Test-Path -LiteralPath $paths) {
        try { $drivers = @((ConvertFrom-Json ([IO.File]::ReadAllText($paths))).external_drivers) } catch { $drivers = @() }
        foreach ($dir in $drivers) { if ($dir -and (Test-Install $dir)) { return $dir } }
    }
}
function Read-InstallFolder {
    Write-Host "Space Calibrator wasn't found automatically. Choose its folder in the window that opened."
    Write-Host 'In Steam, right-click Space Calibrator and choose Manage > Browse local files to see where it is.'
    Add-Type -AssemblyName System.Windows.Forms
    $dialog = New-Object System.Windows.Forms.FolderBrowserDialog
    $dialog.Description = 'Choose the "01spacecalibrator" folder that has SpaceCalibrator.exe in it'
    $dialog.ShowNewFolderButton = $false
    $owner = New-Object System.Windows.Forms.Form -Property @{ TopMost = $true }
    if ($dialog.ShowDialog($owner) -ne 'OK') { throw 'No folder was chosen. Nothing was changed.' }
    $dialog.SelectedPath
}
function Get-Files([string]$Dir) {
    $full = (Get-Item -LiteralPath $Dir).FullName.TrimEnd('\')
    Get-ChildItem -LiteralPath $full -Recurse -File -Force | Where-Object { $_.Extension -ne '.log' } |
        ForEach-Object { $_.FullName.Substring($full.Length + 1) }
}
function Get-Hash([string]$Path) { (Get-FileHash -LiteralPath $Path -Algorithm SHA256).Hash }
# Looks inside the files, so it also works if they were copied by hand
function Test-Contains([string]$Path, [string]$Text) {
    [Text.Encoding]::GetEncoding(28591).GetString([IO.File]::ReadAllBytes($Path)).Contains($Text)
}
function Copy-Checked([string]$From, [string]$Destination, [string[]]$Files) {
    foreach ($f in $Files) {
        $dest = Join-Path $Destination $f
        New-Item -ItemType Directory -Force (Split-Path -Parent $dest) | Out-Null
        Copy-Item -LiteralPath (Join-Path $From $f) -Destination $dest -Force
        if ((Get-Hash $dest) -ne (Get-Hash (Join-Path $From $f))) { throw "This file wasn't copied correctly: $f" }
    }
}
# The program goes last, so a restore that gets interrupted can simply be run again
function Restore-Original([string]$Backup) {
    $original = @(Get-Files "$Backup\01spacecalibrator")
    Copy-Checked "$Backup\01spacecalibrator" $InstallDir @($original | Where-Object { $_ -ne $exeName })
    $list = "$Backup\fork-files.txt"
    if (Test-Path -LiteralPath $list) {
        foreach ($f in [IO.File]::ReadAllLines($list) | Where-Object { $_ -and $original -notcontains $_ }) {
            $path = Join-Path $InstallDir $f
            if (-not (Test-Path -LiteralPath $path)) { continue }
            Remove-Item -LiteralPath $path -Force
            $dir = Split-Path -Parent $path
            while ($dir.Length -gt $InstallDir.Length -and -not (Get-ChildItem -LiteralPath $dir -Force)) {
                Remove-Item -LiteralPath $dir
                $dir = Split-Path -Parent $dir
            }
        }
    }
    Copy-Checked "$Backup\01spacecalibrator" $InstallDir @($exeName)
}

try {
    if (Get-Process | Where-Object { $_.Name -match '^(vrserver|vrmonitor|vrcompositor|vrdashboard|SpaceCalibrator)$' }) {
        throw 'SteamVR or Space Calibrator is still running. Close it, then try again.'
    }
    if (-not $InstallDir) { $InstallDir = Find-Install }
    if (-not $InstallDir) { $InstallDir = Read-InstallFolder }
    if (-not (Test-Install $InstallDir)) { throw "That folder doesn't have the Steam version of Space Calibrator in it: $InstallDir" }
    $InstallDir = (Get-Item -LiteralPath $InstallDir).FullName.TrimEnd('\')
    Write-Host "Space Calibrator is in $InstallDir"
    $isFork = Test-Contains "$InstallDir\$exeName" 'New quality of life features'
    if (-not $isFork -and (Test-Contains "$InstallDir\bin\win64\driver_01spacecalibrator.dll" 'SpaceCalibratorNova_StationHold')) {
        # a Steam update can replace the app and leave the fork's driver. That mix doesn't work and isn't worth backing up
        throw 'Steam has put back only some of the original files. In Steam, right-click Space Calibrator, choose Properties > Installed Files, and verify the files. After that you have the original. To use the fork, run INSTALL again.'
    }
    # "complete.txt" is written last, so a backup that was interrupted is never used
    $backup = Get-ChildItem -LiteralPath $BackupRoot -Directory -ErrorAction SilentlyContinue |
        Where-Object { Test-Path -LiteralPath "$($_.FullName)\complete.txt" } | Sort-Object Name | Select-Object -Last 1 -ExpandProperty FullName

    if ($To -eq 'Fork') {
        if (-not (Test-Path -LiteralPath "$Package\$exeName")) { throw "The new files are missing. Extract the whole zip first, then run INSTALL from the extracted folder." }
        $files = @(Get-Files $Package)
        if (-not $isFork) {
            $backup = Join-Path $BackupRoot (Get-Date -Format 'yyyy-MM-dd_HH-mm-ss')
            Write-Host "Backing up the original to $backup"
            Copy-Checked $InstallDir "$backup\01spacecalibrator" @(Get-Files $InstallDir)
            if (Test-Path -LiteralPath $ConfigFile) { Copy-Item -LiteralPath $ConfigFile -Destination "$backup\config.json" }
            [IO.File]::WriteAllLines("$backup\fork-files.txt", [string[]]$files)
            [IO.File]::WriteAllText("$backup\complete.txt", 'This backup is complete. UNDO uses the newest one.')
        }
        elseif ($backup) {
            # a newer version of the fork can have more files
            $known = @([IO.File]::ReadAllLines("$backup\fork-files.txt")) + $files | Select-Object -Unique
            [IO.File]::WriteAllLines("$backup\fork-files.txt", [string[]]$known)
        }
        Write-Host 'Copying the new files'
        try {
            # The program goes first, so an interrupted install is never mistaken for the original
            Copy-Checked $Package $InstallDir (@($exeName) + @($files | Where-Object { $_ -ne $exeName }))
        }
        catch {
            $problem = $_.Exception.Message
            if ($isFork) { throw "$problem The update didn't finish. Run INSTALL again before starting SteamVR." }
            try { Restore-Original $backup } catch { throw "$problem Putting the original back didn't work either. Run UNDO before starting SteamVR." }
            throw "$problem The original was put back."
        }
        Write-Host "`nDone. The fork is installed. Start SteamVR, open Space Calibrator and calibrate once." -ForegroundColor Green
        if (-not $isFork) { Write-Host 'To go back, double-click "UNDO - go back to the original".' }
        $runtime = Get-ItemProperty 'HKLM:\SOFTWARE\Microsoft\VisualStudio\14.0\VC\Runtimes\x64' -ErrorAction SilentlyContinue
        if (-not $runtime -or $runtime.Installed -ne 1) {
            Write-Host "`nYou also need the Visual C++ Redistributable: https://aka.ms/vs/17/release/vc_redist.x64.exe" -ForegroundColor Yellow
        }
    }
    else {
        if (-not $isFork) {
            Write-Host "`nThe original Space Calibrator is already installed. Nothing was changed." -ForegroundColor Green
            exit 0
        }
        if (-not $backup) {
            throw "There's no backup in $BackupRoot. To get the original back, right-click Space Calibrator in Steam, choose Properties > Installed Files, and verify the files."
        }
        Write-Host "Putting back the original from $backup"
        try { Restore-Original $backup } catch { throw "$($_.Exception.Message) The restore didn't finish. Run UNDO again before starting SteamVR." }
        if (Test-Path -LiteralPath "$backup\config.json") {
            if (Test-Path -LiteralPath $ConfigFile) { Copy-Item -LiteralPath $ConfigFile -Destination "$backup\config-from-fork.json" -Force }
            New-Item -ItemType Directory -Force (Split-Path -Parent $ConfigFile) | Out-Null
            Copy-Item -LiteralPath "$backup\config.json" -Destination $ConfigFile -Force
        }
        Write-Host "`nDone. The original Space Calibrator is back. The backup was kept." -ForegroundColor Green
    }
    exit 0
}
catch {
    Write-Host "`n$($_.Exception.Message)" -ForegroundColor Red
    exit 1
}
