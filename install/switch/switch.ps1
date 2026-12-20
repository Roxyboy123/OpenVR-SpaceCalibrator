# Switches the Steam copy of Space Calibrator to this fork, or back to the original.
# Run it with "INSTALL - double-click me.cmd" or "UNDO - go back to the original.cmd".
# Ends with 0 if it worked and 2 if it didn't. Anything else means that Windows didn't run it
param(
    [Parameter(Mandatory = $true)][ValidateSet('Fork', 'Original')][string]$To,
    # These are found automatically. They can be set for testing or unusual setups
    [string]$InstallDir,
    [string]$Package,
    [string[]]$BackupRoots,
    [string]$ConfigFile,
    [string]$LogFile,
    [int]$WaitSeconds = 900
)
$ErrorActionPreference = 'Stop'
$appId = '3368750'
$exeName = 'SpaceCalibrator.exe'
$driverName = 'bin\win64\driver_01spacecalibrator.dll'

# Shows a line and keeps it in the log. A log that can't be written never stops the install
function Write-Log([string]$Text) {
    if (-not $LogFile) { return }
    try {
        New-Item -ItemType Directory -Force (Split-Path -Parent $LogFile) | Out-Null
        $old = Get-Item -LiteralPath $LogFile -ErrorAction SilentlyContinue
        if ($old -and $old.Length -gt 500000) { Remove-Item -LiteralPath $LogFile }
        [IO.File]::AppendAllText($LogFile, "$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') $Text`r`n")
    }
    catch { }
}
function Write-Line([string]$Text) { Write-Host $Text; Write-Log $Text }
function Write-Result([bool]$Worked, [string]$Title, [string[]]$Lines) {
    $color = if ($Worked) { 'Green' } else { 'Red' }
    $bar = '=' * 60
    Write-Host "`n$bar`n  $Title`n$bar" -ForegroundColor $color
    Write-Log "RESULT: $Title"
    foreach ($line in $Lines | Where-Object { $_ }) { Write-Host "`n$line"; Write-Log $line }
}

# The app and the driver are replaced together, so both have to be there
function Test-Install([string]$Dir) {
    (Test-Path -LiteralPath "$Dir\$exeName") -and (Test-Path -LiteralPath "$Dir\$driverName")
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
    $paths = "$env:LOCALAPPDATA\openvr\openvrpaths.vrpath"
    if (Test-Path -LiteralPath $paths) {
        try { $drivers = @((ConvertFrom-Json ([IO.File]::ReadAllText($paths))).external_drivers) } catch { $drivers = @() }
        foreach ($dir in $drivers) { if ($dir -and (Test-Install $dir)) { return $dir } }
    }
}
function Read-InstallFolder {
    Write-Line "Space Calibrator wasn't found automatically. Choose its folder in the window that opened."
    Write-Line 'In Steam, right-click Space Calibrator and choose Manage > Browse local files to see where it is.'
    Add-Type -AssemblyName System.Windows.Forms
    $dialog = New-Object System.Windows.Forms.FolderBrowserDialog
    $dialog.Description = 'Choose the "01spacecalibrator" folder that has SpaceCalibrator.exe in it'
    $dialog.ShowNewFolderButton = $false
    $owner = New-Object System.Windows.Forms.Form -Property @{ TopMost = $true }
    if ($dialog.ShowDialog($owner) -ne 'OK') { throw 'No folder was chosen. Nothing was changed. If you only have SteamVR, install Space Calibrator from Steam first.' }
    $dialog.SelectedPath
}
function Get-Running {
    @(Get-Process | Where-Object { $_.Name -match '^(vrserver|vrmonitor|vrcompositor|vrdashboard|SpaceCalibrator)$' } | Select-Object -ExpandProperty Name -Unique)
}
# SteamVR keeps running for a while after its window closes
function Wait-Closed {
    $running = Get-Running
    if (-not $running) { return }
    Write-Log "Still running: $($running -join ', ')"
    Write-Host "`nSteamVR or Space Calibrator is still open. Please close it." -ForegroundColor Yellow
    Write-Host 'This carries on by itself once it has closed. To cancel, close this window.'
    $end = (Get-Date).AddSeconds($WaitSeconds)
    while (Get-Running) {
        if ((Get-Date) -gt $end) { throw 'SteamVR or Space Calibrator is still open, so nothing was changed. Close it, then try again.' }
        Start-Sleep -Milliseconds 500
    }
    Start-Sleep -Seconds 1
    Write-Line 'It has closed. Carrying on.'
}
function Get-Files([string]$Dir) {
    $full = (Get-Item -LiteralPath $Dir).FullName.TrimEnd('\')
    Get-ChildItem -LiteralPath $full -Recurse -File -Force | Where-Object { $_.Extension -ne '.log' } |
        ForEach-Object { $_.FullName.Substring($full.Length + 1) }
}
function Get-Hash([string]$Path) { (Get-FileHash -LiteralPath $Path -Algorithm SHA256).Hash }
function Test-Same([string]$A, [string]$B) { (Test-Path -LiteralPath $A) -and (Test-Path -LiteralPath $B) -and (Get-Hash $A) -eq (Get-Hash $B) }
# Looks inside the files, so it also works if they were copied by hand
function Read-Binary([string]$Path) { [Text.Encoding]::GetEncoding(28591).GetString([IO.File]::ReadAllBytes($Path)) }
function Get-ForkVersion([string]$Text) { [regex]::Match($Text, 'v\d+\.\d+\.\d+-beta-\d+').Value }
# Files that are already right are left alone
function Copy-Checked([string]$From, [string]$Destination, [string[]]$Files) {
    foreach ($f in $Files) {
        $source = "$From\$f"; $dest = "$Destination\$f"
        if (Test-Same $source $dest) { continue }
        New-Item -ItemType Directory -Force (Split-Path -Parent $dest) | Out-Null
        Copy-Item -LiteralPath $source -Destination $dest -Force
        if (-not (Test-Same $source $dest)) { throw "This file wasn't copied correctly: $f" }
    }
}
# Finds out before anything is changed whether the files can be replaced
function Assert-Writable([string[]]$Files) {
    $at = $InstallDir
    try {
        foreach ($dir in $InstallDir, "$InstallDir\bin\win64") {
            $at = "$dir\spacecal-install-test.tmp"
            [IO.File]::WriteAllText($at, 'test')
            Remove-Item -LiteralPath $at -Force
        }
        foreach ($f in $Files) {
            $at = "$InstallDir\$f"
            $item = Get-Item -LiteralPath $at -Force -ErrorAction SilentlyContinue
            if (-not $item -or $item.IsReadOnly) { continue } # new files, and ones that copying can still replace
            [IO.File]::Open($at, 'Open', 'ReadWrite', 'Read').Close()
        }
    }
    catch {
        Write-Log "Can't write to ${at}: $($_.Exception.Message)"
        $denied = $false
        for ($e = $_.Exception; $e; $e = $e.InnerException) { if ($e -is [UnauthorizedAccessException]) { $denied = $true } }
        if ($denied) {
            throw "Windows or your antivirus doesn't allow changes in Space Calibrator's folder. Nothing was changed.`n`nRight-click the file you just ran and choose `"Run as administrator`". If that doesn't help, check your antivirus for a blocked file.`n`nThe folder is $InstallDir"
        }
        throw "Another program is using this file: $at`nNothing was changed. Restart your PC, then try again before you start SteamVR."
    }
}
# The first of the folders that can be written to. Windows can block Documents
function Get-BackupRoot {
    foreach ($root in $BackupRoots) {
        try {
            New-Item -ItemType Directory -Force $root | Out-Null
            [IO.File]::WriteAllText("$root\test.tmp", 'test')
            Remove-Item -LiteralPath "$root\test.tmp" -Force
            return $root
        }
        catch { Write-Log "Can't keep a backup in ${root}: $($_.Exception.Message)" }
    }
    throw "Couldn't make a backup of the original, so nothing was changed. Windows or your antivirus doesn't allow new files in: $($BackupRoots -join ', ')"
}
# The program goes last, so a restore that gets interrupted can simply be run again
function Restore-Original([string]$Backup) {
    $original = @(Get-Files "$Backup\01spacecalibrator")
    Copy-Checked "$Backup\01spacecalibrator" $InstallDir @($original | Where-Object { $_ -ne $exeName })
    $list = "$Backup\fork-files.txt"
    if (Test-Path -LiteralPath $list) {
        foreach ($f in [IO.File]::ReadAllLines($list) | Where-Object { $_ -and $original -notcontains $_ }) {
            $path = "$InstallDir\$f"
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

$verify = 'In Steam, right-click Space Calibrator, choose Properties > Installed Files, and verify the files.'
try {
    if ($ExecutionContext.SessionState.LanguageMode -ne 'FullLanguage') {
        throw 'A Windows security setting on this PC limits what scripts can do, so this can''t run. Nothing was changed. You can still do it by hand. The steps are in "READ ME FIRST".'
    }
    # not defaults above, where an empty folder would end it before it can explain anything
    if (-not $Package) { $Package = Join-Path (Split-Path -Parent $PSScriptRoot) '01spacecalibrator' }
    $settings = "$([Environment]::GetFolderPath('ApplicationData'))\space-calibrator"
    if (-not $ConfigFile) { $ConfigFile = "$settings\config.json" }
    if (-not $LogFile) { $LogFile = "$settings\logs\install.log" }
    if (-not $BackupRoots) {
        $BackupRoots = @([Environment]::GetFolderPath('MyDocuments'), $env:USERPROFILE, $env:LOCALAPPDATA) | Where-Object { $_ } | ForEach-Object { "$($_.TrimEnd('\'))\Space Calibrator backup" }
    }
    Write-Log "---- $To, from $PSScriptRoot, Windows $([Environment]::OSVersion.Version), PowerShell $($PSVersionTable.PSVersion)"

    if ($To -eq 'Fork' -and -not (Test-Path -LiteralPath "$Package\$exeName")) {
        throw 'The new files are missing. Extract the whole zip first, then run INSTALL from the extracted folder. If you did, your antivirus may have removed them.'
    }
    if (-not $InstallDir) { $InstallDir = Find-Install }
    if (-not $InstallDir) { $InstallDir = Read-InstallFolder }
    if (-not (Test-Install $InstallDir)) { throw "That folder doesn't have the Steam version of Space Calibrator in it: $InstallDir`n`nInstall Space Calibrator from Steam first. If you have it, its files are incomplete. $verify" }
    $InstallDir = (Get-Item -LiteralPath $InstallDir).FullName.TrimEnd('\')
    Write-Line "Space Calibrator is in $InstallDir"
    Wait-Closed

    $program = Read-Binary "$InstallDir\$exeName"
    # every public version has its version number in it, and the original's doesn't end in a number. The sentence is for older builds
    $isFork = [bool](Get-ForkVersion $program) -or $program.Contains('New quality of life features')
    $had = if ($isFork) { Get-ForkVersion $program } else { 'the original' }
    Write-Log "Installed now: $(if ($had) { $had } else { 'the fork, unknown version' })"
    if (-not $isFork -and (Read-Binary "$InstallDir\$driverName").Contains('SpaceCalibratorNova_StationHold')) {
        # a Steam update can replace the app and leave the fork's driver. That mix doesn't work and isn't worth backing up
        throw "Only some of the files here are the original ones. A Steam update can cause that, or copying only some files by hand. $verify After that you have the original. To use the fork, run INSTALL again."
    }
    # "complete.txt" is written last, so a backup that was interrupted is never used
    $backup = $BackupRoots | ForEach-Object { Get-ChildItem -LiteralPath $_ -Directory -ErrorAction SilentlyContinue } |
        Where-Object { Test-Path -LiteralPath "$($_.FullName)\complete.txt" } | Sort-Object Name | Select-Object -Last 1 -ExpandProperty FullName
    Write-Log "Backup: $(if ($backup) { $backup } else { 'none' })"

    if ($To -eq 'Fork') {
        $files = @(Get-Files $Package)
        $version = Get-ForkVersion (Read-Binary "$Package\$exeName")
        $undo = if ($isFork -and -not $backup) { "There's no backup of the original, which is normal if the files were copied by hand. UNDO won't work. To go back, see `"GOING BACK BY HAND`" in READ ME FIRST." }
                else { 'To go back, double-click "UNDO - go back to the original".' }
        if (-not @($files | Where-Object { -not (Test-Same "$Package\$_" "$InstallDir\$_") })) {
            Write-Result $true "YOU ALREADY HAVE THIS VERSION: $version" 'Everything is in place, so nothing had to be changed. You can start SteamVR.', $undo
        }
        else {
            Assert-Writable $files
            if (-not $isFork) {
                $backup = "$(Get-BackupRoot)\$(Get-Date -Format 'yyyy-MM-dd_HH-mm-ss')"
                Write-Line "Backing up the original to $backup"
                Copy-Checked $InstallDir "$backup\01spacecalibrator" @(Get-Files $InstallDir)
                if (Test-Path -LiteralPath $ConfigFile) { Copy-Item -LiteralPath $ConfigFile -Destination "$backup\config.json" }
                [IO.File]::WriteAllLines("$backup\fork-files.txt", [string[]]$files)
                [IO.File]::WriteAllText("$backup\complete.txt", 'This backup is complete. UNDO uses the newest one.')
            }
            elseif ($backup) {
                # a newer version of the fork can have more files
                try {
                    $known = @([IO.File]::ReadAllLines("$backup\fork-files.txt")) + $files | Select-Object -Unique
                    [IO.File]::WriteAllLines("$backup\fork-files.txt", [string[]]$known)
                }
                catch { Write-Log "Couldn't update the list of files: $($_.Exception.Message)" }
            }
            Write-Line 'Copying the new files'
            try {
                # The program goes first, so an interrupted install is never mistaken for the original
                Copy-Checked $Package $InstallDir (@($exeName) + @($files | Where-Object { $_ -ne $exeName }))
            }
            catch {
                $problem = $_.Exception.Message
                if ($isFork) { throw "$problem`n`nThe update didn't finish. Run INSTALL again before you start SteamVR." }
                try { Restore-Original $backup } catch { throw "$problem`n`nPutting the original back didn't work either. Restart your PC and run UNDO before you start SteamVR." }
                throw "$problem`n`nThe original was put back, so nothing has changed."
            }
            if ($isFork) {
                Write-Result $true "IT WORKED: updated to $version" $(if ($had -and $had -ne $version) { "You had $had." }), 'Your settings and calibration were kept. You can start SteamVR.', $undo
            }
            else {
                Write-Result $true "IT WORKED: $version is installed" 'Start SteamVR, open Space Calibrator and calibrate once.', $undo
            }
        }
        $runtime = Get-ItemProperty 'HKLM:\SOFTWARE\Microsoft\VisualStudio\14.0\VC\Runtimes\x64' -ErrorAction SilentlyContinue
        if (-not $runtime -or $runtime.Installed -ne 1) {
            Write-Host "`nOne more thing: you also need the Visual C++ Redistributable, or it won't start:`nhttps://aka.ms/vs/17/release/vc_redist.x64.exe" -ForegroundColor Yellow
            Write-Log 'The Visual C++ Redistributable is missing'
        }
    }
    elseif (-not $isFork) {
        Write-Result $true 'YOU ALREADY HAVE THE ORIGINAL' 'Nothing was changed.'
    }
    else {
        if (-not $backup) {
            throw "There's no backup of the original, which is normal if the files were copied by hand. Nothing was changed.`n`nTo get the original back, follow `"GOING BACK BY HAND`" in READ ME FIRST."
        }
        Assert-Writable @(Get-Files "$backup\01spacecalibrator")
        Write-Line "Putting back the original from $backup"
        try { Restore-Original $backup } catch { throw "$($_.Exception.Message)`n`nIt didn't finish. Run UNDO again before you start SteamVR." }
        if (Test-Path -LiteralPath "$backup\config.json") {
            if (Test-Path -LiteralPath $ConfigFile) { Copy-Item -LiteralPath $ConfigFile -Destination "$backup\config-from-fork.json" -Force }
            New-Item -ItemType Directory -Force (Split-Path -Parent $ConfigFile) | Out-Null
            Copy-Item -LiteralPath "$backup\config.json" -Destination $ConfigFile -Force
        }
        Write-Result $true 'IT WORKED: the original is back' 'The backup was kept.'
    }
    exit 0
}
catch {
    Write-Result $false "IT DIDN'T WORK" $_.Exception.Message
    Write-Log "At: $($_.InvocationInfo.PositionMessage)"
    if ($LogFile -and (Test-Path -LiteralPath $LogFile)) { Write-Host "`nDetails for a bug report: $LogFile" }
    exit 2
}
