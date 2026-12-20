# Space Calibrator Nova: Auto Calibration fork

**Version 2.0.2-beta-1**, built on Space Calibrator Nova 2.0.2-beta

Full-body tracking with a headset that tracks itself (like the Steam Frame) and base station trackers (like Vive Trackers) has an annoying problem: the two drift apart. The headset goes to sleep, SteamVR restarts, or a base station's position gets re-estimated, and suddenly your feet are somewhere else.

The usual fix is continuous calibration, which needs an extra tracker mounted on your headset. **This fork is for people who don't want to do that.** You calibrate once, and it keeps your trackers lined up after that.

> [!IMPORTANT]
> This is a beta. The tracking features are experimental, and so far they have only been tested with one setup: a Steam Frame, three Vive Tracker 3.0s and two base stations. They are off until you turn them on. Reports from other setups are very welcome.

## What it adds

Every feature below has its own switch on the **New features** page. Use what works for you and leave the rest off.

### Tracking (experimental, off by default)

| Feature | What it fixes |
| --- | --- |
| **Hold base stations still** | Trackers that drift or hop while you play, because SteamVR keeps changing its mind about where your base stations are. |
| **Fix the trackers after the headset sleeps** | All your trackers being in the wrong place after your headset sleeps. Put it back on, stand upright for a few seconds, and they move back. |
| **Fix the trackers after SteamVR restarts** | Having to calibrate again every time you start SteamVR. |
| **Also fix them with a T-pose** | Trackers that are still off after a sleep. Hold a T-pose for two seconds to line them up with your body. |

The first time you open it, it asks whether you want to turn these on.

The sleep and restart fixes work by comparing your room boundary with how it was before, so you need a room boundary set up in SteamVR.

### Calibration and startup (on by default)

| Feature | What it fixes |
| --- | --- |
| **Stop calibrations that are stuck** | Calibrations that never finish because a device isn't tracking. It stops after 30 seconds and tells you which device is the problem. |
| **Progress bar fix** | The progress bar starting over partway through a calibration. |
| **Wait for devices that turn on late** | Your calibration not being used when a device turns on after Space Calibrator opens. |
| **Open with SteamVR** | Having to open Space Calibrator yourself every time. |
| **Start minimized** | The window getting in the way. It shows for 3 seconds, then moves to the taskbar. |

### Debugging (on by default)

Space Calibrator records how your devices move, so tracking problems can be found and fixed. The files stay on your PC, and only the last two recordings are kept. Nothing is ever sent automatically, and you can turn it off.

### What stays the same

Everything from the original is still here, including continuous calibration. It can't run at the same time as the tracking features, so turn those off if you want to use it.

With every switch off, this works like the original 2.0.2 beta. The one change without a switch is on the Base Stations page: there's a Check Again button to search for a Bluetooth adapter again.

## What you need

- 64-bit Windows 10 or 11. The original also supports Linux, but this fork hasn't been tested on it.
- SteamVR. The normal version is fine (tested with 2.19.7), and you don't need the SteamVR beta.
- Space Calibrator installed from Steam. The normal version (1.5.1) is fine, and you don't need to switch to its beta.
- The [Visual C++ Redistributable](https://aka.ms/vs/17/release/vc_redist.x64.exe).
- Base station trackers, and a headset that uses a different tracking system.

## Switching from regular Space Calibrator

This replaces the files in your Steam copy of Space Calibrator. The installer makes a backup first, so you can go back at any time.

1. Close SteamVR and Space Calibrator.
2. Download the zip from the [latest release](../../releases), then right-click it and choose **Extract All**.
3. In the extracted folder, double-click **Install**. It finds Space Calibrator by itself, on any drive. If it can't, it asks you to choose the folder.
4. Start SteamVR and open Space Calibrator. Choose whether to turn on the experimental features.
5. Calibrate once, the normal way. The tracking features start working after that.

Windows may warn you about the file, because it was downloaded and isn't signed. If you want to see what it does first, it's a short script that you can read [here](install/switch/switch.ps1).

If Space Calibrator doesn't show up in SteamVR, open SteamVR's **Settings > Startup / Shutdown > Manage add-ons** and make sure it's on.

**After a Steam update:** Steam can put the original files back when it updates Space Calibrator. If the New features page disappears, run **Install** again. Your settings are kept.

## Going back to the original

1. Close SteamVR and Space Calibrator.
2. Double-click **Restore original** in the same folder.

This puts back the files and settings from your backup, which is kept in `Documents\Space Calibrator backup`.

<details>
<summary><b>Doing it by hand instead</b></summary>

**To switch**

1. Close SteamVR and Space Calibrator.
2. In Steam, right-click Space Calibrator and choose **Manage > Browse local files**. This opens a folder called `01spacecalibrator`.
3. Copy that whole folder somewhere safe, such as your Documents.
4. If you've used the Space Calibrator 2.0 beta, also copy the folder `%APPDATA%\space-calibrator`. That's where its settings are.
5. Open the `01spacecalibrator` folder from the download, and copy everything in it into the folder Steam opened. Choose **Replace the files in the destination**.

**To go back**

1. Close SteamVR and Space Calibrator.
2. Delete everything inside Steam's `01spacecalibrator` folder, then copy your backup into it.
3. If you copied your `space-calibrator` settings folder, put that back too.

**Without a backup:** delete everything inside Steam's `01spacecalibrator` folder. Then right-click Space Calibrator in Steam, choose **Properties > Installed Files**, and verify the files. Steam downloads the original again.

</details>

## Calibrating

1. Open Space Calibrator from the SteamVR dashboard.
2. On the left, choose the controller you'll hold. On the right, choose the tracker you'll hold against it.
3. Hold the two firmly together, press **Standard Calibration**, and move them around until it finishes.

Calibrate again if you move a base station.

## Something not working?

Please tell us, especially if your headset or trackers aren't the ones listed above. That's how this gets better for more setups.

1. On the **New features** page, press **Save debug report** soon after the problem happens. It saves one zip file to your desktop.
2. [Open an issue](../../issues). Say which headset and trackers you have, what went wrong and roughly when.
3. Attach the zip.

The zip contains your settings, logs, device serial numbers, the shape of your play area and how you moved while debugging was on. Your Windows user name is left out. Anyone can see what you attach to a GitHub issue.

Please report problems with this fork here, and not to the original project.

## Credits and licence

This is a fork of [Space Calibrator by Hyblocker](https://github.com/hyblocker/OpenVR-SpaceCalibrator). All credit for Space Calibrator goes to Hyblocker, Justin Li and the other contributors. This fork only adds to their work, and it isn't made or supported by them.

If you don't need these features, use the original. It's [on Steam](https://s.team/a/3368750).

The fork's additions are by Roxyboy123.

Released under the [MIT licence](LICENSE), the same as the original. See [NOTICE](NOTICE) for the licences of the libraries it uses.
