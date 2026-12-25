# Space Calibrator Nova: Auto Calibration fork

**Version 2.0.2-beta-5**, built on Space Calibrator Nova 2.0.2-beta

Full-body tracking with a headset that tracks itself (like the Steam Frame) and base station trackers (like Vive Trackers) has an annoying problem: the two drift apart. The headset goes to sleep, SteamVR restarts, or a base station's position gets re-estimated, and suddenly your feet are somewhere else.

The usual fix is continuous calibration, which needs an extra tracker mounted on your headset. **This fork is for people who don't want to do that.** You calibrate once, and it keeps your trackers lined up after that.

> [!IMPORTANT]
> This is a beta. The tracking features are experimental, and so far they have only been tested with one setup: a Steam Frame, three Vive Tracker 3.0s, Index controllers and two base stations. They are off until you turn them on. The two newest, marked **New** below, have only been tested on recorded sessions so far, not in live use. Reports from other setups are very welcome.

## How to install

**[Download SpaceCalibrator-2.0.2-beta-5.zip](https://github.com/Roxyboy123/OpenVR-SpaceCalibrator/releases/download/v2.0.2-beta-5/SpaceCalibrator-2.0.2-beta-5.zip)**

You need Space Calibrator installed [from Steam](https://s.team/a/3368750) first.

1. Close SteamVR and Space Calibrator.
2. Right-click the zip you downloaded and choose **Extract All**.
3. In the extracted folder, double-click **INSTALL - double-click me**.
4. Start SteamVR, open Space Calibrator and calibrate once.

It finds Space Calibrator by itself, on any drive, and backs up the original first. If it can't find it, it asks you to choose the folder. At the end it says **IT WORKED**, or what went wrong.

If Windows shows a warning, it's because the file isn't signed. Click **More info**, then **Run anyway**. It's a short script, and you can [read it here](install/switch/switch.ps1) first.

**Updating from an older version of this fork** works the same way, and your settings and calibration are kept.

**To go back,** close SteamVR and Space Calibrator, then double-click **UNDO - go back to the original** in the same folder.

### Installing by hand

1. Close SteamVR and Space Calibrator.
2. In Steam, right-click Space Calibrator and choose **Manage > Browse local files**. This opens a folder called `01spacecalibrator`.
3. **Back up:** copy that whole folder to your Documents.
4. In the extracted download, open the folder that's also called `01spacecalibrator`. Select everything **inside** it and copy it.
5. Paste it into the folder Steam opened, and choose **Replace the files in the destination**.
6. Start SteamVR, open Space Calibrator and calibrate once.

If it went right, there's an `assets` folder next to `SpaceCalibrator.exe`.

If you've used the Space Calibrator 2.0 beta, also copy the folder `%APPDATA%\space-calibrator` before you replace anything. That's where its settings are.

### Going back by hand

1. Close SteamVR and Space Calibrator.
2. Delete everything inside Steam's `01spacecalibrator` folder.
3. Copy everything from your backup into it. If you copied your `space-calibrator` settings folder, put that back too.

**No backup?** Do step 2, then right-click Space Calibrator in Steam, choose **Properties > Installed Files**, and verify the files. Steam downloads the original again.

The **UNDO** file only works if you used **INSTALL**, because it needs the backup that **INSTALL** makes in `Documents\Space Calibrator backup`. If Windows blocks Documents, the backup is in your user folder instead.

### If something isn't right

- **INSTALL says it didn't work:** the window says why and what to do. The details are in `%APPDATA%\space-calibrator\logs\install.log`, which you can attach to an issue. It can contain your Windows user name.
- **It doesn't show up in SteamVR:** open SteamVR's **Settings > Startup / Shutdown > Manage add-ons** and make sure it's on.
- **The Tracking Fixes and Other Fixes pages disappeared:** Steam can put the original files back when it updates Space Calibrator. Install this again. Your settings are kept.
- **There's no INSTALL file in your download:** you probably got one of GitHub's "Source code" files. Use the download link above.

## What you need

- 64-bit Windows 10 or 11. The original also supports Linux, but this fork hasn't been tested on it.
- SteamVR. The normal version is fine (tested with 2.19.7), and you don't need the SteamVR beta.
- Space Calibrator installed from Steam. The normal version (1.5.1) is fine, and you don't need to switch to its beta.
- The [Visual C++ Redistributable](https://aka.ms/vs/17/release/vc_redist.x64.exe).
- Base station trackers, and a headset that uses a different tracking system.

## What it adds

Everything below has its own switch. The tracking ones are on the **Tracking Fixes** page, the rest is on **Other Fixes**. Use what works for you and leave the rest off.

### Tracking (experimental, off by default)

| Feature | What it fixes |
| --- | --- |
| **Hold base stations still** | Trackers that drift or hop while you play, because SteamVR keeps changing its mind about where your base stations are. |
| **Warn if a base station gets moved** (**New**) | Not noticing that a base station was bumped, which leaves all your trackers off until you calibrate again. Space Calibrator's taskbar button lights up and the Calibration page tells you. It's only a warning and doesn't change your tracking. It needs at least two trackers or base station controllers. |
| **Fix the trackers after the headset sleeps** | All your trackers being in the wrong place after your headset sleeps. Put it back on, stand upright for a few seconds, and they move back. It also works if you only use base station controllers, like Index controllers. |
| **Fix the trackers after SteamVR restarts** | Having to calibrate again every time you start SteamVR. |
| **Also fix them with a T-pose** | Trackers that are still off after a sleep. Look straight ahead and hold a T-pose for two seconds to line them up with your body. This also works with base station controllers, like Index controllers. |
| **Fix them with a T-pose after a walk-out** (**New**) | Trackers that come back all off to one side after you walk out of your base stations' view, after the headset sleeps, or after you take it off and put it back on. For 2 minutes after that, stand normally, look straight ahead and hold a T-pose for about 3 seconds. It needs at least two trackers, and only moves them when they agree they're about 3 inches or more off in the same direction. It fixes them sideways, not height or turn. VRChat's own T-pose calibration in that time can also set it off. |

The first time you open it, it asks whether you want to turn these on. **Fix them with a T-pose after a walk-out** isn't part of that question, so turn it on yourself if you want to try it.

**Updating from an older beta?** Both new ones stay off until you turn them on, on the **Tracking Fixes** page.

The sleep and restart fixes work by comparing your room boundary with how it was before, so you need a room boundary set up. Some headsets don't share theirs with SteamVR. The sleep fix can use the T-pose instead, but the restart fix can't.

### Index controllers with a Steam Frame

| Feature | What it fixes |
| --- | --- |
| **Index system button** | The system button doing nothing. Tap it to open or close the SteamVR menu. |
| **Index pointer for your desktops** | Not being able to point at anything in the SteamVR menu. Open one of your desktops there, point at it and pull the trigger to click, or hold it to drag. |

These turn on by themselves the first time you use Index controllers with a Steam Frame, and it tells you when they do. They do nothing with other headsets.

The pointer moves your Windows mouse. It only works on your desktops, not on the menu buttons around them, because the headset draws those.

### Calibration and startup (on by default)

| Feature | What it fixes |
| --- | --- |
| **Stop calibrations that are stuck** | Calibrations that never finish because a device isn't tracking. It stops after 30 seconds and tells you which device is the problem. |
| **Progress bar fix** | The progress bar starting over partway through a calibration. |
| **Wait for devices that turn on late** | Your calibration not being used when a device turns on after Space Calibrator opens, or when the controller or tracker you calibrated with stays off. |
| **Open with SteamVR** | Having to open Space Calibrator yourself every time. |
| **Start minimized** | The window getting in the way. It shows for 3 seconds, then moves to the taskbar. |

### Debugging (on by default)

Space Calibrator records how your devices move, so tracking problems can be found and fixed. The files stay on your PC, and only the last two recordings are kept. Nothing is ever sent automatically, and you can turn it off.

### What stays the same

Everything from the original is still here, including continuous calibration. It can't run at the same time as the tracking features, so turn those off if you want to use it.

With every switch off, this works like the original 2.0.2 beta. These changes don't have a switch:

- A calibration that fails no longer replaces the one you had, and it tells you what went wrong.
- **Auto-detect devices** finds the two devices you're holding together by how they turn, and tells you if it can't.
- The Base Stations page has a **Check Again** button to search for a Bluetooth adapter again.

## Calibrating

1. Open Space Calibrator from the SteamVR dashboard.
2. On the left, choose the controller you'll hold. On the right, choose the tracker you'll hold against it. Or press **Auto-detect devices**, then hold the two together and keep turning them until they're selected.
3. Hold the two firmly together, press **Standard Calibration**, and move them around until it finishes.

You only need to do this with one tracker. The others follow it, and so do base station controllers.

Calibrate again if you move a base station, or if one gets bumped.

## Something not working?

The **Self help guide** button on the **Tracking Fixes** and **Other Fixes** pages covers the most common problems.

If that doesn't help, please tell us, especially if your headset or trackers aren't the ones listed above. That's how this gets better for more setups.

1. On the **Tracking Fixes** page, press **Save debug report** soon after the problem happens. It saves one zip file to your desktop.
2. [Open an issue](../../issues). Say which headset and trackers you have, what went wrong and roughly when.
3. Attach the zip.

The zip contains your settings, logs, device serial numbers, the shape of your play area and how you moved while debugging was on. Your Windows user name is left out. Anyone can see what you attach to a GitHub issue.

Please report problems with this fork here, and not to the original project.

## Credits and licence

This is a fork of [Space Calibrator by Hyblocker](https://github.com/hyblocker/OpenVR-SpaceCalibrator). All credit for Space Calibrator goes to Hyblocker, Justin Li and the other contributors. This fork only adds to their work, and it isn't made or supported by them.

If you don't need these features, use the original. It's [on Steam](https://s.team/a/3368750).

The fork's additions are by Roxyboy123.

Released under the [MIT licence](LICENSE), the same as the original. See [NOTICE](NOTICE) for the licences of the libraries it uses.
