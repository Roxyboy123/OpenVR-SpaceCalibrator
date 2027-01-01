# Space Calibrator Nova: Auto Calibration fork

**Version 2.0.2-beta-7**, built on Space Calibrator Nova 2.0.2-beta, with the original's changes up to December 21, 2026

Full-body tracking with a headset that tracks itself (like the Steam Frame) and base station trackers (like Vive Trackers) has an annoying problem: the two drift apart. The headset goes to sleep, SteamVR restarts, or a base station's position gets re-estimated, and suddenly your feet are somewhere else.

The usual fix is continuous calibration, which needs an extra tracker mounted on your headset. **This fork is for people who don't want to do that.** You calibrate once, and it keeps your trackers lined up after that.

> [!IMPORTANT]
> **This version is untested.** It passes its automated tests, but it hasn't been tried in VR yet. If you'd rather wait, use [2.0.2-beta-6](https://github.com/Roxyboy123/OpenVR-SpaceCalibrator/releases/tag/v2.0.2-beta-6).
>
> This is a beta. The tracking features are experimental, and so far they have only been tested with one setup: a Steam Frame, three Vive Tracker 3.0s, Index controllers and two base stations. Most of them are on by default, so please keep in mind that they may behave differently on yours. They've had basic testing on that setup and on recorded sessions, and the ones marked **New** below have had the least. The newest changes, from January 1, 2027, have passed automated tests but haven't been tried in VR yet: the fix for recentering before your trackers connect, touching your foot trackers on top, the 3 second hold at the waist, and having most features on for new users. If one causes problems, you can turn off just that one. Reports from other setups are very welcome.

## How to install

**[Download SpaceCalibrator-2.0.2-beta-7.zip](https://github.com/Roxyboy123/OpenVR-SpaceCalibrator/releases/download/v2.0.2-beta-7/SpaceCalibrator-2.0.2-beta-7.zip)**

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

### Tracking (experimental, on by default except for the T-poses)

| Feature | What it fixes |
| --- | --- |
| **Hold base stations still** | Trackers that drift or hop while you play, because SteamVR keeps changing its mind about where your base stations are. |
| **Warn if a base station gets moved** (**New**) | Not noticing that a base station was bumped, which leaves all your trackers off until you calibrate again. Space Calibrator's taskbar button lights up and the Calibration page tells you. It's only a warning and doesn't change your tracking. It needs at least three trackers or base station controllers. |
| **Fix the trackers after the headset sleeps** | All your trackers being in the wrong place after your headset sleeps. Put it back on, stand upright for a few seconds, and they move back. It also works if you only use base station controllers, like Index controllers. |
| **Fix the trackers after SteamVR restarts** | Having to calibrate again every time you start SteamVR. |
| **Also fix them with a T-pose** | Trackers that are still off after a sleep. Look straight ahead and hold a T-pose for two seconds to line them up with your body. It needs trackers, and you can hold base station controllers, like Index controllers, while you do it. Off by default. |
| **Fix the trackers after a walk-out** (**New**) | Trackers that come back all off to one side after you walk out of your base stations' view, or after you take your headset off and put it back on. You don't have to do anything: once you've stood upright for 20 seconds, it compares where your trackers are with where you usually wear them. If they're about 3.5 inches or more off, it keeps looking until you've turned a bit and it's sure, and then moves them back once. It needs a tracker on your waist or hip and one on each foot (more are fine), and fixes them sideways, not height or turn. While you sit or lie down it waits. |
| **Remember how you wear them** (**New**) | The same, but right after SteamVR starts. It remembers where you wear your trackers until you calibrate again, and checks them once, the first time you stand. |
| **Fix their height too** (**New**) | Trackers that are all a bit too high or too low, like feet that float or sink into the floor, after your headset slept or SteamVR restarted. The two checks above also compare how far your trackers are below your head while you stand straight. If they're about an inch too low, or two inches too high, they get moved up or down once. It can sometimes get this wrong and move trackers that were fine. If that happens, turn it off and calibrate again. |
| **Fix a big turn when you take a few steps** (**New**) | Trackers that are turned around you, like feet that point the wrong way, because your headset started in a room it doesn't recognize. Walk two or three steps and back with your trackers on. Your headset and your trackers cross the room together, and that shows how far they're turned. If it's about 12 degrees or more, they get turned back once. It only listens for ten minutes after SteamVR starts or your headset wakes up. |
| **Fix them yourself with a T-pose** (**New**) | Trackers you can see are off. Stand upright, look straight ahead and hold a T-pose for about three seconds. If they're about 3 inches or more off, they move back at once, sideways and in height. It only listens for five minutes after something that can move your trackers, like walking back in, putting your headset on, or SteamVR starting. Missed it? Step out and back in. This is the least proven one: on recordings it once moved trackers about 3.5 inches when we couldn't tell whether they were off. Off by default. |
| **Fix them yourself by touching them** (**New**) | Trackers you can see are off. Hold your controllers against your waist tracker, one on each side, and keep them still for about three seconds. Or hold one on top of each foot tracker, left on left and right on right, for about two seconds. Your headset knows where your controllers are and your base stations know where your trackers are, so while they touch, the gap between them is how far off they are. If that's about 2 inches or more, they all move back at once, wherever you are: standing, sitting or lying down. It fixes them sideways, height only from about 4 inches, and not turn. It does nothing when they're more than a foot off. It only works with controllers that your headset tracks itself, so it does nothing with Index controllers. |
| **Undo jumps when the headset loses its place** (**New**) | All your trackers ending up in the wrong place, like below the floor, after your headset loses track of the room for a moment. They get moved back by exactly as much as the room jumped, and you don't have to do anything. Resetting your floor or your room yourself doesn't set it off. |
| **Restart a tracker that comes back below the floor** (**New**) | One tracker ending up below the floor after you walk out of your base stations' view and back, while the others are fine. After about 10 seconds, SteamVR works out again where it is. That tracker is gone for about 12 seconds and comes back by itself. It can't tell when a tracker is wrong but above the floor, does nothing when several are below it, and only works on Windows. |

The first time you open it, it tells you that these are on, and you can turn them all off right there. The two T-pose ones are off. You can turn those on yourself, on the **Tracking Fixes** page. If you were already using continuous calibration, they all stay off.

**Updating from an older beta?** Your switches stay the way you had them, and new ones stay off until you turn them on, on the same page. If you had the T-pose after a walk-out turned on in beta 5, you get the two checks that replaced it: **Fix the trackers after a walk-out** and **Remember how you wear them**. They don't need a T-pose.

The sleep and restart fixes work by comparing your room boundary with how it was before, so you need a room boundary set up. Some headsets don't share theirs with SteamVR. On those, the sleep fix can use the T-pose instead, if you turn that on. The restart fix can't work there, but **Remember how you wear them** checks them once after SteamVR starts, and moves them back if they're all off to one side.

### Index controllers with a Steam Frame

| Feature | What it fixes |
| --- | --- |
| **Index system button** | The system button doing nothing. Tap it to open or close the SteamVR menu. |
| **Index pointer for your desktops** | Not being able to point at anything in the SteamVR menu. Open one of your desktops there, point at it and pull the trigger to click, or hold it to drag. |

These turn on by themselves the first time you use Index controllers with a Steam Frame, and it tells you when they do. Without Index controllers they stay off, and they do nothing with other headsets.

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
