# Re-entry logger

This fork adds a **Re-entry logger** page to Space Calibrator. It's only for debugging: none of the fixes depend on it, so it's safe to turn off.
The page is hidden until you turn on "Show re-entry logger" on the Other Fixes page. It records either way.

It records both tracking systems while you play and measures how far the base-station trackers (waist, feet) jump relative to the headset
each time they lose base-station tracking and come back.

The point is to answer one question before building anything smarter: **is the jump about the same
every time?** If it is, a saved offset applied on re-entry may be enough. If not, we need the
body-model re-alignment from the design doc.

Only the overlay (`SpaceCalibrator.exe`) changed. The SteamVR driver is untouched, so the driver
from a normal Space Calibrator Nova install works as is.

## Build on Windows

You need Visual Studio 2022 or newer with the "Desktop development with C++" workload (it includes
CMake), and Git.

```bat
git clone --recursive <this repo>
cd OpenVR-SpaceCalibrator
cmake -B build -DSPACECAL_BUILD_TESTS=ON
cmake --build build --config RelWithDebInfo
ctest --test-dir build -C RelWithDebInfo --output-on-failure
```

The app (`SpaceCalibrator.exe`) ends up under `build\artifacts\`, next to `openvr_api.dll` and the
`assets` folder.

If the repo is on GitHub, the existing Actions workflow also builds Windows binaries on every push to
`develop` (download `space-calibrator-win64` from the run).

## Install for testing

1. Install the normal Space Calibrator Nova first (Steam or the GitHub release), so the driver is in
   place, and run SteamVR once with it.
2. Close SteamVR. In the Space Calibrator install folder, rename `SpaceCalibrator.exe` to
   `SpaceCalibrator.original.exe`.
3. Copy the built `SpaceCalibrator.exe` there, and copy `assets\lang\en_GB.json` and
   `assets\lang\en_US.json` over the installed ones (they only add the tab name).
4. Start SteamVR. The desktop window now has a **Re-entry logger** tab.

To undo, put `SpaceCalibrator.original.exe` back.

## Recording

- Recording starts by itself when Space Calibrator starts. Turn off "Toggle debugging" on the **Other Fixes** page if you don't want that, and use **Start recording** instead.
- Old recordings are deleted when a new one starts: the new one and the session before it are kept. Two days after you turn off recording, those are deleted too, the next time Space Calibrator opens. A recording stops at 1 GB, which is about 18 hours. Turn off "Toggle debug file deletion" on the same page to keep the last ten (or `max_recordings` in `reentry_logger.ini`, 0 for no limit), or copy the ones you need somewhere else.
- **Save debug report** on the **Tracking Fixes** page puts your settings, logs and the end of your latest recordings in one file on your desktop. Nothing is uploaded.
- **Turn continuous calibration off.** It keeps moving the offset and hides the jumps. The page warns
  you if it is on. Do one careful normal calibration first.
- Upstream's "auto-fix playspace jumps" setting can also change the calibration on its own. The log
  records every calibration change, and measurements that straddle one are flagged. It's worth
  logging some re-entries with it on and some with it off.

To get a clean measurement of one re-entry:

1. With the headset on, stand still and upright for a second or two, then walk a few steps.
   (This gives the "before" snapshot.)
2. Leave base-station coverage the way you normally do (headset off or carried away is fine) for more
   than 3 seconds.
3. Come back, put the headset on, stand still for a second or two, then walk a few steps around the
   room.

The page shows each re-entry as it is measured: horizontal and height jump in cm, and the yaw jump
in degrees measured two ways (standing still, and while walking). After 3 or more, it says whether
the jumps look consistent.

## Files

Each recording is a folder under `%APPDATA%\space-calibrator\logs\reentry\<date_time>\`
("Open log folder" on the page goes there).

| File | What's in it |
|---|---|
| `poses.csv` | Every headset, controller and tracker pose at the sample rate (up to 30 per second until you have a calibration, up to 15 in later sessions, and back up to 30 for the rest of a session in which you calibrate), base stations once a second. `px..qz` are the final poses apps see (calibration applied). `raw_*` are the driver's own pose before Space Calibrator touches it, and `wfd_*` the driver's world-from-driver transform. `result` is SteamVR's tracking result (200 = running OK). |
| `events.csv` | Tracking lost, dropouts (back within 3 s), re-entries, measured jumps, headset on/off (presence sensor), `poses_hidden` / `poses_shown` (SteamVR withholds tracker poses while its keyboard is open; not counted as a loss), calibration changes, standing-zero changes (recentres, boundary redraws), world-from-driver jumps per device, and SteamVR device and chaperone events. `wall` is local time, to match with what you remember doing. |
| `jumps.csv` | One row per tracker per re-entry with the measured jump. |
| `devices.csv` | Tracking system, model, serial and SteamVR tracker role for each device index. |
| `boundary.csv` | The room boundary and where it sits in the headset's own space, one row whenever either changes. `m00..m23` is SteamVR's raw-to-standing transform, then one corner per wall. |
| `session.txt` | Start time and settings. |

The pose log is roughly 90 MB per hour at 30 samples a second and 55 MB at 15. Windows timing makes the real rate a bit lower than the setting.

### How the jump is measured

All jumps are reported as how far the trackers moved relative to the head. The correction would be
the opposite.

- **Standing:** while you stand still and upright (head speed under 15 cm/s for a second, head near
  your full standing height), it records where each tracker is relative to the head, in the head's
  facing direction, plus the tracker's yaw relative to the head's. The jump is the first snapshot
  after re-entry minus the latest ones before the loss that were taken in the same stance (head height
  within 3 cm, gaze pitch within 12 degrees). If no stance matches, no standing jump is reported. `world_dx/dz` is the same jump in room axes,
  which is what a saved offset would have to undo.
- **Walking:** over 3 seconds of walking (at least 0.6 m of head travel), the head's path and each
  tracker's path should have the same shape. The rotation that lines them up is the alignment yaw
  error. The walking yaw jump is that value after re-entry minus before.

The two yaw estimates come from different signals, so when they agree the number is trustworthy.
Looking to the side while standing still skews the standing numbers a little; the raw poses are all
in `poses.csv` if we need to recompute anything differently later.

## Summarise many sessions

```bat
python tools\analyze_reentries.py
```

With no arguments it reads every session in the default log folder; you can also pass session
folders. It groups trackers that came back together into one re-entry, then prints the average jump
and how far off a single saved offset would still have been. Only the Python standard library is
needed.

Note that a saved offset only makes sense if both tracking systems keep the same room origin between
sessions. If the headset re-centres or redraws its boundary, `standing_zero_changed` and
`world_from_driver_jump` events in `events.csv` will show it.

## Base station fix (experimental)

"Hold base stations still" on the **Tracking Fixes** page, off by default.

SteamVR measures a tracker relative to one base station and keeps re-estimating where that station is. Each new estimate moves every tracker seen by that station, with or without a tracking loss. With the setting on, starting a calibration saves the base station poses, and the driver swaps the live estimate for the saved one before applying the calibration.

- Turn it on, then calibrate once. It does nothing until then. Calibrate again after turning it off.
- If a base station is physically moved, calibrate again. Beyond 1.5 m or 15 degrees the driver stops matching it and uses the live estimate.
- It has no effect during continuous calibration, and replaces the automatic playspace jump fix while on.
- The log's `raw_` and `wfd_` columns stay uncorrected. The final pose columns include the fix. `hold_stations` in calibration events shows how many stations are held.
- The app and the driver must be from the same build (IPC version 6).
