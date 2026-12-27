# Recordings

Space Calibrator records both tracking systems while you play, so tracking problems can be found and fixed. None of the fixes depend on it, so it's safe to turn off.

- It starts by itself when Space Calibrator starts. "Toggle debugging" on the **Other Fixes** page turns it off.
- Old recordings are deleted when a new one starts: the new one and the session before it are kept. Two days after you turn off recording, those are deleted too, the next time Space Calibrator opens. A recording stops at 1 GB, which is about 18 hours. Turn off "Toggle debug file deletion" on the same page to keep the last ten (or `max_recordings` in `reentry_logger.ini`, 0 for no limit), or copy the ones you need somewhere else.
- **Save debug report** on the **Tracking Fixes** page puts your settings, logs and the end of your latest recordings in one file on your desktop. Nothing is uploaded.
- `sample_rate_hz` in `reentry_logger.ini` sets how many samples a second are recorded, and `min_absence_sec` how long a tracker has to be lost to count as a re-entry instead of a dropout.

## Files

Each recording is a folder under `%APPDATA%\space-calibrator\logs\reentry\<date_time>\`.

| File | What's in it |
|---|---|
| `poses.csv` | Every headset, controller and tracker pose at the sample rate (up to 30 per second until you have a calibration, up to 15 in later sessions, and back up to 30 for the rest of a session in which you calibrate), base stations once a second. `px..qz` are the final poses apps see (calibration applied). `raw_*` are the driver's own pose before Space Calibrator touches it, and `wfd_*` the driver's world-from-driver transform. `result` is SteamVR's tracking result (200 = running OK). |
| `events.csv` | Tracking lost, dropouts (back within 3 s), re-entries, headset on/off (presence sensor), `poses_hidden` / `poses_shown` (SteamVR withholds tracker poses while its keyboard is open; not counted as a loss), calibration changes, standing-zero changes (recentres, boundary redraws), world-from-driver jumps per device, and SteamVR device and chaperone events. `wall` is local time, to match with what you remember doing. |
| `devices.csv` | Tracking system, model, serial and SteamVR tracker role for each device index. |
| `boundary.csv` | The room boundary and where it sits in the headset's own space, one row whenever either changes. `m00..m23` is SteamVR's raw-to-standing transform, then one corner per wall. |
| `session.txt` | Start time and settings. |

The pose log is roughly 90 MB per hour at 30 samples a second and 55 MB at 15. Windows timing makes the real rate a bit lower than the setting.

## Base station fix (experimental)

"Hold base stations still" on the **Tracking Fixes** page, off by default.

SteamVR measures a tracker relative to one base station and keeps re-estimating where that station is. Each new estimate moves every tracker seen by that station, with or without a tracking loss. With the setting on, starting a calibration saves the base station poses, and the driver swaps the live estimate for the saved one before applying the calibration.

- Turn it on, then calibrate once. It does nothing until then. Calibrate again after turning it off.
- If a base station is physically moved, calibrate again. Beyond 1.5 m or 15 degrees the driver stops matching it and uses the live estimate.
- It has no effect during continuous calibration, and replaces the automatic playspace jump fix while on.
- The log's `raw_` and `wfd_` columns stay uncorrected. The final pose columns include the fix. `hold_stations` in calibration events shows how many stations are held.
- The app and the driver must be from the same build.
