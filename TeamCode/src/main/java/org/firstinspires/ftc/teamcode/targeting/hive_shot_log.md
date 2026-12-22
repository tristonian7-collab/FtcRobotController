# Hive Shot Log

Source of the `SPOTS` table in `targeting/ShotSpots.java` (used by Square, Auto and the status
light). If you add or change a reading here, update `SPOTS` to match.

## How to read it

Values are copied from the Driver Hub VISION view (`Spot` line) at the moment of the shot:

- `los` = straight-line distance from the camera to the hive centre (cm) -> drive forward/back
- `brg` = bearing to the hive centre (deg) -> turn
- `yaw` = hive panel angle relative to the camera (deg) -> strafe

All three are measured relative to the tag group in view, not to the field (see "Does this work
for every tag group?" below).

---

## Log 3 - new camera position (latest, used by the code)

The camera was moved on the robot, so Logs 1-2 no longer apply and are kept only for reference.

Rows 1-2 only, up to 3 sets per tile. A2 and F2 can't hit. Rows 3-4, A5 and F5 can't hit, and
C3, C4, D3, D4 are under the HIVE frame. Made / Tried and Score were not filled in on this sheet.
Positive numbers were written unsigned. Each set is a separate spot in the code (`C1.1`, `C1.2`, ...).

| TILE | Set | los (cm) | brg (deg) | yaw (deg) |
|------|-----|----------|-----------|-----------|
| C1   | 1   | 119.7    | +6.3      | -6.8      |
| C1   | 2   | 118.0    | -11.7     | -20.6     |
| D1   | 2   | 122.7    | +10.4     | -0.3      |
| D1   | 3   | 122.4    | +22.1     | +10.2     |
| E1   | 1   | 98.6     | +5.8      | +10.1     |
| E1   | 2   | 97.0     | +6.3      | +15.1     |
| E2   | 1   | 93.2     | +11.6     | +26.5     |

No data: A1, B1, F1, B2, C2, D2, and the sets not listed above.

### Transcription notes
- D1 set 1 was scribbled out on the sheet, so it's left out.
- A "0" is written next to C1, C2 and E2 (outside the table). Its meaning isn't on the sheet; it may
  mean 0 shots scored from that tile. If so, the C1 and E2 spots should be removed.

---

## Log 2 - 2026-12-12 evening (old camera position, superseded)

Hive: RED (the original sheet header says "Alliance: Blue"; recorded as red per the team).

Tiles C3, C4, D3 and D4 are under the HIVE frame, so they are left out. Rows A3, B3, E3, F3, A4,
B4, E4, F4 and F6 were crossed out on the sheet (no data). Empty cells mean no data was logged.

| TILE | los (cm) | brg (deg) | yaw (deg) | Made / Tried | Score? Y / N |
|------|----------|-----------|-----------|--------------|--------------|
| A1   |          |           |           |              |              |
| B1   | 90.9     | +7.2      | -7.8      | 3/4          | Y            |
| C1   | 94.1     | +14.4     | +7.9      | 4/4          | Y            |
| D1   | 99.4     | +6.5      | +16.7     | 4/4          | Y            |
| E1   | 105.3    | +3.8      | +24.1     | 3/4          | Y            |
| F1   |          |           |           |              |              |
| A2   |          |           |           |              |              |
| B2   | 91.2     | +11.0     | -11.2     | 4/4          | Y            |
| C2   |          |           |           |              |              |
| D2   | 79.1     | +8.1      | +15.2     | 3/4          | Y            |
| E2   | 98.1     | +9.9      | +31.2     | 4/4          | Y            |
| F2   |          |           |           |              |              |
| A5   |          |           |           |              |              |
| B5   | 88.4     | +14.1     | +27.3     | 4/4          | Y            |
| C5   | 81.0     | +13.1     | +18.2     | 3/4          | Y            |
| D5   | 94.4     | +12.3     | 11.8      | 3/4          | Y            |
| E5   | 96.0     | +9.6      | -15.0     | 2/3          | Y?           |
| F5   |          |           |           |              |              |
| A6   | 101.8    | -0.3      | 14.8      | 3/4          | Y            |
| B6   | 95.5     | +11.6     | 13.5      | 4/4          | Y            |
| C6   | 91.0     | 14.0      | 8.0       | 4/4          | Y            |
| D6   | 96.4     | +3.8      | -9.8      | 4/4          | Y            |
| E6   | 103.6    | +0.2      | -15.2     | 3/4          | Y            |
| F6   |          |           |           |              |              |

Totals: 51 / 57 shots made (89%) from 16 tiles.

### Transcription notes
- E5: the data was written on the F5 line, with an arrow pointing to E5, so it is placed in E5.
  The original E5 entries (los 104.6, brg +9.3) were crossed out.
- D5 los was written as "9.44"; it's recorded as 94.4 cm to match the other distances.
- E5 brg was written over a correction; best read is +9.6.
- B2 score mark looks like an "X"; recorded as Y since 4/4 shots were made.
- Yaw for D5, A6, B6 and C6 and brg for C6 had no sign written. The code assumes `+`.

---

## Log 1 - 2026-12-12 afternoon (superseded)

Rows 5-6 only (D5, E5, A6, B6, C6, D6). The readings are identical to the same tiles in Log 2.

---

## What the data says (Logs 1-2, old camera position)

- **Distance window:** every tile scored from `los` 79-106 cm with the same flywheel speed, so no
  distance-based shooter speed is needed in this range.
- **Bearing is always about +10 deg:** 16 of 16 tiles are between -0.3 and +14.4 (median ~+9.8).
  That's the camera/shooter offset on the robot, not a field effect - aim slightly off centre, not
  at 0.
- **Yaw is not critical:** tiles scored from -15 to +31 deg of panel angle.
- **Per-tile differences (3/4 vs 4/4) are one shot** - too few shots to rank tiles.

## Does this work for every tag group?

Probably yes. `RobotVision` measures `los` / `brg` / `yaw` in the frame of whichever 4-tag group is
in view, using the same hive-centre offset for all four groups (RED SCORING, RED AUDIENCE, BLUE
AUDIENCE, BLUE SCORING). Rows 1-2 and rows 5-6 look at different faces of the hive, and their
readings fall in the same ranges - that's evidence the numbers don't depend on which face you
shoot at.

This holds as long as every hive face (tag layout and shooting target behind it) is built the same.

- `brg` comes from the robot (camera vs shooter), so it is the same on any face and either alliance.
- `yaw` flips sign when the field is mirrored. The table already has both signs (-15 to +31), so
  a mirrored blue robot still finds a nearby spot; it just has fewer spots past -15.

To confirm for blue, spot-check 3-4 tiles on a blue face (including one with a large negative yaw)
instead of logging a full new sheet. If those match, one table covers both alliances.

**Next time, add a column for the group name shown on the VISION `Hive` line** (e.g. "RED
AUDIENCE"), so every reading is tied to the exact face it was taken from.
