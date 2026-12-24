# Competition paths

The red folder holds byte copies of the five supplied projects. The eight-leg Audience 2TIP supersedes Manual. Blue rotates every path point about (72,72) and adds 180° to headings. Field obstacle coordinates and robot-relative offsets stay fixed. Tangent reversal and the sequence of waits are preserved.

TeamCode's AutoPaths.RED and AutoPaths.BLUE expose audience3Tip(), audience2Tip(), audience1Tip(), scoreTable1Tip() and directPark(). Each builds a fresh Path array in project order. Only Red Audience 3TIP and Blue Audience 3TIP implement commands. Both are selectable under Test and preselect 23382 Teleop under Competition. The other projects' waits remain metadata only.

## Setup and desktop checks

The Audience start metadata is 90° red and 270° blue. The first constant heading is 180° red and 0° blue. Use the first leg heading for placement and localization, as the 3TIP code does. Confirm physical orientation with the silver intake facing the garden.

| Route | Red start → end (in) | Blue start → end (in) | Legs | Pedro length (in) |
|---|---|---|---:|---:|
| Audience 3TIP | (33,7) → (12.14,88.60) | (111,137) → (131.86,55.40) | 10 | 477.60 |
| Audience 2TIP | (33,7) → (11,89) | (111,137) → (133,55) | 8 | 392.53 |
| Audience 1TIP | (33,7) → (8.9,90) | (111,137) → (135.1,54) | 3 | 130.43 |
| Score Table 1TIP | (30,131) → (10.42,122.28) | (114,13) → (133.58,21.72) | 3 | 71.72 |
| directPark | (6.72,78.66) → (8.86,122.46) | (137.28,65.34) → (135.14,21.54) | 1 | 43.86 |

Before the corridor smoothing change, checked 501 samples per leg using Pedro 3.0.2 against Bézier coordinates and heading rules evaluated at Pedro's path completion. Both alliances matched, including the 2TIP reverse tangents. Times below exclude any extra settling or loop delays.

## 3TIP shooting checks

Clear the turret sweep before INIT. Both autos pre-aim the pollen shooter from the planned start pose with zero motion lead while Pinpoint initializes. Red initially searches at (63.5, 53) and blue at (78.5, 91). During INIT and every active step, two matching upright AprilTag frames from the selected alliance override the planned opening. Aim and speed use the selected field opening. A switch resets feed qualification. After 300 ms without confirmation, aim returns to the planned search point. The flywheel and intake stay off with the blocker closed. START switches to live pose and velocity.

The routine uses the unaligned driver curve, field-column aim and speed offsets, pivot velocity lead, P 40 gains and rapid-fire readiness with a 450 ms limit on load dips. It uses field localization and does not import stored driver corrections. While driving, an invalid intercept allows pre-spin for the next endpoint only. Automatic feed requires a live intercept, an upright target, no reverse and 100 ms of continuous qualification followed by speed readiness.

During an open burst, a missing observation can be bridged for up to 150 ms from the last upright reading. Tipped, opposing or ambiguous readings still close the automatic blocker. A missing frame cannot begin a burst. No post-feed speed boost is applied.

The first two legs use an initial acceleration constraint of 85 in/s². The corridor keeps its XY curve and heading marks, with eased turn rates through each heading join. Check swept clearance again. The first wall approach allows up to 0.45 s to correct a miss within 2.5 inches and 8 degrees. The original 1.25-inch and 4-degree arrival check and the low-speed check must pass before lowering the matchloader. Any reported non-ready Pinpoint state during the run ends the routine.

Only the two returns home use moving-shot lead and can feed early. Initial limits are within 8 inches, closing toward home at up to 12 in/s, heading within 4 degrees and rotation below 8 degrees/s. Both wall approaches, park and garden collection keep the blocker closed. Preload and top-wall shots require settling. Check the path, tag visibility and blocker behavior on the robot before running a full cycle.

| Stationary shot | Approximate pivot range | Target TPS | Field X shift |
|---|---:|---:|---:|
| Red home | 51.60 in | 1440 | +6 in |
| Blue home | 52.54 in | 1441 | −6 in |
| Red top TIP | 36.59 in | 1423 | +0.9375 in |
| Blue rotated TIP | 37.24 in | 1423 | −0.9375 in |

The red TIP pose leaves about 0.6 inch above the minimum range. Check actual pivot range and confirm feed stays closed below 36 inches.

## 3TIP budget for either alliance

Start tuning with Red Audience 3TIP. Both alliances limit only the first 22-inch garden leg to 40% of Pedro's path speed. The times below predate this cap. Log the pickup duration, silver intake capture, and time remaining at center return before relying on the second wall cycle.

| Action | Planned seconds | Cumulative seconds |
|---|---:|---:|
| Hold, aim and feed preloads when ready | 3.50 | 3.50 |
| Forward garden pickup | 1.44 | 4.94 |
| Corridor, pre-aim opposite Hive | 3.12 | 8.06 |
| Lower triangle | 0.20 | 8.26 |
| Enter first TIP | 0.63 | 8.89 |
| Load and shoot, raise in last 0.25 s | 3.00 | 11.89 |
| Approach center garden | 2.17 | 14.06 |
| Collect | 1.05 | 15.11 |
| Return to start | 2.36 | 17.47 |
| Shoot when ready | 1.00 | 18.47 |
| Approach second TIP | 1.80 | 20.27 |
| Lower triangle | 0.20 | 20.47 |
| Enter second TIP | 0.86 | 21.33 |
| Load with blocker closed, raise in last 0.25 s | 2.00 | 23.33 |
| Return to start | 1.98 | 25.31 |
| Shoot when ready | 1.00 | 26.31 |
| Stop scoring and park | 2.58 | 28.89 |

The center-return decision skips the second wall cycle after 18.80 s. That leaves only 0.33 s of delay relative to plan before the skip. The final shot can be shortened at 26.65 s. The 29.5 s cutoff may stop short of park.

## Clearance risks and robot checks

The screen used a rigid 21.57 × 13.44 inch rectangle on a nominal 144 inch field. The exported drivetrain X offset is −2.97 inches. The physical envelope with the triangle raised and lowered is unknown. Treat the following as warnings, not collision predictions.

- Interpreting the drivetrain as 2.97 inches behind the rectangle center puts its front 13.755 inches ahead. At the garden X of 11 that extends 2.755 inches beyond the wall. During the 3TIP corridor turn the worst sampled overhang is 3.14 inches. Check the actual raised front length and rotating corners. The rectangle also intersects the FLOWER polygons at loading positions. Verify that only the intended matchloader reaches into those areas.
- With the opposite offset convention, 3TIP and Audience 1TIP have only 0.28 inches minimum nominal wall clearance. The updated 2TIP return reaches Y=7 at 90°, leaving less than even the shorter 7.815 inch end of the rectangle. Check legs 7 and 8 before driving.
- Score Table 1TIP starts 13 inches from the top wall and ends near the left wall. Check both ends with the real offset. directPark starts with zero nominal side clearance. None of these routes establishes the project's one-inch margin.
- Measure from the Pinpoint pose origin to the wheels, silver intake, corners and triangle in each position. Hand-check the swept envelope on both sides before any powered pass. Validate the 200 ms drop and 250 ms raise under load.
- Test the four stationary windows independently. Check upright tags, real turret alignment, speed recovery, blocker closing and pickup timing. Test both moving returns separately. Red and blue Hive coordinates come from Constants and are not exact half-turn copies.
- Log actual start, arrival, readiness, feed and park times on both sides with match batteries. Confirm timeout, stop and early-park behavior. The first logged red run reached the garden at 4.872 s and stopped at 7.833 s on a missed corridor endpoint after a Pinpoint I²C warning. The new settings have not been tested on the robot.
