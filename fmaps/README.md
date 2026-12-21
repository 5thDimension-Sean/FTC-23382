# BIOBUZZ Limelight maps

Choose the filename by the raised cell on each alliance. Scoring means the scoring table side. Each file contains all 16 tags. Use the matching map on Limelight pipeline 0 and configure 36h11 with 82.55 mm tags and the centered turret camera pose from Constants.java.

In standalone 23382 Teleop, stop with the intake pointing down on Panels and click G1 L3, or point right and click G1 R3. Watch Hive updates and Tag field X/Y/deg. Automatic tracking uses camera-relative tag pairs and works independently of map selection. A manual tape reference overrides automatic updates.

G1 Y requests an absolute MegaTag2 reset. Verify the loaded map matches both Hives first. After a tip, wait for the Hives to settle and change maps before using Y again. TeleOp does not switch maps. Check field coordinates at a measured position before relying on them.

Run python tools/biobuzz_fmaps.py to regenerate. The model uses the local field STEP sticker reference edges, 25.5 inch Hive spacing and figures 9-10, 9-15 and 9-17 in the [FIRST manual](https://ftc-resources.firstinspires.org/ftc/game/manual/). The field origin is the center of the tile surface. Positive X points to the audience, positive Y to blue and positive Z up. The nominal raised row is 13.1065 inches from the centerline and 49.7868 inches above the tiles. Verify these dimensions on your field.
