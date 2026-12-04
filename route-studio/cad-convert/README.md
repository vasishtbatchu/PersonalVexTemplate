# Rebuilding the robot / field models from STEP

Route Studio ships two pre-converted models next to the page: `robot.json` + `robot.0.b64.txt`
(from `4610JOverrideV3.step`) and `field.json` + `field.0.b64.txt` (from the official
V5RC Override field CAD `276-9250-000`). To rebuild after the CAD changes:

```bash
pip install cadquery-ocp numpy          # native OpenCascade (the in-browser one runs out of memory on files this big)
npm install meshoptimizer@0.21.0
python step2raw.py 4610JOverrideV3.step robot_raw 0.02 0.45
python step2raw.py field.step field_raw 0.04 0.5
node pack.js robot_raw out robot 0.01 robot_cfg.json
node pack.js field_raw out field 0.02 field_cfg.json
base64 -w 0 out/robot.0.bin > robot.0.b64.txt   # artifacts don't serve raw binaries; update "files" in robot.json to match
```

- `robot_cfg.json`: turns the CAD (Z up, claw end on -Y) into the planner's robot frame: +Y forward,
  origin at the middle of the drivetrain wheels (CAD 0.95, -4.75), and drops parts below the floor.
- `field_cfg.json`: maps the field CAD (Y up) to the 0..144 frame, drops hardware and the
  alliance-station supply outside the field, colours parts by their product names (the field STEP has
  no colours of its own), and tags the pins seated in the neutral goals so they hide in skills.
