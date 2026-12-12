# Autonomous programs

Every auton uses the same parts as the turret TeleOps. The turret tracks the cell with the Limelight, or with
odometry when the cell is not in view. It aims ahead of the target when the robot is moving. The flywheel speed comes
from the distance through the shot model and shot table.

There are 12 OpModes: six plans, each with a Red and a Blue version. They are in the Driver Station groups
**26123 Red** and **26123 Blue**.

| OpMode | Start | What it does |
| --- | --- | --- |
| UP: Shoot 4 + Park | UP | Drives forward to the shot mark and shoots all 4 balls, starting while still rolling. Then it parks. |
| DOWN: Wait for Tip, Shoot + Park | DOWN | Drives forward and watches our lowered cell. It feeds balls only while the camera confirms the cell is UP. At 25.0 s it parks, even if it is in the middle of a volley. |
| UP: Shoot 3 + Garden + Shoot if UP + Park | UP | Shoots 3 balls and keeps 1. Takes 3 balls from our garden with a slow pass. Goes back to the mark: if our cell is still UP it shoots everything, otherwise it parks. |
| UP: Shoot 3 + Garden + UP or Other Cell + Park | UP | Same as above. If our cell has tipped, it goes up the left lane to the DOWN-side mark, checks that cell is UP, and shoots there before parking. |
| UP: Park Only / DOWN: Park Only | UP / DOWN | Parks only. |

**Starts.** Every UP auton starts from the same spot, and so does every DOWN auton. The robot's back is on the wall
and it faces the Hive. Point the turret straight forward before INIT. INIT shows the start position in field metres.

**Parking.** The robot always enters the zone from the side it started on. UP robots come from below, front first;
DOWN robots come from above. It drives a slow, straight slide until the bumper is `PARK_DEPTH_IN` (3 in) inside the
zone, stops `PARK_WALL_GAP_IN` (2.5 in) from the wall, and stays in its own half. A teammate may already be parked in
the other half.

**Time.** Each loop first checks whether the robot must leave now to be parked by 29.5 s. If so it parks, whatever it
was doing. For the DOWN auton, 25.0 s or later always means park. A tip confirmed at that moment, or after it, is
never shot at.

**Settings.** Defaults are in `Auton/AutoConfig.java` and can be changed in Robot Settings, in the groups "Auto
shooting", "Auto camera", "Auto DOWN side", "Auto garden", "Auto parking" and "Auto timing". All positions and paths
are in `Auton/AutoField.java`.

**Measure on the robot first:**

- Robot length and width
- Intake mouth width and roller reach. These decide where the garden pass stops so it takes exactly 3 balls.
- `BASKET_UP_TAG_HEIGHT_IN`: the tag height that separates UP from DOWN.

**Route check.** Run this after any change to the paths or sizes:

```powershell
.\tools\auton\check-auto-routes.ps1
```

It drives the robot footprint along every path, and along the "out of time" park from every point of every path. It
checks the walls, the Hive frame, the four flower pots, a parked teammate and the parking rules. It must say PASS.
