# Autonomous programs

Every auton uses the same parts as the turret TeleOps. The turret tracks the cell with the Limelight, or with
odometry when the cell is not in view. It aims ahead of the target when the robot is moving. The flywheel speed comes
from the distance through the shot model and shot table.

There are 12 OpModes: six plans, each with a Red and a Blue version. They are in the Driver Station groups
**26123 Red** and **26123 Blue**.

| OpMode | Start | What it does |
| --- | --- | --- |
| UP: Shoot 4 + Park | UP | Shoots all 4 balls from the start spot without driving, then drives forward and parks. |
| DOWN: Wait for Tip, Shoot + Park | DOWN | Stays on the start spot and watches our lowered cell. It feeds balls only while the camera confirms the cell is UP. Then it drives forward and parks. At 25.0 s it parks, even in the middle of a volley. |
| UP: Shoot 3 + Garden + Shoot if UP + Park | UP | Shoots 3 balls from the start spot and keeps 1. Takes 3 balls from our garden with a slow pass. Goes back to the start spot, 2 in off the wall: if our cell is still UP it shoots everything, otherwise it parks. |
| UP: Shoot 3 + Garden + UP or Other Cell + Park | UP | Same as above. If our cell has tipped, it goes up the left lane to the DOWN-side start spot, 2 in off the wall, checks that cell is UP, and shoots there before parking. It goes only if its time estimate allows. |
| UP: Park Only / DOWN: Park Only | UP / DOWN | Parks only. |

**Starts.** Every UP auton starts from the same spot, and so does every DOWN auton. The robot's back is on the wall
and it faces the Hive. Point the turret straight forward before INIT. INIT shows the start position in field metres.

**Shooting spot.** Every volley is shot from the start spot: the robot does not drive forward to shoot. The flywheel speed comes from that distance through the shot model and shot table. The robot drives forward only to park, or to reach the garden.

**Parking.** The robot always enters the zone from the side it started on. UP robots come from below, front first;
DOWN robots come from above. It drives a slow, straight slide until the bumper is `PARK_DEPTH_IN` (7 in) inside the
zone, stops `PARK_WALL_GAP_IN` (6.5 in) from the side wall, and stays in its own half. A teammate may already be parked in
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

**Recovering on its own.** Nothing that goes wrong makes an auton give up and park early. The only reasons to park
are the clock, a finished volley, or a cell that the camera actually SEES down.

| Problem | What the auton does |
| --- | --- |
| Pinpoint bad read or pod flicker | Stops the wheels and the feed while the readings are bad. Carries on when they are good again, restarting the current drive leg from the real position. |
| Robot blocked or wheels slipping on a leg | After `STALL_SEC` (1.2 s) without getting closer, starts the leg again from where the robot is. After `STALL_RETRIES` (3) restarts, keeps the spot it reached and goes on to the next waypoint. |
| Feed open but no ball counted | Restarts the feed, up to `FEED_RETRIES` (2) times, before counting the robot as empty. Volleys have no time limit of their own. |
| Pushed off the shot mark mid-volley | Drives back onto the mark after `RECENTRE_AFTER_SEC` (1 s). The volley carries on. |
| Turret cannot settle on target | After `TURRET_LOOSEN_AFTER_SEC` (1.5 s), allows `TURRET_LOOSE_SCALE` (2) times the aim tolerance. |
| Garden auton cannot see the cell at the mark | Keeps looking. Then uses the last state seen this match; a cell never seen counts as UP. It shoots, and stops only if the cell shows DOWN. |

The one exception is a turret safety fault: an unplugged encoder, a jam or a reversed motor. The turret then stays
unpowered, so the auton drives and parks but does not shoot. Fix the turret and run the auton again.
