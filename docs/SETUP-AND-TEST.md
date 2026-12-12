# Setup and test guide

Everything on the Driver Station, what each one is for, and the order to set the robot up in.
Do the sections in order the first time. After that, use the pre-match checklist at the bottom.

## The OpModes

| Driver Station name | Group | What it is for |
| --- | --- | --- |
| Red TeleOp / Blue TeleOp | 26123 Red / Blue | Match, two drivers |
| Red TeleOp One Controller / Blue TeleOp One Controller | 26123 Red / Blue | Match, one driver |
| Turret Test + Tune | Setup | Turn the turret by stick, set its limits, tune it, check tracking |
| Limelight Check | Setup | Prove the camera reads our tags, centre and distance correctly |
| Shooter Tune (EASY + fine tune) | Setup | Robot tunes the flywheel by itself, then you fine tune |
| Robot Settings | Setup | Short list of the settings you change most; "all settings" behind Y |
| Shot Table (auto speed) | Setup | Build the distance -> flywheel speed table: stand at a distance, fire, adjust speed, A saves the row |
| Flower Ramp Tune | Setup | (Optional: turn on Robot Settings > Flower ramp > Enabled first) A switches the ramp up/down; d-pad sets the Up/Down angle 1 degree at a time and the speed (saved). Match TeleOp: G2 A (one controller: G1 d-pad left) |
| Motor / Servo Tester | Setup | Run each motor and the windmill servo on its own; B flips and saves its direction (turret: use Turret Test + Tune) |

Autonomous: BIOBuzz Auto, and the Turret Two Tip autos (Red, Blue, Menu).

**Settings are permanent.** Every change in any of these OpModes is written straight away to
`/sdcard/FIRST/biobuzz-settings.properties` on the Control Hub. It stays after STOP, after power-off and after
re-uploading code. Every OpMode, autonomous included, reads the same file.

## LED colours (the same in every OpMode)

| LED | Means |
| --- | --- |
| **RED** | Problem: a fault, the turret target is in its dead zone, a jam, hardware missing, a test failed |
| **YELLOW** | Working on it: spinning up, the turret turning or searching, tuning, moving |
| **GREEN** | Ready: OK to shoot, on target, test passed, saved, all hardware found |
| **WHITE flash** | Time: 30 s left (slow) / 10 s left (fast). Never hides RED. |
| off | Idle |

In the match TeleOp: GREEN = holding fire right now feeds a ball. During INIT: GREEN = everything found.

## 0. Robot configuration names

In the Driver Station robot configuration, the names must be exactly:
`turret` (motor), `shooter` (motor), `intake` (motor), `transfer` (motor), `windmill` (continuous servo),
`limelight`, `pinpoint`, plus the four drive motors.
Optional turret limit switches: `turretCW` (clockwise end) and `turretCCW` (counter-clockwise end), each as a
"REV Touch Sensor" or a "Digital Device" (see 2e).

## 1. Motor directions (Robot Settings)

Robot on blocks. Open **Motor / Servo Tester**: d-pad up/down picks a motor or the windmill servo, A runs it,
B flips its direction (saved at once, used everywhere). Check each one turns the right way.
The same switches are at the bottom of **Robot Settings** (MOTOR DIRECTIONS). The turret's direction is checked in
Turret Test + Tune (2b).

## 2. Turret (Turret Test + Tune)

### 2a. Zero: the one thing that must always be right

Without limit switches (2e) the turret has nothing telling it where "forward" is. **The first OpMode after the
robot is turned on takes the position the turret is in at INIT as zero (straight forward)**, and the limits are
measured from that zero.

- Put a witness mark on the turret and the frame (tape or paint) that line up when it points straight forward.
- Line the marks up **before the first INIT after turning the robot on**.
- **After that the zero is remembered** until the robot is turned off or the app restarts. TeleOp after
  autonomous keeps the autonomous zero, even though the turret stopped somewhere else; the INIT screen says
  "Zero kept from the last OpMode" with the current angle.
  - If the encoder was reset, the remembered zero is dropped and the INIT position is used again.
  - To re-zero on purpose: Turret Test + Tune, turret forward, **hold B for 1 s**.
- If the zero is wrong, the limits are wrong by the same amount. That is why the zero matters so much, and why the
  limit switches (2e) are the best fix.

### 2b. Direction

1. Line up the marks, open **Turret Test + Tune**, press INIT then START.
2. With kP at 0 the stick uses plain power ("PLAIN POWER" on screen). Push the **right stick right**.
   The turret must turn **clockwise** (seen from above) and the angle must go **down** (negative).
3. If it is the other way, the turret stops itself with "FAULT: Turret turns the WRONG WAY". Press **A** (TUNE
   screen), pick **Turret reversed**, d-pad right to flip it. Line the marks up again and **hold B for 1 s**
   (zero, clears the fault) on the MOVE screen.

### 2c. Limits (set them carefully, once)

Angles: **left = counter-clockwise = positive**, **right = clockwise = negative**.

1. Find what stops the turret first on each side: the wire/cable wrap, or a hard stop. Mark both.
2. On the MOVE screen, turn **left** slowly with the stick until the turret is about **10 degrees before** that
   point. **Hold LB for 1 s.** The left limit is saved **5 degrees inside** where the turret is.
3. Do the same to the **right**, then **hold RB for 1 s**.
4. Check the "Limits" line. Push the stick past each limit: the turret must slow down and stop before it.
5. You can also type the limits in by hand: TUNE screen, or Robot Settings > TURRET. Each side can be up to
   350 degrees.

How the code keeps it inside the limits, every time it moves (match, auto and tests):

- Targets are always clamped inside the limits.
- No power is ever sent outward at or past a limit.
- In the last **Slow zone** degrees (default 20) the outward power fades to zero.
- If it is turning outward too fast to stop in the room left, the outward power is cut early and the motor brakes.

Which way it turns: to any direction it takes the **shortest move that stays inside the limits**. Going from 0 to
+20 it turns 20 degrees, never round the other way to -340. It only goes the long way round when the short way
would cross a limit (for example from +260 to +280 with a 270 limit it goes to -80). Once it has picked a way
round it sticks with it, so a target directly behind cannot make it swap back and forth.

### 2d. Tune the turret (automatic)

1. Turn the turret near the middle of its travel: it needs 100 degrees of room each side.
2. MOVE screen: **hold START for 1 s**. Hands clear. It takes about a minute and does everything itself:
   - **kS start** (breakaway): power ramps up slowly each way until the turret has really moved 1 degree.
   - **kS and kV**: 10 runs at 5 powers, both directions, each until the speed is steady, then a straight-line
     fit. kS = friction while turning, kV = power per degree/second (keeps up while the robot turns).
   - **kP**: big (40 deg) and small (8 deg) steps with growing kP and some damping, then two in-between values
     around the best. Keeps the fastest that settles within 1 degree without overshooting.
   - **kD**: stronger kP with several amounts of damping; kept only if it settles faster.
   - **Final check**: the chosen gains do the steps again; if they fail it backs off 25% and checks again.
3. It saves by itself and shows the numbers. Any stick stops it. It waits for the turret to be completely still
   before each measurement.
   - A very sticky turret still gets its best gains, with a NOTE that it cannot always stop within 1 degree:
     look for binding.
   - FAILED means a hardware problem (does not move, or friction too uneven); the last few tries are listed.

How accurate it is (laptop benchmark: 60 random simulated turrets with encoder steps, speed noise, uneven loop
times and cable pull; `check-turret.ps1 -Benchmark`):

| | typical | worst |
| --- | --- | --- |
| kS (friction while turning) error | 7% | 34% |
| kV error | 4% | 19% |
| 90 degree move, time to within 1 degree | 0.51 s | 0.80 s |
| 10 degree move, time to within 1 degree | 0.19 s | 0.44 s |
| overshoot | 0.3 deg | 1.9 deg |
| finished | 60 of 60 | |
4. Check with **Y / X** (jump +90 / -90 degrees). To adjust by hand: TUNE screen (press A), then:
   - **kP** up = faster, but more overshoot.
   - **kD** up = less overshoot.
   - **kS** up if it stops a degree short.
   - **kV** up if it lags while the robot spins.
   - **kI**: leave at 0.

**Gearing:** the angle comes from the encoder and the gears. If the turret motor or gears are not a 117 RPM
goBILDA (1425.1 counts per turn) driving a 64 tooth gear into a 176 tooth ring, set **Motor ticks per rev**,
**Motor gear teeth** and **Turret gear teeth** on the TUNE screen. Check: jump +90 must turn the turret a real
quarter turn.

### 2e. Limit switches (optional: everything above works without them)

With a switch at each end of travel the turret finds its own zero, so the INIT position stops mattering.
The feature is **OFF until you turn it on**. With it off the switches are ignored and the turret works as in 2a-2d.

1. **Wire and configure** `turretCW` (clockwise end) and `turretCCW` (counter-clockwise end).
   - REV Touch Sensor: plug into a digital port and configure it on the **odd** channel of that port
     (for example port 0-1 -> channel 1).
   - Plain microswitch: configure it as a "Digital Device".
2. **Turn it on:** Robot Settings > TURRET > **Use limit switches** = ON (also on the Turret Test + Tune TUNE
   screen).
3. **Check the readings:** open Turret Test + Tune. The "Limit switches" line shows CW / CCW open or PRESSED.
   - Press each switch by hand and watch the right one change.
   - If a Digital Device shows the opposite, flip **Switch pressed = LOW** (TUNE screen).
   - MISSING means the configuration name is wrong.
4. **Calibrate once:**
   1. Line up the forward marks and INIT.
   2. Make sure the turret direction is right (2b).
   3. On the MOVE screen **hold BACK for 1 s**.
   4. The turret creeps clockwise to its switch, then counter-clockwise to the other switch. It records where
      each one clicks, sets the left/right limits 5 degrees inside them, and comes back to forward.
   5. It saves by itself. The "Limit switches" line then shows both switch angles.
5. **What it does from then on:**
   - A pressed switch always blocks power in its direction: a hardware stop that works even if the zero is wrong.
   - Every time a switch clicks, the turret re-zeros on it, which fixes any belt slip.
   - At START (match TeleOps, turret autonomous, test OpMode) it drives to the nearer switch to zero. It goes
     fast while far away and slow for the last 40 degrees. It skips this if a switch already zeroed it, and that
     zero is remembered from autonomous into TeleOp until the robot is turned off.
     Turn **Home at start** OFF if you would rather not move at START; it will then re-zero the first time it
     touches a switch.
   - Homing and calibration stop by themselves if the turret stalls for half a second, goes 25 degrees past where
     the switch should be, or takes too long. If that happens, check the switch. If it stalls at the start, raise
     **Home slow power**.

### 2f. Tracking check

1. Pick the alliance in INIT (X blue, B red). START.
2. MOVE screen: press **LT** for tracking. Point the robot so the camera sees one of our cells.
3. Drive with the left stick and turn the robot with the right stick. The turret must stay on the cell.
   The status line shows "Limelight + odometry" while it sees the tags and "Odometry only" when it does not.
4. Turn the robot all the way round. The turret must go the short way, and never past a limit.

What the tracking corrects for:

- **Camera delay:** each picture is matched to where the robot and turret were when it was taken.
- **Robot turning:** a feedforward (kV) on how fast the aim is moving, so it does not lag behind a spin.
- **Battery voltage:** turret power is scaled to 12 V.
- **Moving shots:** the ball keeps the robot's speed, so it aims that far back from the target to be carried onto
  it. Set **Ball speed in per s** (Robot Settings > Turret, all settings) to the ball's speed along the floor.
- **Not seen yet:** the turret first looks where it is, then turns 35 degrees, STOPS and looks for 0.7 s, and so
  on (+/-120 degrees, inside the limits), because the camera cannot read tags while turning. With any of our tags
  in view it holds still up to 3 s to confirm the cell. Settings: **Search when lost**, **Search range deg**,
  **Search step deg**, **Search look s**. The driver's stick always takes over.
- **Wrong TeleOp:** if the camera only sees the OTHER alliance's tags, the screen says
  "Seeing only BLUE tags, but this is RED. Wrong TeleOp / alliance?" (or the reverse).

### 2g. Safety faults

The turret switches itself OFF and shows "FAULT" (on every screen, and "!! TURRET OFF" in the match TeleOp) if:

- it gets real power but does not turn (encoder unplugged, turret jammed, on a hard stop), or
- it turns the opposite way to the power (motor direction wrong: flip **Turret reversed**).

Fix the cause, point the turret forward, and **hold B for 1 s** in Turret Test + Tune.

In the match TeleOp, pushing the stick into a limit stops at the limit. Keep pushing for half a second
(**Swing confirm s**) and it swings round the other way to the same direction.

### 2h. Checking the turret code on a laptop

The turret logic is tested on a laptop against a simulated turret (inertia, friction, braking, hard stops):

```powershell
powershell -ExecutionPolicy Bypass -File tools/turret/check-turret.ps1
```

The checks cover:

- limits never crossed (400 random runs)
- the shortest legal move
- that the kV feedforward helps tracking
- wrong-way and dead-encoder faults, and no false faults in normal driving
- switch calibration and homing, including a broken switch
- the auto-tune

Run it after changing any `Turret*` file.

## 3. Limelight (Limelight Check)

Nothing moves. Works in INIT.

1. Pick the alliance (X blue, B red). The screen shows which tag numbers are ours.
2. Show the camera tags of both alliances. "other alliance (ignored)" must count the other alliance's tags,
   and only ours appear in the tag list.
3. **How the centre is found:** each of our tags gives its own position, and its known place on the sticker
   (-6.5, -2.75, +2.75, +6.5 in from the centre) gives a "vote" for the centre. The votes are averaged.
   The Limelight's own target centre is never used (it jumps when a tag flickers). Each tag's vote is listed.
4. **Centre spread** = how far apart the votes are. GOOD is under 1.5 in. If it is BAD, the tilt or height in
   Robot Settings > Camera is wrong (tilt is 40 degrees, height 15.5 in).
5. **Tape test**: point the turret straight at a cell. Measure from the turret pivot to the point on the floor
   under the middle of the cell's tags. Set "tape" with the d-pad. "error" must be within 1.5 in.
   - Error that grows with distance: the tilt (Pitch) is off.
   - Error that is the same at every distance: "Lens forward of turret pivot" is off.
6. **Last 2 s** must say STEADY while the robot is still (seen 90% or more, distance within 1 in).

## 4. Shooter (Shooter Tune)

1. No balls in the shooter. Pick your most used speed with the d-pad. Press **A** and wait about 1.5 minutes.
   The robot checks the wheel turns the right way, measures kS and kV, picks kP, and decides on bang-bang
   by itself.
2. It shows **PASS** or **FAIL**. A FAIL cannot be saved, and the reason is on screen. On a PASS press **A** to
   save.
3. **Fine tune**: press **Y**. Change any number with the d-pad (LB = bigger steps, RB = smaller).
   - X starts or stops the wheel.
   - Y does a "ball test" (it cuts the power 0.12 s, then times the recovery and says what to change).
   - Hold RT to fire real balls. The spread of ball speeds should be under 40.
   - **A saves. B throws the changes away.**

## 5. Match

- First OpMode after turning the robot on (usually autonomous): line up the turret marks **before INIT**.
  After that the zero is kept, so TeleOp does not need the turret forward. The INIT screen always says which:
  "Zeroed here: the turret must point STRAIGHT FORWARD now" or "Zero kept from the last OpMode".
- The turret tracks by itself all match.
- Two-controller TeleOp: driver 2's right stick turns it by hand while pushed. Let go and tracking takes over again.
- "Fire only when aimed" (Robot Settings, on by default): once the turret has found the cell, balls feed only
  when it is on target.

## Pre-match checklist

1. Battery charged (12.5 V or more).
2. Turret witness marks lined up before the first INIT after power-on (with limit switches on and calibrated: it
   homes itself at START).
3. No "FAULT" on the turret line.
4. Limelight Check: our alliance, centre spread GOOD, STEADY.
5. Turret Test + Tune: stick moves it both ways and stops at both limits.
6. Fire a few balls in Shooter Tune (hold RT): spread under 40.
