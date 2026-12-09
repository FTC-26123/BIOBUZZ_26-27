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

Autonomous: BIOBuzz Auto, and the Turret Two Tip autos (Red, Blue, Menu).

**Settings are permanent.** Every change in any of these OpModes is written straight away to
`/sdcard/FIRST/biobuzz-settings.properties` on the Control Hub. It stays after STOP, after power-off and after
re-uploading code. Every OpMode, autonomous included, reads the same file.

## 0. Robot configuration names

In the Driver Station robot configuration, the names must be exactly:
`turret` (motor), `shooter` (motor), `intake` (motor), `transfer` (motor), `windmill` (continuous servo),
`limelight`, `pinpoint`, plus the four drive motors.

## 1. Motor directions (Robot Settings)

Robot on blocks. Open **Robot Settings**. The bottom of the short list is MOTOR DIRECTIONS. If any motor runs
backwards in later steps, flip it here (d-pad right/left). It saves at once.

## 2. Turret (Turret Test + Tune)

### 2a. Zero: the one thing that must always be right

The turret has no switch telling it where "forward" is. **It takes the position it is in when you press INIT
as zero (straight forward)**, and the limits are measured from that zero.

- Put a witness mark on the turret and the frame (tape or paint) that line up when it points straight forward.
- Line the marks up **before every INIT**: tests, TeleOp and autonomous.
- If the zero is wrong, the limits are wrong by the same amount. This is the only way the turret can be
  driven past a hard stop.

### 2b. Direction

1. Line up the marks, open **Turret Test + Tune**, press INIT then START.
2. With kP at 0 the stick uses plain power ("PLAIN POWER" on screen). Push the **right stick right**.
   The turret must turn **clockwise** (seen from above) and the angle must go **down** (negative).
3. If it is the other way, press **A** (TUNE screen), pick **Turret reversed**, d-pad right to flip it.
   Line the marks up again and **hold B for 1 s** (zero) on the MOVE screen.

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

### 2d. Tune the turret PID

TUNE screen (press A). Watch the result of each change with **Y / X** (jump +90 / -90 degrees).

1. **kP**: raise it (d-pad right; hold LB for bigger steps) until a 90 degree jump arrives quickly and just
   overshoots a little.
2. **kD**: raise it until the overshoot is gone.
3. **kS**: if it stops a degree or two short, raise kS until it just reaches the target.
4. **kI**: leave at 0 unless it always stops short and kS does not fix it.
5. **Max power**: lower it if it is violent, raise it if it is slow on big moves.

### 2e. Tracking check

1. Pick the alliance in INIT (X blue, B red). START.
2. MOVE screen: press **LT** for tracking. Point the robot so the camera sees one of our cells.
3. Drive with the left stick and turn the robot with the right stick. The turret must stay on the cell.
   The status line shows "Limelight + odometry" while it sees the tags and "Odometry only" when it does not.
4. Turn the robot all the way round. The turret must go the short way, and never past a limit.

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

- Line up the turret marks **before INIT**. The INIT screen says "Zeroed: keep the turret pointing STRAIGHT
  FORWARD until START".
- The turret tracks by itself all match.
- Two-controller TeleOp: driver 2's right stick turns it by hand while pushed. Let go and tracking takes over again.
- "Fire only when aimed" (Robot Settings, on by default): once the turret has found the cell, balls feed only
  when it is on target.

## Pre-match checklist

1. Battery charged (12.5 V or more).
2. Turret witness marks lined up before INIT.
3. Limelight Check: our alliance, centre spread GOOD, STEADY.
4. Turret Test + Tune: stick moves it both ways and stops at both limits.
5. Fire a few balls in Shooter Tune (hold RT): spread under 40.
