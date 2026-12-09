# Easy tuning: do these 4 OpModes in order

Everything saves to Robot Settings on the robot. You don't need to rebuild anything.

## 1. `Flywheel Auto Tune (kS kV kP)` (Tuning). About 45 s, no balls
Use this first, because the other three steps only work if the flywheel holds its speed.
1. Dpad Up/Down: set the speed you shoot at most.
2. Press **A** and let it run. It finds kS and kV from 6 fixed powers. Then it tries kP values, each with a power cut that acts like a ball going through, and keeps the fastest kP that doesn't overshoot or wobble.
3. **A** saves the result. **B** throws it away.
4. Check it: load balls and hold **RT**. The screen lists each ball's flywheel speed at the moment it fed. If the spread is 40 or less, the balls will land in the same place.

If `line fit` says POOR, something is rubbing or the belt is slipping. Fix that first.

## 2. `Limelight Calibration EASY (no tape)` (Setup). About 60 s, no tape measure
1. Put the robot about 2.5 ft in front of a cell, facing its tags, with 4 ft clear behind it.
2. **Hold G1 RB.** The robot turns left and right, then backs up in 8 in steps, looking at the tags at every stop. Let go and it stops.
3. Look at `Tag wander`. 0.5 in or less is excellent. **A** saves. **B** starts over.

It works because a tag never moves. From the Pinpoint odometry it knows exactly how far the robot moved and turned, so it picks the pitch and forward offset that keep every tag still. In simulation it came within ±0.1° and ±0.25 in, which matches the old two-tape method. The old `Limelight Calibration (pitch + forward)` is still there as a backup.

## 3. `Aim Tuner (step by step)` (Setup)
These are the buttons from Brogan Pratt's auto-rotate video: hold **LT** to align, **B** changes the step size, **Dpad L/R** = kP, **Dpad U/D** = kD. **LB/RB** changes the page. **A** saves.

| Page | What to do |
| --- | --- |
| 1 Direction | Hold LT. The robot must turn toward the cell. If it doesn't, press X. |
| 2 kP | kD is off here, as in the video. **Y** = test: the robot turns itself 15° away and times how it comes back. Raise kP until the screen says "overshoots", then back off. Or press **X** = AUTO-FIND. |
| 3 kD | Add a little kD until the overshoot is gone. If the screen says JITTER, it's too much. **X** = AUTO-FIND. |
| 4 Min power | **Y** measures the smallest turn power that moves the robot, so it never stalls just short of the target. |
| 5 Tolerance | Hold still facing the target, then press **X**. The stop and fire angles get set from how much the camera reading jiggles. |
| 6 Save | **A**. Then drive around holding LT to check it, like the video's final demo. |

## 4. `Two Driver Shot Builder` (Setup)
**G1** has exactly the One Controller TeleOp buttons. **G2** runs the shooter and the intake, and builds the arc.

1. **Close spot.** Aim (click a LEFT stick). G2 presses **RT** to fire **one** ball, then marks it: **A** scored, **X** short, **Y** long. The robot picks the next speed itself. When the screen says WINDOW FOUND, press **B** to save. This takes about 8 balls.
2. **Far spot,** at least 18 in farther. Do the same thing. Now it fits the real launch angle and scale, so the arc is known.
3. **Dpad Up = CHECK mode.** Drive anywhere, aim and fire. The speed comes from the arc. If a spot keeps missing, switch back to FIND there and save that spot too. **Dpad Down** undoes the last spot.

## Shooting fixes (automatic, in every OpMode including auto)
- **First ball:** it now waits until the flywheel has stayed at speed for `First ball settle s` (0.30 s). Before, it fired the moment the speed first touched the window while it was still rising. If ball 1 still lands differently from balls 2-4, set `First ball extra speed` to + if it's short or - if it's long. Both are in Robot Settings > Shooter gate.
- **Stuck last ball:** if the feed is open for `Stuck kick after s` (0.6 s) and no ball goes through, the transfer and windmill back up for a moment. Then the transfer hits the ball at 1.5x speed with no soft start, which throws it across the gap. It tries up to 3 times, which is well inside auto's 2.5 s "no ball" timeout. The settings are in Robot Settings > Intake (`Kick ...`).
  This should help a lot. A ball resting in a dead zone is still really a mechanical problem, though. If it keeps happening, extend the transfer belt or add a flap or ramp so the last ball can't sit in the gap.
