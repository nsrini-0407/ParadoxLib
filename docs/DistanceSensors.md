# Distance-sensor wall resets

Odometry adds up small movements, so its error only grows, and it starts with
whatever error the robot was placed with. A V5 Distance Sensor pointed at a
field wall measures position directly. `chassis.resetFromWall()` uses one
reading to correct one coordinate of the pose, at any spot on the field.

Nothing in the routines calls it yet. It does nothing until you add a call.

## 1. Mount the sensors

- Point each sensor straight out of one side of the robot: front, back, left or
  right. Square to the chassis matters more than anything else here.
- Nothing on the robot may cross the beam, including the lift at any height it
  will be at when you reset.
- Check the readings on a real field before trusting them. The perimeter's
  clear panels can read less steadily than its solid rails; if the numbers
  jump, move the sensor so the beam lands on a rail.

## 2. Tell the code where they are

In [`src/robot-config.cpp`](../src/robot-config.cpp):

```cpp
pros::Distance backDist(6);          // the port it is really plugged into

//                    sensor      right  forward  facing  name
WallSensor backWall{ &backDist,    0.0,   -6.5,   180.0, "back" };
```

| Field     | Meaning |
|-----------|---------|
| `right`   | Inches from the tracking centre to the sensor's **front face**, positive toward the robot's right. |
| `forward` | Same, positive toward the robot's front. |
| `facing`  | Which way it looks, degrees clockwise from forward: `0` front, `90` right, `180` back, `-90` left. |

The tracking centre is the point your `TrackingWheel` offsets are measured
from. Measure the sensors from that same point.

The ports in the repo (4, 5, 6) and the zero offsets are placeholders. Until
you replace them every reset is refused and the pose is left alone.

## 3. Check they read

Call `printWallReadings()` from a controller button in `opcontrol()` with the
terminal open. Push the robot toward and away from a wall and compare against a
tape measure from the sensor face.

```cpp
if (master.get_digital_new_press(DIGITAL_Y)) printWallReadings();
```

**Do this first:** run `chassis.measureWheelDiameter(master)`. The sensors
measure real inches. If the tracking wheels are configured as 2.0 in but are
really 2.125 in, odometry is 6% short everywhere, and a reset 24 in from where
you taught the wall would "correct" about 1.4 in that is not an error.

## 4. Teach the walls

Your coordinates are relative to wherever `setPose(0, 0, 0)` is called, so the
walls have to be located in that same frame. `learnWall` does it for you.

Place the robot exactly as it starts a match, then run this once (a spare
controller button works):

```cpp
chassis.setPose(0, 0, 0);
chassis.learnWall(backWall, Wall::Y);        // prints:  wallY(-7.42)
chassis.learnWall(sideFrontWall, Wall::X);   // prints:  wallX(-23.10)
```

Which axis: a wall is an **X** wall if it runs along a line of constant x, a
**Y** wall if it runs along constant y. At heading 0 the front and back sensors
see Y walls and the side sensors see X walls. At heading ±90 it is the other
way round. If you pick the wrong one, `learnWall` says the beam is far from
square to that wall.

Copy the printed `wallX(...)` / `wallY(...)` values into your routine.

## 5. Use it in a routine

Fix placement error at the start:

```cpp
chassis.setPose(0, 0, 0);
chassis.resetFromWall(backWall, wallY(-7.42));
chassis.resetFromWall(sideFrontWall, wallX(-23.10));
```

Fix drift part-way through, once the robot has stopped near a wall:

```cpp
chassis.turnToAngle(-90, 800);
chassis.resetFromWall(backWall, wallX(31.5));   // facing -90, the back sensor now sees an X wall
```

Each call takes about 150 ms (five readings). It returns a result you can
check:

```cpp
WallResetResult res = chassis.resetFromWall(backWall, wallY(-7.42));
if (!res.ok) printf("no reset: %s\n", res.reason);
```

Every call prints one line saying what it read and how far it moved the pose,
or why it refused.

### Mirrored routines

Your routines flip x with `r`. A wall's x flips with it, and so does which side
of the robot faces it:

```cpp
// rightSideWall would be a second sensor you add, facing 90
chassis.resetFromWall(r == 1 ? rightSideWall : sideFrontWall, wallX(-23.10 * r));
```

With sensors on one side only, the mirrored routine can use that reset only
where the robot is turned so that side faces a wall.

## When a reset is refused

A refused reset changes nothing.

| Reason printed | What it means |
|----------------|---------------|
| sensor not reading | Unplugged, wrong port, nothing in view, or outside `minRange`–`maxRange`. |
| robot still moving | Faster than `maxSpeed` / `maxTurnRate` after `settleTimeoutMs`. The sensor lags a few tens of ms, which is inches at speed. |
| beam is not square enough to that wall | More than `maxSkewDeg` off square. Usually the wrong axis, or the robot is not facing the way you assumed. |
| readings disagree with each other | Spread over `maxSpread`. Something moved through the beam, or the robot was moving. |
| correction larger than maxCorrection | It would move the pose more than 6 in. It is seeing a game object, another robot, or a different wall. |
| heading is not trusted right now | The IMU is down and the wheel fallback is not verified. |

Loosen a guard for one call when you have a reason to:

```cpp
chassis.resetFromWall(backWall, wallY(-7.42), {.maxCorrection = 10, .maxSkewDeg = 30});
```

## How accurate it is

- The reset uses the IMU heading. Square to the wall, a 1° heading error moves
  the result by about 0.005 in at 24 in, so heading matters little. At the 20°
  skew limit the same 1° is worth about 0.15 in.
- The sensor's own error grows with distance (VEX quotes about 5% beyond
  200 mm). Reset off walls within about 2 ft, and teach each wall at roughly
  the distance you will reset from, so a constant sensor offset cancels.
- It corrects position only. Heading still comes from the IMU.
