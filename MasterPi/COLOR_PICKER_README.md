# Color Picker Feature

This document explains the new color picker behavior added to the MasterPi project.

## Summary

The project already had two related behaviors:

- `functions/color_tracking.py`: tracks a colored object and keeps it centered.
- `functions/color_sorting.py`: detects a colored object and performs a pickup/sorting sequence.

The missing behavior was a single mode that:

1. Detects a target-colored object.
2. Moves the mecanum chassis until the object is centered in the camera frame.
3. Converts the centered image coordinate into the robotic arm coordinate system.
4. Uses inverse kinematics to pick up the object.

That behavior was added as:

- `functions/color_picker.py`

It is registered as function ID `7` in the runtime loader.

## Files Changed

### `functions/color_picker.py`

New behavior module.

Main responsibilities:

- Detect the largest matching color blob in the camera frame.
- Use LAB color thresholds from `lab_config.yaml`.
- Move the chassis with PID control until the object is centered.
- Convert image coordinates to arm coordinates with `convertCoordinate(...)`.
- Run an inverse-kinematics pickup sequence.
- Stop after one successful pickup so the robot does not repeatedly try to pick up the same held object.

### `functions/running.py`

Registered the new behavior in the function table:

```python
7: color_picker
```

This lets the existing app/RPC runtime load the color picker with:

```text
LoadFunc(7)
```

### `rpc_server.py`

Added board and inverse-kinematics wiring for `color_picker`.

Also added a new RPC method:

```python
ColorPicker(*target_color)
```

This lets clients choose target colors, for example:

```text
ColorPicker("red", "green", "blue")
```

## How It Works

### 1. Color Detection

The module reads color thresholds from:

```text
lab_config.yaml
```

By default it looks for:

```python
("red", "green", "blue")
```

For every frame, it:

- resizes the image to `640x480`
- blurs it
- converts it from BGR to LAB
- thresholds each target color
- applies open/close morphology
- finds contours
- selects the largest valid contour

### 2. Chassis Centering

Once a target is found, the module calculates the detected object's center.

If the object is not centered, it uses two PID controllers:

- X-axis PID for left/right correction
- Y-axis PID for forward/back correction

The mecanum chassis is moved with:

```python
car.translation(x_speed, y_speed)
```

The robot considers the object centered when it stays within:

```python
CENTER_TOLERANCE_X = 30
CENTER_TOLERANCE_Y = 30
```

for:

```python
CENTER_STABLE_FRAMES = 8
```

### 3. Image Coordinate To Arm Coordinate

After centering, the module converts the detected image coordinate into arm-space coordinates:

```python
last_world = convertCoordinate(center_x, center_y, (img_w, img_h))
```

This uses calibration data from:

```text
CameraCalibration/map_param.npz
```

The conversion depends on the existing camera calibration and physical camera/arm setup.

### 4. Pickup Sequence

The pickup sequence uses inverse kinematics through:

```python
AK.setPitchRangeMoving(...)
```

The sequence is:

1. Stop the chassis.
2. Move the arm above the object.
3. Open the gripper.
4. Lower the arm.
5. Close the gripper.
6. Lift the object.
7. Move to a carry position.

The main tuning constants are:

```python
GRIPPER_CLOSED = 1500
GRIPPER_OPEN = 2000
APPROACH_Z = 10
PICK_Z = 2
LIFT_Z = 10
CARRY_POSITION = (0, 8, 12)
```

## Usage

Start the main MasterPi program on the robot:

```bash
python3 /home/pi/MasterPi/MasterPi.py
```

Then use the existing JSON-RPC flow:

```text
LoadFunc(7)
StartFunc()
ColorPicker("red", "green", "blue")
```

If `ColorPicker(...)` is not called, the behavior defaults to:

```python
("red", "green", "blue")
```

To target only one color:

```text
LoadFunc(7)
StartFunc()
ColorPicker("red")
```

To stop:

```text
StopFunc()
UnloadFunc()
```

## Verification Performed

The changed Python files were syntax-checked with:

```bash
python3 -m py_compile \
  MasterPi/functions/color_picker.py \
  MasterPi/functions/running.py \
  MasterPi/rpc_server.py
```

This passed successfully.

## What Still Needs Hardware Testing

The pickup behavior could not be fully tested without the physical MasterPi robot.

The following should be tested and tuned on hardware:

- Whether the chassis moves in the expected direction while centering.
- Whether `convertCoordinate(...)` maps the centered object to the correct arm position.
- Whether `PICK_Z` is low enough to grip the object but not hit the table.
- Whether `APPROACH_Z` and `LIFT_Z` provide enough clearance.
- Whether `GRIPPER_OPEN` and `GRIPPER_CLOSED` match the actual gripper mechanics.
- Whether the selected object size threshold avoids false detections.
- Whether the robot should release the object somewhere after pickup.

## Tuning Checklist

Start with slow, safe values and test with the robot lifted or with wheels clear if needed.

Recommended first checks:

1. Load function `7` and verify the camera overlay detects the correct color.
2. Check that the chassis moves the object toward the frame center.
3. If movement is reversed, adjust the sign in `_set_chassis_follow_speed(...)`.
4. Once centering works, test the arm approach position with the gripper high.
5. Tune `PICK_Z` gradually lower until the gripper reaches the object.
6. Tune `GRIPPER_OPEN` and `GRIPPER_CLOSED`.
7. Add a release/drop-off step if the object should be placed somewhere after pickup.

## Current Limitations

- The module assumes the camera calibration and `map_param.npz` are valid.
- A single RGB camera cannot measure true object depth by itself; the code relies on the existing calibrated pixel-to-arm coordinate mapping.
- The behavior stops after one pickup.
- The default target colors are red, green, and blue.
- The pickup sequence is conservative and may need mechanical tuning.

## Possible Next Improvements

- Add a configurable drop-off coordinate.
- Add a reset command to allow repeated pickups.
- Add object-size filtering per color.
- Add a safer dry-run mode that centers and computes IK without closing the gripper.
- Add RPC parameters for `PICK_Z`, `APPROACH_Z`, and gripper pulse values.
- Add camera overlay text for centering state, IK target, and pickup status.
