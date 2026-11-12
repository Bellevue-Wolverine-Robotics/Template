# Template

WPILib template project with swerve and vision support.

## DriverStation Controller Bindings

### Driver Controller (Port 0)

| Name                    | Action                | Simulation Keyboard Button | Raw Axis   |
|-------------------------|-----------------------|----------------------------|------------|
| Left Controller X Axis  | Move Left/Right       | A (Left), D (right)        | Joystick 0 |
| Left Controller Y Axis  | Move Forward/Backward | w (Forward), S (Backward)  | Joystick 1 |
| Right Controller X Axis | Rotate                | Left Arrow, Right Arrow    | Joystick 2 |
| Right Trigger           | Point at Hub          | Up Arrow                   | Joystick 5 |
| Menu Button             | Reset Heading         | R                          | Button 0   |
| Menu Button             | Align to Outpost      | Z                          | Button 6   |

## CAN ID Assignments

### Drivebase (IDs 1-12)

| Module      | Drive Motor ID | Angle Motor ID | Encoder ID |
|-------------|----------------|----------------|------------|
| Front Left  | 10             | 11             | 12         |
| Front Right | 7              | 8              | 9          |
| Back Left   | 4              | 5              | 6          |
| Back Right  | 1              | 2              | 3          |

### Other (IDs 13)

| ID | Device         |
|----|----------------|
| 13 | Pigeon 2.0 IMU |

## Smart IO Port Assignments

| Port | Device                |
|------|-----------------------|
| 1    | Addressable LED Strip |