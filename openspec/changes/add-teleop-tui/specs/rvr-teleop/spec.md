## ADDED Requirements

### Requirement: Locked until the user unlocks it
The teleop program SHALL start locked and SHALL publish no motion command until the user unlocks it.
Unlocking SHALL succeed only while the link to the robot is healthy.

#### Scenario: Keys do nothing while locked
- **WHEN** the program has just started and a direction key is pressed
- **THEN** no command is published

#### Scenario: Unlock with a healthy link
- **WHEN** the link is healthy and the user presses Enter
- **THEN** driving is unlocked and zero velocity is published until a direction key is pressed

#### Scenario: Unlock refused
- **WHEN** the link is not healthy and the user presses Enter
- **THEN** driving stays locked and the reason is shown

### Requirement: Hold to drive
A direction SHALL stay active for 0.6 s after its first key press and, once the key repeats, for
0.2 s after the last repeat. Afterwards the commanded velocity SHALL be zero.

#### Scenario: Held key drives without a gap
- **WHEN** a direction key repeats every 33 ms after an initial delay of 0.5 s
- **THEN** the commanded velocity does not drop to zero while the key is held

#### Scenario: Released key stops the robot
- **WHEN** the last repeat of a held key was more than 0.2 s ago
- **THEN** the commanded velocity is zero

#### Scenario: Single tap
- **WHEN** a direction key is pressed once
- **THEN** the commanded velocity is zero from 0.6 s after the press

#### Scenario: Stop key
- **WHEN** S or Space is pressed while a direction is active
- **THEN** the commanded velocity is zero immediately

### Requirement: Direction keys
W or up SHALL command forward, X or down backward, A or left a left turn and D or right a right turn.

#### Scenario: Backward key
- **WHEN** driving is unlocked and X is pressed
- **THEN** the commanded forward velocity is negative

### Requirement: Limited speed
The commanded speed SHALL start at 0.2 m/s and 1.0 rad/s, and SHALL never exceed the configured
maximum, by default 0.5 m/s and 2.0 rad/s.

#### Scenario: Speed is capped
- **WHEN** the faster key is pressed 50 times
- **THEN** the speed settings equal the configured maximum

### Requirement: Link supervision
The program SHALL lock driving when no `geometry_msgs/msg/TwistStamped` subscriber exists on
`/cmd_vel`, when `/odom` has not arrived for more than 0.5 s, or when its delay is outside ±0.3 s.
It SHALL NOT unlock again by itself.

#### Scenario: Odometry stops
- **WHEN** driving is unlocked and the last `/odom` is older than 0.5 s
- **THEN** driving is locked, the reason is shown, and it stays locked when `/odom` returns

#### Scenario: Clocks disagree
- **WHEN** the `/odom` stamps are 2 s ahead of or behind the local clock
- **THEN** driving cannot be unlocked and the reason names the clocks

#### Scenario: Robot expects another type
- **WHEN** the only `/cmd_vel` subscriber uses `geometry_msgs/msg/Twist`
- **THEN** driving cannot be unlocked

### Requirement: Stop on lock and exit
When driving is locked or the program exits, it SHALL publish zero velocity for 0.3 s and then
publish nothing.

#### Scenario: Exit while driving
- **WHEN** the user quits while a direction is active
- **THEN** the last commands published are zero

### Requirement: Works end to end
The program SHALL drive the stack through `/cmd_vel` with timestamped commands in the frame
`base_link`.

#### Scenario: Mock robot driven from a terminal
- **WHEN** the program runs in a terminal against `rvr.launch.py hardware:=mock`, is unlocked, and the forward key is held for 2 s
- **THEN** `/odom` moves forward, the wheels stop after the key is released, and the program exits with code 0 on Esc
