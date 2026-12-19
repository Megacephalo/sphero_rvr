## Context

A terminal reports key presses and their auto-repeat, never key releases. The desktop waits for an
initial delay (about 0.5 s) before it repeats a held key, then repeats it about 30 times per second.

## Decisions

**D1. Two hold times.** After the first press a direction stays active for 0.6 s, long enough to
bridge the initial delay. Once the key repeats, it stays active for only 0.2 s after the last
repeat. A single tap therefore moves the robot for 0.6 s, but a held key stops it within 0.2 s of
its release. One common value would either stutter at the start or stop late.

*Alternative:* a global keyboard hook reports releases, but it would also drive the robot while
another window has the focus.

**D2. Locked by default.** Enter unlocks driving, and only with a healthy link. An unhealthy link
locks it again, and the user has to unlock it on purpose; it never resumes by itself.

**D3. Link health from what matters for `/cmd_vel`.** The link is healthy when a `TwistStamped`
subscriber exists on `/cmd_vel`, the last `/odom` arrived within 0.5 s, and the delay (local clock
minus the `/odom` stamp) is within ±0.3 s. The delay contains the clock difference. A laptop clock
that is behind makes the controller drop commands, and one that is ahead prolongs its watchdog, so
both directions lock driving. The delay is the smallest of the last 10 samples, so that single
Wi-Fi spikes do not lock it.

**D4. Silent when locked.** While unlocked the program publishes at 20 Hz, zeros included. When it
locks or exits it publishes zeros for 0.3 s and then nothing, so it does not fight other publishers.

**D5. Logic apart from ROS and curses.** Key map, drive state, link state and screen text are plain
Python with time passed in as an argument. Only `node.py` imports ROS and only `screen.py` imports
`curses`.

## Risks

- Connection lost while driving: the final zeros cannot arrive. `diff_drive_controller` stops the
  robot 0.5 s after the last command's timestamp.
