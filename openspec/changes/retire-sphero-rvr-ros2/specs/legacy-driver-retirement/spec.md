## ADDED Requirements

### Requirement: Legacy package absent
The workspace SHALL NOT contain the `sphero_rvr_ros2` package once this change is applied.

#### Scenario: colcon no longer finds the package
- **WHEN** `colcon list` runs at the workspace root
- **THEN** `sphero_rvr_ros2` is not listed

### Requirement: No remaining references
The workspace and the dev kit SHALL contain no launch file, script, alias, configuration or
documentation that references `sphero_rvr_ros2`, `rvrp_node` or the legacy topics
`sphero/odom/unfiltered` and `sphero/imu`, except the migration notes.

#### Scenario: Reference sweep
- **WHEN** the workspace and the dev kit home directory are searched for those names
- **THEN** the only matches are in the migration section of the `sphero_rvr` READMEs

### Requirement: Migration documented
The `sphero_rvr` root README (English and Traditional Chinese) SHALL include a migration table
mapping each legacy topic and parameter to its replacement.

#### Scenario: Migration table present
- **WHEN** the README files are inspected
- **THEN** both contain a table mapping `sphero/odom/unfiltered` → `/odom` (or `/odometry/filtered`), `sphero/imu` → `/imu/data`, and `port ID` → hardware parameter `port`
