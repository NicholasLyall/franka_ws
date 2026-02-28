# robot_skills_api_client

Pure Python HTTP client for `robot_skills_api_server`. No ROS2 dependencies.

## Install (pip)

```bash
cd src/crl_paper_1/robot_skills_api/robot_skills_api_client
pip install -e .
```

## Install (ROS2/colcon)

```bash
colcon build --packages-select robot_skills_api_client
source install/setup.bash
```

## Usage

```python
from robot_skills_api_client import RobotSkillsAPIClient

client = RobotSkillsAPIClient("http://localhost:5001")

# Health check
if client.health_check():
    success, message = client.pick_cube_robot_skill(prompt="small red cube", cube_size=0.04)
    print(f"Result: {success}, {message}")
```

## API Functions

- `health_check() -> bool`
- `pick_cube_robot_skill(prompt: str, cube_size: float) -> tuple[bool, str]`
- `stack_cube_robot_skill(prompt: str, base_cube_size: float, picked_cube_size: float) -> tuple[bool, str]`
- `mtc_pick_cube(frame_id, position_x, position_y, position_z, orientation_x, orientation_y, orientation_z, orientation_w, side_length) -> tuple[bool, str]`
- `mtc_place_cube(frame_id, position_x, position_y, position_z, orientation_x, orientation_y, orientation_z, orientation_w, side_length) -> tuple[bool, str]`
- `mtc_pull_cube(frame_id, position_x, position_y, position_z, orientation_x, orientation_y, orientation_z, orientation_w, cube_size, min_pull_distance, max_pull_distance) -> tuple[bool, str]`

## Usage Examples

### Pick cube robot skill

```python
success, message = client.pick_cube_robot_skill(
    prompt="small red cube",
    cube_size=0.04,
)
```

### Stack cube robot skill

```python
success, message = client.stack_cube_robot_skill(
    prompt="blue cube",
    base_cube_size=0.04,
    picked_cube_size=0.04,
)
```

### MTC pick cube

```python
success, error_message = client.mtc_pick_cube(
    frame_id="world",
    position_x=0.63,
    position_y=0.23,
    position_z=0.05,
    orientation_x=0.0,
    orientation_y=0.0,
    orientation_z=0.29552,
    orientation_w=0.95534,
    side_length=0.04,
)
```

### MTC place cube

```python
success, error_message = client.mtc_place_cube(
    frame_id="world",
    position_x=0.63,
    position_y=0.23,
    position_z=0.05,
    orientation_x=0.0,
    orientation_y=0.0,
    orientation_z=0.29552,
    orientation_w=0.95534,
    side_length=0.04,
)
```

### MTC pull cube

```python
success, error_message = client.mtc_pull_cube(
    frame_id="world",
    position_x=0.572811,
    position_y=-0.386542,
    position_z=0.176989,
    orientation_x=-0.707,
    orientation_y=0.0,
    orientation_z=0.0,
    orientation_w=0.707,
    cube_size=0.025,
    min_pull_distance=0.10,
    max_pull_distance=0.20,
)
```
