# Task: Rename MTC Executor Packages

## Objective
Rename a directory and two ROS2 packages, updating all internal references to use new names.

## Task Details:

### Name changes:

Rename the `/src/crl_paper_1/robot_skills_mtc_actions/` directory to `/src/crl_paper_1/mtc_executors`. Within `/src/crl_paper_1/robot_skills_mtc_actions/` there are two packages `robot_skills_interfaces` and `robot_skills_mtc_servers`. I want these changes to `mtc_executor_interfaces` and `mtc_executor_servers` respectivly.

#### Name Change Summary:

**Directory rename:**
`/src/crl_paper_1/robot_skills_mtc_actions/` → `/src/crl_paper_1/mtc_executors/`

**Package renames:**
- `robot_skills_interfaces` → `mtc_executor_interfaces`
- `robot_skills_mtc_servers` → `mtc_executor_servers`

**Full paths:**
- `/src/crl_paper_1/robot_skills_mtc_actions/robot_skills_interfaces/` -> `/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/`
- `/src/crl_paper_1/robot_skills_mtc_actions/robot_skills_mtc_servers/` -> `/src/crl_paper_1/mtc_executors/mtc_executor_servers/`

### Fixing package name references

The files within the `/src/crl_paper_1/robot_skills_mtc_actions/` directory will need to be changed to use the new package names. You must go through the files including documentation and correct the names. You should not rename files or classes. Do not change anything outside of `/src/crl_paper_1/robot_skills_mtc_actions`.

#### Files Requiring Updates

**In both packages, update references in:**
- `package.xml` - `<name>` tags and `<depend>` tags
- `CMakeLists.txt` - `project()` name, `find_package()` calls, install paths
- All `.cpp` and `.hpp` files - `#include` statements
- All `.md` files - package names in documentation
- All `.launch.py` files - package names in `Node()` calls and paths

**Specific file to update:**
- `/src/crl_paper_1/mtc_executors/pick_cube_example.md` - update package names in launch commands that will be used for testing.

#### What NOT to Change

- C++ class names
- Executable names in CMakeLists.txt
- Launch file names themselves
- Action/message/service type names
- Node names in launch files
- Anything outside of `/src/crl_paper_1/robot_skills_mtc_actions`

## Rationale

This rename frees up `robot_skills_*` names for new packages:
- `robot_skills_interfaces` / `robot_skills_servers` (Robot manager - to be created)
- `mtc_executor_interfaces` / `mtc_executor_servers` (MTC executors - renamed)

## Deliverables and Testing

You will deliver the following renamed packages with updated contents referencing the correct names:
- `/src/crl_paper_1/robot_skills_mtc_actions/robot_skills_interfaces/` -> `/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/`
- `/src/crl_paper_1/robot_skills_mtc_actions/robot_skills_mtc_servers/` -> `/src/crl_paper_1/mtc_executors/mtc_executor_servers/`

### Code Testing:

The user will test your renamed packages by running the `mtc_pick_cube_server` and entering a command via `ros2 action send_goal ...`. Currently [/src/crl_paper_1/robot_skills_mtc_actions/pick_cube_example.md](/src/crl_paper_1/robot_skills_mtc_actions/pick_cube_example.md) has an example launch sequence with an example goal command. When updating the documentation you should add the corrected names to that file. The user will follow the updated launch instructions to test the code.

### Documentation Testing:

The user will read through the markdown and cpp files to ensure all comments reference the correct names.

## Resources:

- [/src/crl_paper_1/robot_skills_mtc_actions/robot_skills_interfaces/package.xml](/src/crl_paper_1/robot_skills_mtc_actions/robot_skills_interfaces/package.xml)
- [/src/crl_paper_1/robot_skills_mtc_actions/robot_skills_mtc_servers/package.xml](/src/crl_paper_1/robot_skills_mtc_actions/robot_skills_mtc_servers/package.xml)

## Scope

**Only update files within `/src/crl_paper_1/mtc_executors/`.**
Do NOT search or modify files in other directories (perception/, etc.).

---
