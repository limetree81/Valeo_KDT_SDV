# Codex Guidelines
~/CLAUDE.md를 읽고 너도 Claude Code가 지시받은 사항을 똑같이 지켜라. 현재 폴더에 ./CLAUDE.md파일이 있다면 그것 또한 읽고 참고해라.
무슨 일이 있어도 경로가 어디여도 이름이 CLAUDE.md인 파일은 수정/변경/삭제 하지 마라.
# Repository Guidelines

## Project Structure & Module Organization

This repository is a ROS 2 Humble workspace for the Valeo autonomous-driving stack. Source packages live under `src/`, with one ROS package per module: `valeo_system` for integrated launch/config glue, `valeo_can_bridge` for CAN/FSM/telemetry, `vehicle_control` for pure pursuit and SIL vehicle simulation, `hd_planning` for route generation, `lidar_perception` for LiDAR clustering/grid logic, `yolo_tracking` for camera/YOLO nodes, and sensor/utility packages such as `sllidar_ros2`. Shared runtime configuration is in `config/common.yaml`, `config/sim.yaml`, and `config/hw.yaml`. System and field checks are in `bringup_tests/`; design notes and plans are in `docs/`. Generated `build/`, `install/`, and `log/` directories should not be edited by hand.

## Build, Test, and Development Commands

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

Use `colcon build --packages-select valeo_system` for a focused package build. Run the integrated SIL stack with `ros2 launch valeo_system system_sil.launch.py`; run the hardware launch only after validating `config/hw.yaml` with the vehicle setup.

## Coding Style & Naming Conventions

Python packages follow standard ROS 2 `ament_python` layout: implementation in `<package>/<package>/`, tests in `<package>/test/`, and entry points in `setup.py`. Use 4-space indentation, `snake_case` for modules/functions/topics parameters, and descriptive node names ending in `_node.py` when they define executable ROS nodes. Keep topic and frame contracts aligned with `~/team-guide/docs/decisions/2026-06-10_fsm-control-interface.md` before changing CAN, FSM, or control paths.

## Testing Guidelines

Unit tests use `pytest` and live in each package's `test/` directory, usually named `test_*.py`. Run package tests with:

```bash
PYTHONPATH="$PWD/src/valeo_system:$PYTHONPATH" python3 -m pytest src/valeo_system/test/ -q
colcon test --packages-select vehicle_control
colcon test-result --verbose
```

For integration changes, also run the SIL launch smoke test and confirm nodes stay alive, route progress is produced, and KPI CSV output appears under `~/valeo_kpi_logs/`.

## Commit & Pull Request Guidelines

Recent commits use concise, module-scoped summaries, often Korean, such as `vehicle_control: ... (SIL stub)` or `통합: ...`. Keep the first line specific to the changed package or system behavior and mark validation scope when useful, e.g. `(SIL)`, `(SCAFFOLD)`, or `(HW 미검증)`. Pull requests should describe behavioral impact, list changed packages/config files, include commands and results, and clearly separate SIL validation from real-vehicle validation. Attach screenshots or logs for UI, telemetry, or field-test changes.
