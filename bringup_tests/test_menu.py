#!/usr/bin/env python3
"""Interactive bringup test menu.

This runner keeps the numbered bringup tests discoverable without replacing
run_all.sh. It executes the existing scripts and preserves their 0/1/2 result
contract: PASS / FAIL / INCONCLUSIVE.
"""

import argparse
import os
import subprocess
import sys


ROOT = os.path.dirname(os.path.abspath(__file__))

TESTS = [
    ("0-1", "0-1_software_units.sh", "소프트웨어 단위테스트", "하드웨어 불요"),
    ("0-2", "0-2_sil_loop.sh", "SIL 통합 루프", "하드웨어 불요"),
    ("1-1", "1-1_lidar_test.py", "LiDAR /scan", "LiDAR 필요, 노드 자동"),
    ("1-2", "1-2_camera_yolo_test.py", "카메라 + YOLO", "카메라/모델 필요, 노드 자동"),
    ("1-3", "1-3_can_invehicle_test.py", "CAN odom/IMU", "CAN/STM32 필요, bridge 자동"),
    ("1-4", "1-4_can_outvehicle_test.py", "CAN 텔레메트리", "CAN 필요, uplink 자동"),
    ("1-5", "1-5_gps_test.py", "GPS /fix + ENU", "GPS 필요, bridge 자동"),
    ("1-6", "1-6_stm32_safety_test.py", "STM32 액추에이션/안전", "위험/수동"),
    ("2-1", "2-1_vehicle_params_test.py", "차량 제원 설정", "하드웨어 불요"),
    ("3-1", "3-1_localization_test.py", "EKF + /ego_pose", "1-3/1-5 후"),
    ("3-2", "3-2_frame_datum_test.py", "프레임/데이텀 정합", "위치추정 후"),
    ("3-3", "3-3_slam_test.py", "SLAM /map + TF", "SLAM launch 필요"),
    ("4-1", "4-1_obstacle_pipeline_test.py", "장애물 파이프라인", "LiDAR/clusterer 자동, 소비자 필요"),
    ("4-2", "4-2_lane_test.py", "차선 파이프라인", "Pi5 필요, fusion 자동"),
    ("4-3", "4-3_behavior_fsm_test.py", "behavior FSM", "FSM 자동, 전이는 수동"),
    ("5-1", "5-1_planning_control_test.py", "계획 + 제어 게이트", "SIL/시스템 실행 필요"),
    ("6-1", "6-1_drive_monitor.py", "저속 주행 라이브 모니터", "블로킹/감독용"),
]

DANGEROUS = {"1-6"}
BLOCKING = {"6-1"}
SAFE_DEFAULT = {tid for tid, _, _, _ in TESTS} - DANGEROUS - BLOCKING


def env_with_ros():
    env = os.environ.copy()
    env.setdefault("ROS_LOG_DIR", "/tmp/ros2_launch_logs")
    return env


def print_menu():
    print()
    print("=" * 72)
    print(" Valeo Bringup Test Menu")
    print("=" * 72)
    current_stage = None
    for idx, (test_id, filename, title, requirement) in enumerate(TESTS, start=1):
        stage = test_id.split("-", 1)[0]
        if stage != current_stage:
            current_stage = stage
            print(f"\n[{stage}단계]")
        flags = []
        if test_id in DANGEROUS:
            flags.append("위험")
        if test_id in BLOCKING:
            flags.append("블로킹")
        flag_text = (" [" + ", ".join(flags) + "]") if flags else ""
        print(f" {idx:2d}. {test_id:<3} {title:<24} {requirement}{flag_text}")
    print()
    print("입력 예:")
    print("  1              해당 번호 1개 실행")
    print("  1 2 7          여러 테스트 순서대로 실행")
    print("  0              0단계 전체 실행")
    print("  safe           위험/블로킹 제외 전체 실행")
    print("  all            전체 실행(위험/블로킹은 확인 후)")
    print("  k              관련 ROS 프로세스 정리(kill_system.sh)")
    print("  q              종료")


def selected_tests(selection):
    by_number = {str(i): t for i, t in enumerate(TESTS, start=1)}
    by_id = {t[0]: t for t in TESTS}
    tokens = selection.split()
    out = []
    for token in tokens:
        if token in by_number:
            out.append(by_number[token])
        elif token in by_id:
            out.append(by_id[token])
        elif token.isdigit() and len(token) == 1:
            out.extend(t for t in TESTS if t[0].startswith(token + "-"))
        else:
            raise ValueError(f"알 수 없는 선택: {token}")
    return out


def command_for(filename):
    if filename.endswith(".sh"):
        return ["bash", filename]
    if filename.endswith(".py"):
        return ["python3", filename]
    raise ValueError(f"지원하지 않는 파일 형식: {filename}")


def confirm_special(test_id, title):
    if test_id in BLOCKING:
        print(f"\n{test_id} {title}은 라이브 모니터라 Ctrl-C 전까지 종료되지 않습니다.")
        answer = input("실행하려면 MONITOR 입력: ").strip()
        return answer == "MONITOR"
    if test_id in DANGEROUS:
        print(f"\n{test_id} {title}은 실제 액추에이션이 걸릴 수 있는 수동/위험 테스트입니다.")
        print("바퀴를 들고 E-Stop을 잡은 상태에서만 실행하세요.")
        answer = input("실행하려면 ACTUATE 입력: ").strip()
        return answer == "ACTUATE"
    return True


def run_one(test):
    test_id, filename, title, _requirement = test
    if not os.path.exists(os.path.join(ROOT, filename)):
        print(f"FAIL {test_id}: 파일 없음: {filename}")
        return 1
    if not confirm_special(test_id, title):
        print(f"SKIP {test_id}")
        return None

    env = env_with_ros()
    if test_id in DANGEROUS:
        env["CONFIRM_ACTUATE"] = "1"

    print()
    print("#" * 72)
    print(f"실행: {test_id} {title} ({filename})")
    print("#" * 72)
    sys.stdout.flush()
    rc = subprocess.run(command_for(filename), cwd=ROOT, env=env).returncode
    if rc == 0:
        print(f"\n=> PASS {test_id}")
    elif rc == 2:
        print(f"\n=> INCONCLUSIVE {test_id}")
    else:
        print(f"\n=> FAIL {test_id} (rc={rc})")
    return rc


def run_many(tests):
    summary = []
    for test in tests:
        rc = run_one(test)
        if rc is None:
            summary.append(("SKIP", test[0], test[2]))
        elif rc == 0:
            summary.append(("PASS", test[0], test[2]))
        elif rc == 2:
            summary.append(("INCON", test[0], test[2]))
        else:
            summary.append(("FAIL", test[0], test[2]))

    print()
    print("=" * 72)
    print("실행 요약")
    print("-" * 72)
    for status, test_id, title in summary:
        print(f"{status:<5} {test_id:<3} {title}")
    print("=" * 72)
    return 1 if any(row[0] == "FAIL" for row in summary) else 0


def kill_system():
    script = os.path.join(ROOT, "kill_system.sh")
    if not os.path.exists(script):
        print("kill_system.sh 없음")
        return 1
    return subprocess.run(["bash", script], cwd=ROOT, env=env_with_ros()).returncode


def interactive_loop():
    while True:
        print_menu()
        choice = input("실행할 번호/명령 입력> ").strip()
        if not choice:
            continue
        if choice in {"q", "quit", "exit"}:
            return 0
        if choice == "k":
            kill_system()
            continue
        if choice == "safe":
            run_many([t for t in TESTS if t[0] in SAFE_DEFAULT])
            input("\nEnter를 누르면 메뉴로 돌아갑니다.")
            continue
        if choice == "all":
            run_many(TESTS)
            input("\nEnter를 누르면 메뉴로 돌아갑니다.")
            continue
        try:
            tests = selected_tests(choice)
        except ValueError as exc:
            print(exc)
            continue
        run_many(tests)
        input("\nEnter를 누르면 메뉴로 돌아갑니다.")


def main():
    parser = argparse.ArgumentParser(description="Interactive bringup test menu")
    parser.add_argument("--list", action="store_true", help="print test list and exit")
    parser.add_argument("--run", nargs="+", help="run selections non-interactively, e.g. --run 0-1 1-5")
    args = parser.parse_args()

    if args.list:
        print_menu()
        return 0
    if args.run:
        tests = []
        for token in args.run:
            tests.extend(selected_tests(token))
        return run_many(tests)
    return interactive_loop()


if __name__ == "__main__":
    sys.exit(main())
