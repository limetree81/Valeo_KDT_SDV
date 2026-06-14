#!/usr/bin/env python3
"""run_provenance.py — 런(run) 추적 메타 스탬프 (저위험, 코드 동작 불변).

목적: 모든 시험 결과를 "빌드 + 설정 + 보정셋"으로 되짚을 수 있게, 런마다
작은 메타를 만든다. 기존 노드/CAN 프레임은 건드리지 않는다. rosbag·로그 옆에
사이드카 json을 두거나, 파일명 스탬프 문자열을 받아 쓰는 용도.

사용 예 (CLI):
    python3 tools/run_provenance.py --scenario straight_1m
        -> stdout 에 파일명 스탬프 1줄 출력
    python3 tools/run_provenance.py --scenario straight_1m --sidecar ~/valeo_kpi_logs/run.bag
        -> ~/valeo_kpi_logs/run.bag.provenance.json 생성

사용 예 (파이썬):
    from run_provenance import build_meta, stamp
    meta = build_meta(scenario="gps_shadow")
    print(stamp(meta))                 # 파일명용 슬러그
    write_sidecar("/path/run.bag", meta)
"""
import argparse
import json
import os
import subprocess
from datetime import datetime

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# 활성 보정셋 차량 디렉터리 (vehicle_id 확정 시 교체 — calibration/README.md 참조)
CALIB_VEHICLE = "valeo-cart-01"


def _git(*args, default=""):
    try:
        return subprocess.check_output(
            ["git", "-C", REPO, *args], stderr=subprocess.DEVNULL
        ).decode().strip()
    except Exception:
        return default


def _active_calib():
    """calibration/<vehicle>/ 아래 산출물 파일명 목록(=보정셋 버전)."""
    d = os.path.join(REPO, "calibration", CALIB_VEHICLE)
    if not os.path.isdir(d):
        return []
    return sorted(f for f in os.listdir(d) if f.endswith((".yaml", ".yml")))


def build_meta(scenario=None, run_id=None):
    """런 메타 한 덩어리. 태그가 없으면 short sha 로 자연 폴백한다."""
    now = datetime.now()
    return {
        "run_id": run_id or now.strftime("%Y%m%dT%H%M%S"),
        "timestamp": now.isoformat(timespec="seconds"),
        "scenario": scenario,
        "build": _git("describe", "--tags", "--always", "--dirty", default="unknown"),
        "git_sha": _git("rev-parse", "--short", "HEAD", default="unknown"),
        "branch": _git("rev-parse", "--abbrev-ref", "HEAD", default="unknown"),
        "config_version": {  # 설정 추적 = 브랜치/해시 (태그 붙으면 describe 에 반영됨)
            "ref": _git("describe", "--tags", "--always", default="unknown"),
            "dirty": bool(_git("status", "--porcelain")),
        },
        "active_calib": _active_calib(),  # 보정셋 파일명들
    }


def stamp(meta):
    """파일명에 박을 슬러그: <run_id>_<build>[_<scenario>]."""
    parts = [meta["run_id"], meta["build"].replace("/", "-")]
    if meta.get("scenario"):
        parts.append(meta["scenario"])
    return "_".join(parts)


def write_sidecar(target_path, meta):
    """target 파일 옆에 <target>.provenance.json 생성. target 자체는 안 건드림."""
    out = target_path + ".provenance.json"
    with open(out, "w") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)
    return out


def main():
    ap = argparse.ArgumentParser(description="런 추적 메타 스탬프")
    ap.add_argument("--scenario", default=None, help="시나리오 라벨(선택)")
    ap.add_argument("--run-id", default=None, help="런 id 직접 지정(선택)")
    ap.add_argument("--sidecar", default=None,
                    help="이 파일 옆에 .provenance.json 생성(선택)")
    args = ap.parse_args()

    meta = build_meta(scenario=args.scenario, run_id=args.run_id)
    if args.sidecar:
        path = write_sidecar(args.sidecar, meta)
        print(f"wrote {path}")
    print(stamp(meta))


if __name__ == "__main__":
    main()
