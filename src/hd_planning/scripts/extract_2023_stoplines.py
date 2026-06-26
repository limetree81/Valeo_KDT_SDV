#!/usr/bin/env python3
"""HD맵 정지선 레이어를 2018 → 2023으로 교체(재현 가능, 멱등).

배경(2026-06-21 bag분석): hd_path 종방향 station 리셋이 거의 다 no_match로 거부됐다. 원인은
라우팅이 2023(SEC01_2023_a2_link)인데 정지선 레이어가 2018(SEC01_2018_a2_stop)만 있어, 2023
route상 실제 정지선 위치에 HD 시드가 없던 것(버전 불일치, 거리분포상 3~30m 밴드 공백).

2023 버전은 정지선을 별도 stop 레이어가 아니라 노면선표시(SEC01_2023_b2_surfacelinemark,
category=lane_marking)에 통합했고 정지선 구분 속성이 없다. 그래서 기하로 분류한다:
  정지선 = 가까운 2023 a2_link tangent에 (거의)수직 + 짧음(차로폭) + 링크 근접.
검증(2026-06-21): 후보 94개, 2018 정지선 recall 72%(미매칭은 2023 없는 SEC02·2018전용 도로),
신규 6개, 길이 med 3.7m·각 88°.

동작: category=="stop_line" 피처 전부 삭제(2018) → 2023 추출 정지선을 stop_line으로 추가.
원본은 .bak-<date>로 백업. 멱등(재실행 시 기존 stop_line 다 지우고 다시 추출).
"""
import json
import math
import os
import shutil
import sys

import numpy as np

MAP = os.path.expanduser("~/ros2_ws/maps/testarea_all_enu.json")
LINK_LAYER = "SEC01_2023_a2_link"
MARK_LAYER = "SEC01_2023_b2_surfacelinemark"
NEW_LAYER = "SEC01_2023_a2_stop"
ID_BASE = 90000          # 기존 int id(centerline ~6037)와 충돌 회피
# 분류 임계(검증된 값)
PERP_MIN_DEG = 55.0      # 링크 tangent와 각도(0=평행,90=수직)
LEN_MIN_M, LEN_MAX_M = 1.5, 7.0
LINK_MAX_M = 3.0


def parse(coords):
    return np.array([[p["x"], p["y"]] if isinstance(p, dict) else [p[0], p[1]]
                     for p in coords])


def extract(feats):
    links = [parse(f["coords"]) for f in feats
             if f.get("layer") == LINK_LAYER and len(f.get("coords", [])) >= 2]
    LP, LT = [], []
    for P in links:
        for i in range(len(P)):
            a, b = max(0, i - 1), min(len(P) - 1, i + 1)
            LP.append(P[i])
            LT.append(math.atan2(P[b, 1] - P[a, 1], P[b, 0] - P[a, 0]))
    LP, LT = np.array(LP), np.array(LT)
    out = []
    for f in feats:
        if f.get("layer") != MARK_LAYER or len(f.get("coords", [])) < 2:
            continue
        P = parse(f["coords"])
        length = float(np.hypot(*(P[-1] - P[0])))
        ang = math.atan2(P[-1, 1] - P[0, 1], P[-1, 0] - P[0, 0])
        cx, cy = P.mean(0)
        k = int(np.argmin(np.hypot(LP[:, 0] - cx, LP[:, 1] - cy)))
        dlink = float(np.hypot(LP[k, 0] - cx, LP[k, 1] - cy))
        rel = abs((math.degrees(ang - LT[k]) + 90) % 180 - 90)
        if rel > PERP_MIN_DEG and LEN_MIN_M <= length <= LEN_MAX_M and dlink <= LINK_MAX_M:
            out.append(f)
    return out


def main():
    raw = json.load(open(MAP))
    feats = raw["features"]
    n_old = sum(1 for f in feats if f.get("category") == "stop_line")
    stops = extract(feats)
    # 백업(최초 1회 보존: 이미 있으면 안 덮음)
    bak = MAP + ".bak-20260621-stoplines2023"
    if not os.path.exists(bak):
        shutil.copy2(MAP, bak)
        print("backup:", bak)
    # 기존 stop_line(2018) 제거 + 2023 추출 정지선 추가
    kept = [f for f in feats if f.get("category") != "stop_line"]
    new = []
    for i, f in enumerate(stops):
        new.append({"category": "stop_line", "layer": NEW_LAYER,
                    "id": ID_BASE + i, "type": "line", "coords": f["coords"]})
    raw["features"] = kept + new
    raw["feature_count"] = len(raw["features"])
    json.dump(raw, open(MAP, "w"))
    print(f"stop_line: 2018 {n_old}개 삭제 → 2023 {len(new)}개 추가. features={raw['feature_count']}")


if __name__ == "__main__":
    sys.exit(main())
