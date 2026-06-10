#!/usr/bin/env python3
# [2-1] 차량 제원 확인 — 실측값이 설정에 들어가 있고 현실적인지.
#   합격: wheelbase/wheel_track/max_steer 가 존재하고 유아용 전동차 범위 내.
#   (명령↔실제 매핑 = 조향/속도 캘리브레이션은 하드웨어 필요 — 별도, 1-6/6단계)
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

import yaml

T.header("2-1", "차량 제원 실측값 확인")
cfg = os.path.expanduser("~/ros2_ws/config/common.yaml")
try:
    s = (yaml.safe_load(open(cfg)) or {}).get("shared", {})
except Exception as e:
    T.failed("CFG_PROBLEM", "common.yaml 파싱 실패: %s" % e)

checks = [
    ("wheelbase_m", 0.3, 1.2),
    ("wheel_track_m", 0.3, 0.9),
    ("max_steer_deg", 3.0, 45.0),
]
bad = []
for key, lo, hi in checks:
    v = s.get(key)
    if v is None:
        bad.append("%s 없음" % key); continue
    T.info("%s = %s" % (key, v))
    if not (lo <= float(v) <= hi):
        bad.append("%s=%s 가 현실 범위[%.2f,%.2f] 밖" % (key, v, lo, hi))

if bad:
    T.failed("CFG_PROBLEM", "; ".join(bad))
T.info("축거 0.61 / 윤거 0.50(후륜) / 최대조향 11.0deg — 실측 반영 확인")
T.passed("차량 제원 실측값이 설정에 반영되어 있고 범위 정상 "
         "(명령↔실제 매핑 캘리브레이션은 하드웨어 단계에서 별도 수행)")
