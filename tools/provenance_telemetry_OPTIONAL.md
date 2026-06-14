# OPTIONAL — provenance 를 텔레메트리에 실어 UI·녹화에 빌드/보정셋 찍기

> **이 문서의 코드는 적용되지 않았다.** 기본 OFF. 데모 전 머지 여부는 **K 결정**.
> 라이브 동작을 바꾸지 않기 위해, 여기엔 "어떻게 추가할지"만 적고 노드는 안 건드렸다.

## 무엇을 / 왜

`run_provenance.build_meta()` 가 만든 빌드·git sha·설정 ref·활성 보정셋을,
실행 중 텔레메트리에 **추가 필드로** 실어 UI 화면·rosbag에 그대로 찍히게 한다.
그러면 "이 영상/이 KPI가 어느 빌드·어느 보정셋에서 나왔나"가 사후 추적된다.

## 권장: ROS 토픽에 추가 (CAN/DBC 불변)

가장 저위험한 길은 **기존 `/jetson/hardware` DiagnosticStatus에 KeyValue를 더하는
것**이다. CAN 프레임·DBC를 전혀 건드리지 않는다(기존 프레임 ID·의미·주기 불변).

`jetson_telemetry_node.py` 의 `_build_hardware_status()` 끝에 아래를 **추가**만:

```python
# OPTIONAL — provenance 스탬프 (기본 OFF). 데모 전 머지 여부는 K 결정.
if self.get_parameter("publish_provenance").value:   # 신규 파라미터, 기본 False
    import sys, os
    sys.path.insert(0, os.path.expanduser("~/ros2_ws/tools"))
    from run_provenance import build_meta
    m = build_meta()
    status.values += [
        KeyValue(key="build", value=str(m["build"])),
        KeyValue(key="git_sha", value=str(m["git_sha"])),
        KeyValue(key="config_ref", value=str(m["config_version"]["ref"])),
        KeyValue(key="active_calib", value=",".join(m["active_calib"])),
    ]
```

그리고 `__init__` 에:

```python
self.declare_parameter("publish_provenance", False)   # OPTIONAL, 기본 OFF
```

- 기존 키는 그대로 두고 **추가만** 한다(누락 키 = no data 규칙 유지).
- `build_meta()` 는 git 호출이라 매 hardware 주기(기본 수 초)마다 도는 건 무겁다 →
  머지 시 1회 캐시 권장. 데모 전 K가 브랜치에서 측정 후 결정.

## CAN 프레임으로 싣는 경우 (별도 협의 필요)

빌드/보정셋을 **CAN으로** UI에 보내려면 새 메시지가 필요하다. 이는 DBC 변경 =
인터페이스 경계 변경이라 **임의로 하지 않는다**. 필요하면 CAN 담당(송승민)과
DBC(`team-guide/can/valeo_project_can.dbc`)부터 협의. 기존 0x100~0x10D 프레임은
의미/주기 불변. → 데모 후 과제. TODO(post-demo).
