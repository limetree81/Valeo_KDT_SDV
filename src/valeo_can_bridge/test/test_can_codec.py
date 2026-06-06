"""Codec round-trip tests (cantools, no hardware)."""

from valeo_can_bridge.can_codec import CanCodec


def codec():
    return CanCodec()


def test_round_trip_control_command():
    c = codec()
    sig = c.zeros("STM32_Control_Command")
    sig.update({"Target_Speed_mmps": 500, "Target_Steering_deg": 15.0,
                "Driving_State_Cmd": 2, "Control_Flag": 0, "Alive_Counter_010": 3})
    fid, data = c.encode("STM32_Control_Command", sig)
    name, dec = c.decode(fid, data)
    assert name == "STM32_Control_Command"
    assert dec["Target_Speed_mmps"] == 500
    assert dec["Target_Steering_deg"] == 15.0
    assert str(dec["Control_Flag"]) == "Normal"  # choice signal -> named value


def test_round_trip_vehicle_status_and_kpi():
    c = codec()
    vs = c.zeros("Vehicle_Status"); vs["Vehicle_Speed"] = 0.53
    _, data = c.encode("Vehicle_Status", vs)
    assert c.decode(0x101, data)[1]["Vehicle_Speed"] == 0.53

    kpi = c.zeros("Realtime_KPI"); kpi["Inference_Latency"] = 12
    _, data = c.encode("Realtime_KPI", kpi)
    assert c.decode(0x102, data)[1]["Inference_Latency"] == 12


def test_round_trip_ui_command_estop():
    c = codec()
    sig = c.zeros("UI_Command"); sig["Estop_Command"] = 1
    fid, data = c.encode("UI_Command", sig)
    assert str(c.decode(fid, data)[1]["Estop_Command"]) == "E_Stop_Request"


def test_cycle_times_match_dbc():
    c = codec()
    assert c.cycle_time_ms("Vehicle_Status") == 20
    assert c.cycle_time_ms("Realtime_KPI") == 100
    assert c.cycle_time_ms("Map_Datum") == 1000
    assert c.cycle_time_ms("Fail_Safe_Event") is None  # event-triggered


def test_counter_signal_lookup():
    c = codec()
    assert c.counter_signal("Vehicle_Status") == "Alive_Counter_101"
    assert c.counter_signal("Ego_Pose") == "Ego_Counter"
    assert c.counter_signal("Map_Datum") is None  # 0x108 has no counter


def test_decode_unknown_id():
    c = codec()
    assert c.decode(0x7FF, bytes(8)) == (None, None)
