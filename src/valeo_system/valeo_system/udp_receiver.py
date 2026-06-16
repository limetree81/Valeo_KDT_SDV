"""Standalone UDP test receiver — run on the laptop or Jetson.

Listens on the left/right/rear ports, unpacks packets, and prints per-camera
rate (Hz), sequence gaps (packet loss), and the latest values. Lets you verify
transmission today without full Jetson integration.

It ALSO fuses the two side cameras into one signed lateral error (see
lane_fusion.py): the dashed lanes are staggered, so this combines whatever is
fresh+valid into `delta_mm` (>0 => car drifted toward the RIGHT line), holding
through brief both-in-gap dropouts. This is the exact signal the Jetson's lateral
controller should consume — import lane_fusion.LaneFusion there directly.

Usage:
    python3 udp_receiver.py                 # binds 9001/9002/9003 on 0.0.0.0
    python3 udp_receiver.py --ports 9001,9002
    python3 udp_receiver.py --bind 192.168.10.1
    python3 udp_receiver.py --no-fusion     # rate/loss only, no lateral error
    python3 udp_receiver.py --centered-mm 1190 --min-conf 60 --hold-ms 300

Acceptance check: ~20 Hz from left and right, seq monotonically increasing, no
large gaps over a 60 s run; the FUSE line tracks the car's lateral drift.
"""
import argparse
import select
import socket
import sys
import time

import packet
import lane_fusion


class Stat:
    def __init__(self):
        self.count = 0
        self.first_seq = None
        self.last_seq = None
        self.lost = 0
        self.reorder = 0
        self.last = None
        self.window_count = 0

    def update(self, p):
        self.count += 1
        self.window_count += 1
        self.last = p
        seq = p["seq"]
        if self.last_seq is not None:
            d = seq - self.last_seq
            if d <= 0:
                self.reorder += 1
            elif d > 1:
                self.lost += (d - 1)
        else:
            self.first_seq = seq
        self.last_seq = seq

    def expected(self):
        if self.first_seq is None or self.last_seq is None:
            return 0
        return self.last_seq - self.first_seq + 1


def _load_control_defaults():
    """Pull control: params from config.yaml if reachable; else hardcoded fallbacks.

    Kept optional so this receiver still runs on a bare Jetson/laptop with no
    config.yaml / pyyaml present.
    """
    fallback = {"centered_distance_mm": 1190.0, "min_conf": 60,
                "stale_after_ms": 120.0, "hold_timeout_ms": 300.0,
                "max_lateral_speed_mmps": 1500.0}
    try:
        import bevutil
        ctrl = bevutil.load_config().get("control", {})
        return {k: ctrl.get(k, v) for k, v in fallback.items()}
    except Exception:
        return fallback


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--ports", default="9001,9002,9003")
    ap.add_argument("--interval", type=float, default=2.0,
                    help="seconds between summary prints")
    # lateral-error fusion. Defaults come from config.yaml > control: when this
    # runs on the Pi; on a bare Jetson/laptop (no config) the fallbacks below are
    # used. CLI flags always override.
    ctrl = _load_control_defaults()
    ap.add_argument("--no-fusion", action="store_true",
                    help="don't compute/print the fused lateral error")
    ap.add_argument("--centered-mm", type=float, default=ctrl["centered_distance_mm"],
                    help="car-side to line when centered (side_ref_px calib target)")
    ap.add_argument("--min-conf", type=int, default=ctrl["min_conf"])
    ap.add_argument("--stale-ms", type=float, default=ctrl["stale_after_ms"])
    ap.add_argument("--hold-ms", type=float, default=ctrl["hold_timeout_ms"])
    ap.add_argument("--max-speed-mmps", type=float,
                    default=ctrl["max_lateral_speed_mmps"])
    args = ap.parse_args()

    fusion = None if args.no_fusion else lane_fusion.LaneFusion(
        centered_distance_mm=args.centered_mm, min_conf=args.min_conf,
        stale_after_ms=args.stale_ms, hold_timeout_ms=args.hold_ms,
        max_lateral_speed_mmps=args.max_speed_mmps)

    ports = [int(p) for p in args.ports.split(",")]
    socks = {}
    for port in ports:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((args.bind, port))
        s.setblocking(False)
        socks[s.fileno()] = (s, port)
        print(f"listening on {args.bind}:{port}")

    stats = {}  # camera_id -> Stat
    port_for_cam = {0: "left", 1: "right", 2: "rear"}
    last_print = time.monotonic()
    latest_fuse = None  # most recent FusionResult (computed at packet cadence)
    fd_list = list(socks.keys())

    print("\nCtrl-C to stop.\n")
    try:
        while True:
            rlist, _, _ = select.select([s for s, _ in socks.values()], [], [], 0.5)
            for s in rlist:
                while True:
                    try:
                        data, addr = s.recvfrom(2048)
                    except BlockingIOError:
                        break
                    try:
                        p = packet.unpack(data)
                    except ValueError as e:
                        print(f"bad packet from {addr}: {e}")
                        continue
                    stats.setdefault(p["camera_id"], Stat()).update(p)
                    if fusion is not None:
                        fusion.update(p["camera_id"], p["lane_x_mm"],
                                      p["confidence"], time.monotonic() * 1000.0)

            # run the fusion once per wake (packet cadence) so the slew-rate limit
            # operates per-frame, not only at the slow print interval.
            if fusion is not None:
                latest_fuse = fusion.estimate(time.monotonic() * 1000.0)

            now = time.monotonic()
            if now - last_print >= args.interval:
                dt = now - last_print
                print(f"--- {time.strftime('%H:%M:%S')} "
                      f"(window {dt:.1f}s) ---")
                for cam_id in sorted(stats):
                    st = stats[cam_id]
                    hz = st.window_count / dt
                    st.window_count = 0
                    exp = st.expected()
                    loss_pct = (100.0 * st.lost / exp) if exp else 0.0
                    name = port_for_cam.get(cam_id, f"id{cam_id}")
                    last = st.last
                    print(f"  {name:5s} {hz:5.1f} Hz | rx={st.count} "
                          f"lost={st.lost} ({loss_pct:.2f}%) reorder={st.reorder} "
                          f"| seq={last['seq']} x={last['lane_x_mm']}mm "
                          f"conf={last['confidence']} t={last['t_ms']}ms")
                if not stats:
                    print("  (no packets yet)")
                if fusion is not None and latest_fuse is not None:
                    est = latest_fuse
                    if est.delta_mm is None:
                        print(f"  FUSE  lateral=   --   src={est.source} "
                              f"(no fresh lane; control should hold)")
                    else:
                        tag = "OK " if est.valid else "HOLD"
                        side = ("RIGHT" if est.delta_mm > 0 else
                                "LEFT" if est.delta_mm < 0 else "center")
                        print(f"  FUSE  lateral={est.delta_mm:+6.0f}mm drift->{side:5s} "
                              f"[{tag}] src={est.source} L={est.left_mm} R={est.right_mm}")
                last_print = now
    except KeyboardInterrupt:
        print("\n=== final ===")
        for cam_id in sorted(stats):
            st = stats[cam_id]
            exp = st.expected()
            loss_pct = (100.0 * st.lost / exp) if exp else 0.0
            name = port_for_cam.get(cam_id, f"id{cam_id}")
            print(f"  {name:5s}: rx={st.count} lost={st.lost} "
                  f"({loss_pct:.2f}%) reorder={st.reorder}")
    finally:
        for s, _ in socks.values():
            s.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
