"""Shared CAN codec backed by the project DBC.

The DBC (`can/valeo_project_can.dbc`) is the single source of truth. This module
loads it with cantools and exposes encode/decode helpers so that node code never
hand-copies IDs, signal names, or scales from the spec tables.
"""

import os

import cantools

PACKAGE_NAME = "valeo_can_bridge"
DBC_FILENAME = "valeo_project_can.dbc"


def raw_int(value) -> int:
    """Underlying integer of a decoded signal, including cantools NamedSignalValue."""
    return int(getattr(value, "value", value))


def default_dbc_path() -> str:
    """Locate the bundled DBC: installed package share first, source tree as fallback."""
    try:
        from ament_index_python.packages import get_package_share_directory

        share = os.path.join(get_package_share_directory(PACKAGE_NAME), "dbc", DBC_FILENAME)
        if os.path.exists(share):
            return share
    except Exception:
        pass
    # Running from the source tree (e.g. pytest via PYTHONPATH, package not installed).
    src = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "dbc", DBC_FILENAME))
    if os.path.exists(src):
        return src
    raise FileNotFoundError(f"{DBC_FILENAME} not found in package share or source tree")


class CanCodec:
    def __init__(self, dbc_path: str = None):
        self.dbc_path = dbc_path or default_dbc_path()
        self.db = cantools.database.load_file(self.dbc_path)

    def message(self, name: str):
        return self.db.get_message_by_name(name)

    def frame_id(self, name: str) -> int:
        return self.db.get_message_by_name(name).frame_id

    def cycle_time_ms(self, name: str):
        """GenMsgCycleTime in ms, or None for event-triggered messages."""
        return self.db.get_message_by_name(name).cycle_time

    def counter_signal(self, name: str):
        """Name of the alive/sequence counter signal in a message, or None."""
        for sig in self.db.get_message_by_name(name).signals:
            if "Counter" in sig.name:
                return sig.name
        return None

    def zeros(self, name: str) -> dict:
        """A signal dict with every (non-multiplexer) signal set to 0.

        Used as a starting point so a builder only has to fill the signals it
        actually has a data source for; the rest stay at 0 (and are documented
        as 'no data' rather than invented values).
        """
        msg = self.db.get_message_by_name(name)
        return {s.name: 0 for s in msg.signals if not s.is_multiplexer}

    def encode(self, name: str, signals: dict):
        """Return (frame_id, data_bytes). Raises on out-of-range/missing signals."""
        msg = self.db.get_message_by_name(name)
        data = msg.encode(signals, strict=True)
        return msg.frame_id, data

    def decode(self, frame_id: int, data: bytes):
        """Return (message_name, signal_dict), or (None, None) if id is unknown."""
        try:
            msg = self.db.get_message_by_frame_id(frame_id)
        except KeyError:
            return None, None
        return msg.name, msg.decode(data)
