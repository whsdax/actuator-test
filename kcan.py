# canfd_net.py
from __future__ import annotations
import can
import time
import threading
from collections import deque
from typing import Optional, List, Dict, Any, Tuple
from khelper import *

class CANBus:
    COB_PTX_ID = 0x500
    COB_PRX_ID = 0x480
    COB_SDO_ID = 0x600

    def __init__(self, channel: str = 'can0', bitrate: int = 1_000_000, dbitrate: int = 5_000_000) -> None:
        self.bus = can.Bus(
            channel=channel,
            interface="socketcan",
            fd=True,
            bitrate=bitrate,
            data_bitrate=dbitrate,
            receive_own_messages=False,
        )
        self.pdo_cbk = None
        self.id_ = 1
        self.debug = False


        self.stop_event = threading.Event()
        receive_thread = threading.Thread(target=self.pdo_poll, name="RecvPDOThread", daemon=True)
        receive_thread.start()

    def set_id(self, id: int):
        self.id_ = id
    def id(self):
        return self.id_
    # ---------- SDO ----------
    def sdo_write(self, index: int, subindex: int, value: int, num: int = 2, signed: bool = True) -> bool:
        data = value.to_bytes(num, byteorder="little", signed=signed)
        cw = [0x2F, 0x2B, 0x27, 0x23]
        sdo_frame = [cw[len(data) - 1], index & 0xFF, (index >> 8) & 0xFF, subindex & 0xFF] + list(data)
        # sdo_frame = [0x2B, index & 0xFF, (index >> 8) & 0xFF, subindex & 0xFF] + list(data)
        msg = can.Message(
            arbitration_id= self.COB_SDO_ID + self.id(),
            data=bytes(sdo_frame).ljust(8, b"\x00"),
            is_extended_id=False,
            is_fd=True,
        )

        self.bus.send(msg,timeout=0.5)
        print(msg)
        time.sleep(0.01)
        return True

    def sdo_read(self, node: int, index: int, subindex: int) -> Optional[int]:
        pass

    # ---------- PDO ----------
    def pdo_write(self, data: bytes) -> bool:
        msg = can.Message(
            arbitration_id= self.COB_PTX_ID + self.id(),
            is_fd=True,
            bitrate_switch=True,
            data=data,
            is_extended_id=False
        )
        self.bus.send(msg)
        return True

    def pdo_poll(self):
        set_thread_priority()
        timeout = 0
        while True:
            rx = self.bus.recv(timeout=1.0)
            if rx:
                cob = rx.arbitration_id & 0xFF0
                if cob == 0x700:
                    if self.pdo_cbk:
                        timeout = timeout + 1
                        if timeout > 5:
                            timeout = 0
                            self.pdo_cbk()
                    continue

                if self.pdo_cbk and cob == 0x480:
                    timeout = 0
                    self.pdo_cbk(rx.arbitration_id & 0xF, rx.data)

                if self.debug:
                    print(rx)

    def add_cbk(self, cbk: callable):
        self.pdo_cbk = cbk

    def shutdown(self) -> None:
        self.stop_event.set()
        time.sleep(0.2)
        self.bus.shutdown()

bus = CANBus()