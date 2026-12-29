#!/usr/bin/env python3
"""
Simulated Robot Controller Modbus TCP Server (MBAP + PDU, zero dependencies).
Register map matches STM32F407 Safety Interlock Node (0x0000..0x0007):
  0x0000: status bitmask (bit0=estop, bit2=tilt, bit3=wdg_reset)
  0x0001: vref_mv (2495)
  0x0002: die_temp_x10 (305 -> 30.5C)
  0x0003: bus_mv (3300)
  0x0004: bus_ma (8)
  0x0005: joint_pos (0..4095)
  0x0006: joint_target (0..4095, R/W)
  0x0007: remote_estop (0/1, R/W)
"""
import argparse
import socket
import struct
import sys
import threading

SLAVE_ID = 1


class RobotState:
    def __init__(self, fault_mode: str = "healthy"):
        self.fault_mode = fault_mode
        self.estop = 0
        self.tilt = 1 if fault_mode == "tilt_alarm" else 0
        self.wdg_reset = 0
        self.vref_mv = 2495
        self.temp_x10 = 305
        self.bus_mv = 3300
        self.bus_ma = 8
        self.joint_pos = 2048
        self.joint_target = 2048

    def read_reg(self, addr: int) -> int:
        status = (self.estop << 0) | (self.tilt << 2) | (self.wdg_reset << 3)
        table = {
            0: status,
            1: self.vref_mv,
            2: self.temp_x10,
            3: self.bus_mv,
            4: self.bus_ma,
            5: self.joint_pos,
            6: self.joint_target,
            7: self.estop,
        }
        return table[addr]

    def write_reg(self, addr: int, val: int) -> int | None:
        if addr == 6:
            if val > 4095:
                return 0x03  # Illegal Data Value
            self.joint_target = val
            if not self.estop and not self.tilt:
                self.joint_pos = val
            return None
        if addr == 7:
            if val not in (0, 1):
                return 0x03
            self.estop = val
            return None
        return 0x02  # Illegal Data Address (read-only or out of range)


def build_mbap(tx_id: int, unit_id: int, pdu: bytes) -> bytes:
    return struct.pack(">HHHB", tx_id, 0x0000, len(pdu) + 1, unit_id) + pdu


def handle_client(conn: socket.socket, addr, state: RobotState, strict_unit: bool):
    print(f"[TCP] Client connected: {addr}", flush=True)
    try:
        while True:
            hdr = conn.recv(7)
            if len(hdr) < 7:
                break
            tx_id, proto_id, length, unit_id = struct.unpack(">HHHB", hdr)
            pdu_len = length - 1
            if proto_id != 0 or pdu_len <= 0 or pdu_len > 252:
                break
            pdu = conn.recv(pdu_len)
            if len(pdu) < pdu_len:
                break

            print(
                f"[RX] MBAP(tx={tx_id}, proto={proto_id}, len={length}, unit={unit_id}) "
                f"PDU={pdu.hex(' ')}",
                flush=True,
            )

            if strict_unit and unit_id != SLAVE_ID:
                # Exception 0x0B: Gateway Target Device Failed to Respond
                resp = build_mbap(tx_id, unit_id, struct.pack(">BB", pdu[0] | 0x80, 0x0B))
                conn.sendall(resp)
                continue

            fc = pdu[0]
            if fc == 0x03 and len(pdu) == 5:
                start, count = struct.unpack(">HH", pdu[1:5])
                if count == 0 or start + count > 8:
                    resp = build_mbap(tx_id, unit_id, struct.pack(">BB", fc | 0x80, 0x02))
                else:
                    vals = [state.read_reg(start + i) for i in range(count)]
                    body = struct.pack(f">BB{count}H", fc, count * 2, *vals)
                    resp = build_mbap(tx_id, unit_id, body)
            elif fc == 0x06 and len(pdu) == 5:
                reg_addr, reg_val = struct.unpack(">HH", pdu[1:5])
                err = state.write_reg(reg_addr, reg_val)
                if err is not None:
                    resp = build_mbap(tx_id, unit_id, struct.pack(">BB", fc | 0x80, err))
                else:
                    resp = build_mbap(tx_id, unit_id, pdu)
            else:
                resp = build_mbap(tx_id, unit_id, struct.pack(">BB", fc | 0x80, 0x01))

            print(f"[TX] {resp.hex(' ')}", flush=True)
            conn.sendall(resp)
    finally:
        conn.close()
        print(f"[TCP] Client disconnected: {addr}", flush=True)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bind", default="0.0.0.0", help="Bind IP (e.g. 0.0.0.0 or 127.0.0.1)")
    ap.add_argument("--port", type=int, default=1502, help="Modbus TCP port (default 1502)")
    ap.add_argument("--fault", default="healthy", choices=["healthy", "tilt_alarm"])
    ap.add_argument("--strict-unit", action="store_true", help="Reject unit_id != 1 with 0x0B")
    args = ap.parse_args()

    state = RobotState(args.fault)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.bind, args.port))
    srv.listen(5)
    print(
        f"[ROBOT-MODBUS-TCP] Listening on {args.bind}:{args.port} "
        f"(fault={args.fault}, strict_unit={args.strict_unit})",
        flush=True,
    )
    try:
        while True:
            conn, addr = srv.accept()
            t = threading.Thread(
                target=handle_client, args=(conn, addr, state, args.strict_unit), daemon=True
            )
            t.start()
    except KeyboardInterrupt:
        pass
    finally:
        srv.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
