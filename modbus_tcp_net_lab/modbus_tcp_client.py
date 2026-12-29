#!/usr/bin/env python3
"""Zero-dependency Modbus TCP diagnostic client with MBAP/PDU hex dissection."""
import argparse
import socket
import struct
import sys

EXCEPTIONS = {
    0x01: "Illegal Function",
    0x02: "Illegal Data Address",
    0x03: "Illegal Data Value",
    0x04: "Slave Device Failure",
    0x0B: "Gateway Target Device Failed to Respond (Unit ID mismatch)",
}


def transact(host: str, port: int, tx_id: int, unit_id: int, pdu: bytes, timeout: float = 2.0) -> bytes:
    mbap = struct.pack(">HHHB", tx_id, 0x0000, len(pdu) + 1, unit_id)
    req = mbap + pdu
    print(f"  TX [{len(req):2d}B] MBAP={mbap.hex(' ')} | PDU={pdu.hex(' ')}")
    with socket.create_connection((host, port), timeout=timeout) as s:
        s.settimeout(timeout)
        s.sendall(req)
        hdr = s.recv(7)
        if len(hdr) < 7:
            raise RuntimeError(f"Short MBAP header: {hdr.hex(' ')}")
        r_tx, r_proto, r_len, r_unit = struct.unpack(">HHHB", hdr)
        body = s.recv(r_len - 1)
        print(f"  RX [{7+len(body):2d}B] MBAP={hdr.hex(' ')} | PDU={body.hex(' ')}")
        if body[0] & 0x80:
            code = body[1] if len(body) > 1 else 0
            print(f"  [MODBUS EXCEPTION] FC=0x{body[0]:02X} Code=0x{code:02X} ({EXCEPTIONS.get(code, 'Unknown')})")
            return body
        return body


def main() -> int:
    ap = argparse.ArgumentParser(description="Modbus TCP FAE Diagnostic Client")
    ap.add_argument("host", default="127.0.0.1", nargs="?")
    ap.add_argument("--port", type=int, default=1502)
    ap.add_argument("--unit", type=int, default=1)
    ap.add_argument("--read", nargs=2, type=int, metavar=("START", "COUNT"), help="FC03 Read Holding Registers")
    ap.add_argument("--write", nargs=2, type=int, metavar=("ADDR", "VAL"), help="FC06 Write Single Register")
    ap.add_argument("--demo", action="store_true", help="Run full healthy + exception dissection demo")
    args = ap.parse_args()

    if args.demo:
        print(f"=== 1) FC03 Read 8 Holding Registers from {args.host}:{args.port} (unit={args.unit}) ===")
        body = transact(args.host, args.port, 1, args.unit, struct.pack(">BHH", 0x03, 0, 8))
        if not (body[0] & 0x80):
            regs = struct.unpack(">8H", body[2:])
            print(
                f"  Decoded: status=0x{regs[0]:04X} vref={regs[1]}mV temp={regs[2]/10:.1f}C "
                f"bus={regs[3]}mV/{regs[4]}mA pos={regs[5]} target={regs[6]} estop={regs[7]}"
            )
        print("\n=== 2) FC06 Write target joint_pos=3000 (reg 0x0006) & verify ===")
        transact(args.host, args.port, 2, args.unit, struct.pack(">BHH", 0x06, 6, 3000))
        body2 = transact(args.host, args.port, 3, args.unit, struct.pack(">BHH", 0x03, 5, 2))
        if not (body2[0] & 0x80):
            pos, tgt = struct.unpack(">2H", body2[2:])
            print(f"  Decoded: joint_pos={pos}, joint_target={tgt}")
        print("\n=== 3) Intentional Protocol Faults (what FAE sees on customer PLC misconfig) ===")
        print("  a) Out-of-range read (start=0, count=12 on an 8-register device):")
        transact(args.host, args.port, 4, args.unit, struct.pack(">BHH", 0x03, 0, 12))
        print("  b) Wrong Unit ID (unit=2 instead of 1):")
        transact(args.host, args.port, 5, 2, struct.pack(">BHH", 0x03, 0, 1))
        return 0

    if args.read:
        start, count = args.read
        body = transact(args.host, args.port, 1, args.unit, struct.pack(">BHH", 0x03, start, count))
        if not (body[0] & 0x80):
            regs = struct.unpack(f">{count}H", body[2:])
            print("  Registers:", [f"0x{start+i:04X}={v} (0x{v:04X})" for i, v in enumerate(regs)])
    elif args.write:
        addr, val = args.write
        transact(args.host, args.port, 1, args.unit, struct.pack(">BHH", 0x06, addr, val))
    else:
        ap.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
