#!/usr/bin/env bash
set -euo pipefail

PID_FILE="/tmp/net_fae_robot.pid"
LOG_FILE="/tmp/net_fae_robot.log"

stop_all() {
    if [[ -f "$PID_FILE" ]]; then
        kill "$(cat "$PID_FILE")" 2>/dev/null || true
        rm -f "$PID_FILE"
    fi
    pkill -f "modbus_tcp_robot.py" 2>/dev/null || true
    sleep 0.2
}

start_srv() {
    stop_all
    nohup python3 "$(cd "$(dirname "$0")" ~/net_fae_lab/modbus_tcp_robot.py~/net_fae_lab/modbus_tcp_robot.py pwd)/modbus_tcp_robot.py" "$@" >"$LOG_FILE" 2>&1 &
    echo $! > "$PID_FILE"
    sleep 0.3
    cat "$LOG_FILE"
}

case "${1:-}" in
    healthy)
        start_srv --bind 0.0.0.0 --port 1502 --strict-unit
        ;;
    case1_loopback)
        # Ticket #1: Robot responds to ping, but external PLC gets Connection Refused!
        start_srv --bind 127.0.0.1 --port 1502 --strict-unit
        ;;
    case2_wrong_port)
        # Ticket #2: Service started on non-standard port 1503 instead of 1502
        start_srv --bind 0.0.0.0 --port 1503 --strict-unit
        ;;
    case3_tilt_lock)
        # Ticket #3: TCP connects fine, FC06 write returns OK, but joint_pos refuses to move!
        start_srv --bind 0.0.0.0 --port 1502 --fault tilt_alarm --strict-unit
        ;;
    stop)
        stop_all
        echo "[LAB] Stopped."
        ;;
    *)
        echo "Usage: $0 {healthy|case1_loopback|case2_wrong_port|case3_tilt_lock|stop}"
        exit 1
        ;;
esac
