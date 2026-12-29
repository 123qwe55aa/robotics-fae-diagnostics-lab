# Robotics FAE Diagnostics Lab (ROS2 Humble + Modbus TCP / Linux Networking)

A hands-on, zero-hardware-required fault-injection and field-diagnostics sandbox built for **Robotics Field Application Engineers (FAE)** and **Global Technical Support Engineers**.

Covers the two most common classes of real customer escalations in collaborative arms, humanoids, and commercial autonomous robots:
1. **ROS2 Humble Communication & Middleware Faults (`ros2_fae_lab/`)** — QoS mismatch, `/cmd_vel` multi-publisher conflicts, broken TF2 trees, `ROS_DOMAIN_ID` isolation, and dirty/laggy `/scan` data capture via `ros2 bag`.
2. **Industrial Network & Modbus TCP Faults (`modbus_tcp_net_lab/`)** — `127.0.0.1` loopback binding (`Connection refused`), port/routing triage (`ss -tulpn`, `ip route`, VPN/TUN interference), raw MBAP + PDU hex dissection, Modbus protocol exceptions (`0x83 0x02`, `0x83 0x0B`), and actuator safety-interlock bitmask debugging (`0x0000 = 0x0004`).

> **Companion Hardware Project**: For the physical embedded side (STM32F407VET6, shared `I2C1` OLED/MPU6050/INA219, binary Modbus RTU over USB CDC, Saleae Logic 2 decoding, and Internal Flash Sector 7 fault blackbox), see [stm32f407-robot-safety-blackbox](https://github.com/123qwe55aa/stm32f407-robot-safety-blackbox).

---

## Repository Structure

```text
.
├── ros2_fae_lab/                       # ROS2 Humble 5-ticket fault-injection sandbox
│   ├── lab.sh                          # Launches healthy baseline or case1..case5
│   └── src/fae_sim_bot/
│       ├── package.xml
│       ├── setup.py / setup.cfg
│       └── fae_sim_bot/
│           ├── robot_sim_node.py       # Simulated robot base (/scan, /tf, /cmd_vel)
│           ├── customer_ctrl_node.py   # Customer navigation controller
│           └── rogue_pub_node.py       # Competing /cmd_vel publisher fault injector
└── modbus_tcp_net_lab/                 # Zero-dependency Modbus TCP + Linux network lab
    ├── lab.sh                          # Launches healthy / case1_loopback / case2_wrong_port / case3_tilt_lock
    ├── modbus_tcp_robot.py             # Simulated robot Modbus TCP server (MBAP + PDU)
    └── modbus_tcp_client.py            # Diagnostic client with MBAP/PDU hex dissector
```

---

## Part 1: ROS2 Humble Fault-Diagnosis Sandbox (`ros2_fae_lab/`)

### Build & Run (Ubuntu 22.04 + ROS2 Humble)

```bash
cd ros2_fae_lab
source /opt/ros/humble/setup.bash
colcon build --packages-select fae_sim_bot
./lab.sh healthy     # Baseline: /robot_sim_base + /customer_nav_ctrl (Domain 0)
./lab.sh case1       # Inject Ticket #1 (or case2 .. case5)
./lab.sh stop        # Cleanly terminate nodes and reset ros2 daemon cache
```

### 5 Field Escalation Scenarios & Verification Cheatsheet

| Case | Simulated Customer Ticket | Diagnostic Commands | Root Cause & Field Fix |
| :--- | :--- | :--- | :--- |
| **`case1`** | *"`/scan` appears in `ros2 topic list`, but our controller receives zero lidar frames."* | `ros2 topic info /scan -v` | **QoS Reliability Mismatch**: publisher is `BEST_EFFORT` while subscriber requested `RELIABLE`. Align subscriber QoS (`SensorDataQoS` / `BEST_EFFORT`). |
| **`case2`** | *"Robot stutters and fights our velocity commands."* | `ros2 topic info /cmd_vel -v` → `ps aux` / `grep` | **Multi-Publisher Conflict**: `/cmd_vel` `Publisher count: 2` (`rogue_pub` injecting competing zero/reverse velocities). Identify PID and stop stray node. |
| **`case3`** | *"RViz/Nav2 cannot look up transform `odom -> base_link`."* | `ros2 run tf2_ros tf2_echo odom base_link`, `ros2 run tf2_tools view_frames`, `ros2 param list` | **Broken TF2 Chain**: `publish_tf` parameter set to `false` on `/robot_sim_base`. Hot-fix live via `ros2 param set /robot_sim_base publish_tf true`. |
| **`case4`** | *"Robot processes are running on site, but our shell sees zero nodes/topics."* | `ps -ef \| grep robot_sim`, `tr '\0' '\n' < /proc/<PID>/environ \| grep ROS_DOMAIN_ID` | **DDS Domain Isolation**: robot started under `ROS_DOMAIN_ID=42` while operator shell uses default `0`. Export matching `ROS_DOMAIN_ID=42` (or check FastDDS multicast/Discovery Server in Docker/k3s). |
| **`case5`** | *"Lidar feels laggy and navigation halted; capture evidence for R&D."* | `ros2 topic hz /scan`, `ros2 topic echo /scan --once`, `ros2 bag record -o ticket105 /scan /tf /tf_static /cmd_vel` | **Sensor Degradation + Dirty Data**: `/scan` dropped from `10.0 Hz` to `1.5 Hz` and emits `.nan`/`.inf` ranges. Record bag (`ros2 bag info` / `play`) for offline R&D reproduction. |

---

## Part 2: Industrial Network & Modbus TCP Lab (`modbus_tcp_net_lab/`)

Zero external dependencies — runs on any Python 3 Linux/macOS machine (or across two LAN hosts to simulate a customer PLC laptop connecting to a robot controller).

### Modbus RTU vs. Modbus TCP Frame Comparison

```text
Modbus RTU (RS-485 / Serial):
  [SlaveID 1B] + [PDU: FC + StartAddr + Count/Val] + [CRC-16 2B]

Modbus TCP (Ethernet / Port 502):
  [MBAP Header 7B: TxID(2B) ProtoID(0x0000,2B) Len(2B) UnitID(1B)] + [Identical PDU]
  (No CRC-16: Ethernet FCS + TCP checksum guarantee transport integrity)
```

Real over-the-wire capture (`192.168.2.143 -> 192.168.2.201:1502`):

```text
TX [12B] MBAP=00 01 00 00 00 06 01 | PDU=03 00 00 00 08   # FC03 read regs 0x0000..0x0007
RX [25B] MBAP=00 01 00 00 00 13 01 | PDU=03 10 00 00 09 bf 01 31 0c e4 00 08 08 00 08 00 00 00
```

Protocol exception verification:
- `PDU=83 02` (`0x03 | 0x80`, Code `0x02`): **Illegal Data Address** (customer PLC requested 12 registers on an 8-register device).
- `PDU=83 0b` (`0x03 | 0x80`, Code `0x0B`): **Gateway Target Device Failed to Respond** (Unit ID mismatch).

### Run the Network Fault Scenarios

On the robot controller host (or locally):

```bash
cd modbus_tcp_net_lab
./lab.sh healthy            # 0.0.0.0:1502 normal operation
./lab.sh case1_loopback     # Ticket #1: ping OK, PLC gets Connection Refused (127.0.0.1 bind)
./lab.sh case2_wrong_port   # Ticket #2: service listening on non-standard port 1503
./lab.sh case3_tilt_lock    # Ticket #3: FC06 write returns OK, but joint stays locked (0x0000 = 0x0004)
./lab.sh stop
```

On the FAE / PLC client host:

```bash
python3 modbus_tcp_client.py <ROBOT_IP> --demo
python3 modbus_tcp_client.py <ROBOT_IP> --write 6 3000
python3 modbus_tcp_client.py <ROBOT_IP> --read 0 8
```

### 4-Layer Field Network Triage Reference

| Symptom | Wire / Kernel Behavior | First Diagnostic Commands |
| :--- | :--- | :--- |
| **`Connection refused`** (instant) | Packet reached host, but port has no listener → host returns **TCP RST** | On robot: `ss -tulpn \| grep <port>` (check stopped service, wrong port, or `127.0.0.1` loopback bind) |
| **`Connection timed out`** (hangs) | **TCP SYN** gets no response (silent drop or wrong route) | Client & robot: `ping`, `nc -zv`, `ip -br a`, `ip route` (check firewall `DROP`, subnet mask mismatch, or VPN/proxy TUN interface hijacking LAN traffic) |
| **Write succeeds, robot won't move** | Transport & Modbus framing healthy; firmware safety interlock active | Read status bitmask `0x0000` (e.g., `0x0004` = `0b0100` → bit 2 = `>45° Tilt Fault`, bit 0 = E-Stop, bit 3 = IWDG reset) |

---

## License

MIT License — see [LICENSE](LICENSE).
