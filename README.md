# fra503_fusion — Navigation ด้วย Camera-Lidar Sensor Fusion

**FRA503 (AMR) Assignment 11** · PPP (68411) · FIBO, KMUTT
ROS 2 Jazzy · Nav2 · Gazebo Harmonic · TurtleBot3 Waffle

package นี้ใช้กล้อง RGB หาสิ่งกีดขวางที่ **เตี้ยกว่าระนาบสแกนของ lidar** แล้วรวมกับ lidar scan
เป็น `/scan_fused` ให้ costmap ของ Nav2 หุ่นจึงหลบสิ่งกีดขวางที่ lidar มองไม่เห็นได้
และมีสคริปต์ทดลองเทียบ **lidar อย่างเดียว** กับ **camera-lidar fusion** แบบอัตโนมัติ

---

## สารบัญ
1. [แนวคิด](#1-แนวคิด)
2. [โครงสร้างระบบ](#2-โครงสร้างระบบ)
3. [ติดตั้ง](#3-ติดตั้ง)
4. [รันการทดลอง](#4-รันการทดลอง)
5. [รันทีละส่วนและดูใน RViz](#5-รันทีละส่วนและดูใน-rviz)
6. [Topics, services และพารามิเตอร์](#6-topics-services-และพารามิเตอร์)
7. [ฉากทดลองและตัวชี้วัด](#7-ฉากทดลองและตัวชี้วัด)
8. [มีกล้อง กับ ไม่มีกล้อง](#8-มีกล้อง-กับ-ไม่มีกล้อง)
9. [แก้ปัญหา](#9-แก้ปัญหา)
10. [ไฟล์ใน package](#10-ไฟล์ใน-package)

---

## 1. แนวคิด

- **ปัญหา** lidar LDS ของ TurtleBot3 สแกนระนาบเดียวที่สูง ~0.13 m วัตถุที่เตี้ยกว่านั้น
  (กล่อง 0.08 m, ธรณีประตู, ของบนพื้น) ไม่ตัดลำแสงเลย → costmap ว่าง → planner วางเส้นทับ → หุ่นชน
- **กล้อง** ของ Waffle อยู่สูง 0.117 m มองตรงไปข้างหน้า วัตถุบนพื้นจึงอยู่ใต้เส้นขอบฟ้าของภาพ
  แถวพิกเซลที่วัตถุแตะพื้นบอกระยะได้เมื่อพื้นเรียบ (inverse perspective mapping, IPM):

  ```
  x_c = h · fy / (v − cy)          (ระยะไปข้างหน้า)
  y_c = −(u − cx) · x_c / fx        (ระยะไปทางซ้าย)
  ```

- **การรวม (fusion)** ทำที่ระดับ scan: ทุกลำแสง `r_fused = min(r_lidar, r_camera)`
  ได้ `/scan_fused` รูปแบบเดียวกับ `/scan` → ใช้กับ Nav2 ได้โดยไม่ต้องแก้ Nav2
- **หน่วยความจำ** จุดที่กล้องเห็นถูกเก็บใน odom frame เพราะตอนหุ่นขับผ่านข้างกล่อง
  กล่องหลุดจากภาพ ถ้าไม่จำไว้ ลำแสง lidar ที่ลอดเหนือกล่องจะ ray-trace ลบกล่องออกจาก costmap

## 2. โครงสร้างระบบ

```
 Camera /camera/image_raw ──► camera_obstacle_node ──► /camera_scan ─┐
                              (mask → foot → IPM)                    ▼
 Lidar  /scan ─────────────────────────────────────────────► scan_fusion_node ──► /scan_fused ──► Nav2 costmaps
        │                                                   (min + memory)                       (sensor:=fusion)
        └──────────────────────────────────────────────────────────────────────────────────────► AMCL
```

| Node | Input | Output | ทำอะไร |
|---|---|---|---|
| `camera_obstacle_node` | `/camera/image_raw`, `/camera/camera_info` | `/camera_scan`, `/camera_obstacles/debug` | หาพิกเซลสีอิ่มตัว → จุดแตะพื้นล่างสุดของแต่ละคอลัมน์ → IPM → LaserScan (0.5°, ±29.5°) |
| `scan_fusion_node` | `/scan`, `/camera_scan`, TF | `/scan_fused`, `/scan_fusion/memory` | เก็บจุดกล้องใน odom, ลืมจุดที่เก่าหรือกล้องเห็นว่าว่างแล้ว, รวมด้วย min |

AMCL ใช้ `/scan` ของ lidar เดิมเสมอ (map มีแต่สิ่งที่ lidar เห็น) fusion มีผลกับ costmap เท่านั้น

## 3. ติดตั้ง

### ต้องมี
- ROS 2 Jazzy (Ubuntu 24.04 หรือ Docker image) พร้อม workspace `~/turtlebot3_ws`
- `turtlebot3_gazebo` (Gazebo Harmonic), `nav2_bringup`, `nav2_simple_commander`,
  `ros_gz_bridge`, `ros_gz_interfaces`, python3-numpy, python3-matplotlib

```bash
sudo apt update
sudo apt install ros-jazzy-turtlebot3-gazebo ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander \
  ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-interfaces python3-numpy python3-matplotlib
```

### Build
```bash
# ถ้าใช้ Docker: ที่เครื่อง host
sudo docker cp ~/Downloads/fra503_fusion.zip tb3dev:/root/
sudo docker exec -it tb3dev bash

# ใน container / เครื่อง ROS
cd ~/turtlebot3_ws/src && rm -rf fra503_fusion && unzip -o ~/fra503_fusion.zip
cd ~/turtlebot3_ws && colcon build --packages-select fra503_fusion
source install/setup.bash
```

### ตรวจว่าติดตั้งถูก
```bash
python3 -m pytest ~/turtlebot3_ws/src/fra503_fusion/test -q   # ต้องผ่าน 4 test
ros2 pkg executables fra503_fusion                              # camera_obstacle_node, scan_fusion_node, trial_runner, analyze
```

## 4. รันการทดลอง

สคริปต์เดียวรันทุกอย่าง: Gazebo (ไม่มีหน้าต่าง) → node ของ fusion → Nav2 โหมด lidar N รอบ
→ Nav2 โหมด fusion N รอบ → วิเคราะห์

```bash
bash ~/turtlebot3_ws/src/fra503_fusion/scripts/run_compare.sh 1          # ลองโหมดละ 1 รอบ
bash ~/turtlebot3_ws/src/fra503_fusion/scripts/run_compare.sh 10         # ชุดจริง โหมดละ 10 รอบ
bash ~/turtlebot3_ws/src/fra503_fusion/scripts/run_compare.sh 10 fusion  # โหมดเดียว
GUI=true bash ~/turtlebot3_ws/src/fra503_fusion/scripts/run_compare.sh 1 # เปิดหน้าต่าง Gazebo
```

| ผลลัพธ์ | ที่อยู่ |
|---|---|
| ตารางสรุป | `~/fusion_results/summary_table.md` |
| ผลรายรอบ | `~/fusion_results/summary.csv` |
| เส้นทางทุกรอบ | `~/fusion_results/fig_trajectories.png` |
| success / เวลา / ระยะห่าง | `~/fusion_results/fig_metrics.png` |
| ข้อมูลดิบ 10 Hz | `~/fusion_results/<lidar\|fusion>/trial_XX.csv` |
| log | `/tmp/fusion_sim.log`, `/tmp/fusion_nodes.log`, `/tmp/fusion_nav_<mode>.log` |

ชุด 10 รอบใช้ ~30–40 นาที โหมด lidar ช้ากว่าเพราะหุ่นชนกล่องแล้วกู้ตัวจนหมดเวลา (120 s/รอบ)
หยุดด้วย **Ctrl+C** (ห้าม Ctrl+Z)

## 5. รันทีละส่วนและดูใน RViz

```bash
# แท็บ 1 — Gazebo + Waffle
ros2 launch fra503_fusion sim.launch.py            # gui:=false ถ้าเครื่องช้า
# แท็บ 2 — camera + fusion nodes
ros2 launch fra503_fusion fusion.launch.py
# แท็บ 3 — Nav2 + RViz
ros2 launch fra503_fusion nav.launch.py sensor:=fusion rviz:=true   # หรือ sensor:=lidar
```

ใน RViz กด **Add → By topic** แล้วเพิ่ม
- LaserScan `/scan_fused` (เทียบกับ `/scan`) — จุดของกล่องเตี้ยโผล่เฉพาะใน `/scan_fused`
- LaserScan `/scan_fusion/memory` — จุดที่ node จำไว้
- Image `/camera_obstacles/debug` — เขียว = พิกเซลสิ่งกีดขวาง, น้ำเงิน = จุดแตะพื้น, เหลือง = เส้นขอบฟ้า

แล้วกด **Nav2 Goal** ไปที่ (5, 0)

## 6. Topics, services และพารามิเตอร์

| ชื่อ | ชนิด | ความหมาย |
|---|---|---|
| `/camera_scan` | sensor_msgs/LaserScan (base_footprint) | สิ่งกีดขวางจากกล้อง, `range_min/max` = ช่วงพื้นที่กล้องเห็น |
| `/scan_fused` | sensor_msgs/LaserScan (base_scan) | lidar + กล้อง ให้ Nav2 ใช้ |
| `/scan_fusion/memory` | sensor_msgs/LaserScan | เฉพาะจุดที่จำไว้ (debug) |
| `/camera_obstacles/debug` | sensor_msgs/Image | ภาพ mask + จุดแตะพื้น |
| `/scan_fusion/clear` | std_srvs/Empty | ล้างหน่วยความจำ (trial_runner เรียกทุกรอบ) |
| `/model/waffle/pose` | geometry_msgs/Pose | ตำแหน่งจริงจาก Gazebo (ใช้วัดผล) |

| พารามิเตอร์ (node) | ค่าเริ่มต้น | หมายเหตุ |
|---|---|---|
| `saturation_threshold` (camera) | 0.35 | กล้องจับพื้น/ผนัง → เพิ่ม · จับกล่องไม่ได้ → ลด |
| `cam_x`, `cam_y`, `cam_height` (camera) | 0.069, −0.047, 0.117 m | ตำแหน่งกล้องจาก model.sdf ของ Waffle |
| `max_range` (camera) | 2.5 m | ระยะไกลสุดที่เชื่อ IPM |
| `use_tf_for_camera_pose` (camera) | false | true = อ่านตำแหน่งกล้องจาก TF (หุ่นจริง) |
| `memory_time` (fusion) | 20 s | เวลาที่จำสิ่งกีดขวางที่หลุดจากภาพ |
| `cam_width`, `cam_height`, `cam_rate` (sim.launch) | 320, 240, 10 | ลดจาก 1920×1080 @ 30 Hz เพื่อให้ Gazebo ไม่หนัก |
| `sensor` (nav.launch) | fusion | `lidar` → costmap ใช้ `/scan` · `fusion` → `/scan_fused` |

ตัวอย่าง: `ros2 launch fra503_fusion fusion.launch.py saturation_threshold:=0.45 memory_time:=30.0`

## 7. ฉากทดลองและตัวชี้วัด

ทางเดินกว้าง 1.8 m ยาว 6.2 m เริ่ม (0, 0) หันไป +x เป้าหมาย (5.0, 0)

| สิ่งในฉาก | ตำแหน่ง (x, y) [m] | ขนาด [m] | lidar เห็น | ใน map |
|---|---|---|---|---|
| ผนัง + เสา 4 ต้น (เทา, สูง 0.5 m) | รอบทางเดิน | หนา 0.10 | ✓ | ✓ |
| กล่องเตี้ย 1 (แดง) | (1.70, 0.00) กลางเส้นทางตรง | 0.30 × 0.30 × 0.08 | ✗ | ✗ |
| กล่องเตี้ย 2 (ส้ม) | (3.40, −0.35) | 0.30 × 0.30 × 0.08 | ✗ | ✗ |

ทุกรอบ: ย้ายหุ่นกลับจุดเริ่ม (Gazebo set_pose) → ตั้ง AMCL → ล้าง costmap และหน่วยความจำ → ส่งเป้าหมาย
วัดระยะห่างระหว่าง footprint จริงของ Waffle (x −0.205…0.077, y ±0.155 m) กับกล่องจากตำแหน่งจริงใน Gazebo

| ตัวชี้วัด | ความหมาย |
|---|---|
| Success | ถึงเป้าหมายและไม่ชนกล่อง ภายใน 120 s |
| Contact | ระยะห่าง footprint–กล่อง < 0 |
| Time, path length | เวลาและความยาวเส้นทางของรอบที่สำเร็จ |
| Clearance box 1 / 2 | ระยะห่างน้อยสุดจากกล่องแต่ละใบ |
| Stuck time, recoveries | เวลาที่ไม่ขยับ, จำนวนครั้งที่ Nav2 กู้ตัว |

แก้ฉาก (ตำแหน่งกล่อง ขนาดทาง) ที่ `scripts/make_world.py` แล้วรัน `python3 scripts/make_world.py`
จะได้ทั้ง world และ map ใหม่ที่ตรงกันเสมอ

## 8. มีกล้อง กับ ไม่มีกล้อง

| ประเด็น | ไม่มีกล้อง (lidar อย่างเดียว) | มีกล้อง (camera-lidar fusion) |
|---|---|---|
| สิ่งกีดขวางที่รับรู้ | เฉพาะที่ตัดระนาบ ~0.13 m | เพิ่มของเตี้ยที่กล้องเห็น |
| ความแม่นยำของระยะ | ~±1 cm ถึง 3.5 m | กล้อง: 1 px ≈ 3 cm ที่ 1 m, ≈ 12 cm ที่ 2 m (320×240) |
| มุมมอง | 360° | กล้อง ±29.5°, ไม่เห็นพื้นใกล้กว่า ~0.3 m → ต้องมีหน่วยความจำ |
| สมมติฐาน | ผิววัตถุสะท้อนเลเซอร์ | พื้นเรียบ, กล้องไม่เอียง, รู้ความสูงกล้อง, แยกสีจากพื้นได้ |
| ความไวต่อแสง/พื้นผิว | ต่ำ | สูง: เงา แสงสะท้อน พื้นลาย → false positive / พลาด |
| ภาระคำนวณ | ต่ำ | สูงขึ้น (ประมวลผลภาพทุกเฟรม) |
| ความซับซ้อน | ใช้ Nav2 ได้ตรง ๆ | ต้อง calibrate กล้อง, ซิงค์เวลา (TF ณ เวลาภาพ), จัดการหน่วยความจำ |
| ความปลอดภัย | ชน/ติดของเตี้ย | หลบของเตี้ยได้ แต่ false positive อาจทำให้หยุดหรืออ้อมเกินจำเป็น |
| Localization | AMCL ใช้ lidar | เหมือนเดิม (fusion มีผลเฉพาะ costmap) |

**ข้อจำกัด**: การแยกสิ่งกีดขวางด้วยสีใช้ได้เพราะฉากจำลองมีพื้น/ผนังสีเทา บนหุ่นจริงควรแทน
`ipm.obstacle_mask()` ด้วยกล้อง depth หรือ segmentation พื้น (ส่วน IPM และการรวมใช้ต่อได้)
IPM สมมติพื้นเรียบ และการลบจุดในบริเวณที่กล้องมองไม่คำนึงถึงการบัง

## 9. แก้ปัญหา

| อาการ | สาเหตุ / วิธีแก้ |
|---|---|
| `waiting for camera images ... NONE` | กล้องไม่ render ดู `/tmp/fusion_sim.log` (ต้องมี ogre2, ถ้าใช้ software GL ให้ตั้ง `LIBGL_ALWAYS_SOFTWARE=1`) |
| `Gazebo did not come up` | มี `gz sim` ค้างจากรอบก่อน → `pkill -9 -f "gz sim"` แล้วรันใหม่ |
| log ของ fusion ขึ้น `[no /camera_scan!]` | camera_obstacle_node ไม่ได้ภาพ → `ros2 topic hz /camera/image_raw` |
| `0.0 beams/scan taken from the camera` ตอนหันหากล่อง | ลด `saturation_threshold` หรือดูภาพ `/camera_obstacles/debug` |
| กำแพง/พื้นถูกจับเป็นสิ่งกีดขวาง | เพิ่ม `saturation_threshold` |
| ระยะจากกล้องคลาดเป็นสัดส่วน | ค่า `cam_height` ผิด ตรวจกับวัตถุที่ lidar เห็นด้วย |
| Nav2 ค้าง `waiting for ...` | ใน container หลายตัว ตั้ง `ROS_DOMAIN_ID` ไม่ให้ชนกับหุ่นจริง |

## 10. ไฟล์ใน package

```
fra503_fusion/
├── fra503_fusion/
│   ├── ipm.py                    # คณิตศาสตร์ทั้งหมด (numpy ล้วน, ไม่ต้องมี ROS)
│   ├── camera_obstacle_node.py   # ภาพ → /camera_scan
│   ├── scan_fusion_node.py       # /scan + /camera_scan → /scan_fused
│   ├── trial_runner.py           # ทดลองซ้ำ N รอบ + ground truth
│   └── analyze.py                # ตาราง + กราฟ
├── launch/
│   ├── sim.launch.py             # Gazebo + Waffle + bridge
│   ├── fusion.launch.py          # 2 node ของ fusion
│   └── nav.launch.py             # Nav2 (sensor:=lidar|fusion)
├── config/nav2_waffle.yaml       # Nav2: robot_radius 0.22, DWB, AMCL
├── worlds/fusion_corridor.sdf    # สร้างจาก make_world.py
├── maps/fusion_corridor.{pgm,yaml}
├── scripts/
│   ├── make_world.py             # geometry → world + map
│   └── run_compare.sh            # การทดลองทั้งหมดในแท็บเดียว
├── test/test_ipm.py              # pytest แบบ offline
├── package.xml · setup.py · setup.cfg
└── README.md
```

License: Apache-2.0
