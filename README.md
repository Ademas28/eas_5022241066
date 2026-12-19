# eas_5022241066 — Robot Patroli Otonom TurtleBot3 (ROS 1 Noetic)

EAS Sistem Robot Otonom (EE234755) — Ademas Fazri Sunaryo / 5022241066

TurtleBot3 Burger berpatroli otonom di dunia Gazebo `turtlebot3_house`: membangun peta (gmapping),
melokalisasi diri (AMCL), mengunjungi 5 titik patroli di 5 ruangan berbeda melalui `move_base`, lalu
kembali ke titik awal tanpa teleop.

## Tautan

- Video demo (YouTube): https://youtu.be/C6MUXUhmfkQ
- Rosbag `mapping.bag`, `mission.bag`, `mission_encoder.bag` (Google Drive):
  https://drive.google.com/drive/folders/1ERoSnFP0HRXYgKgDAFBg3DKiFJ81nSAT

## Struktur package

```
eas_5022241066/
├── CMakeLists.txt, package.xml
├── config/
│   ├── patrol_points.yaml     # titik patroli + parameter mission_manager (ganti tanpa ubah kode)
│   ├── mapping_route.yaml     # rute eksplorasi saat pemetaan
│   ├── nav_overrides.yaml     # penyesuaian costmap/DWA
│   ├── gmapping_overrides.yaml
│   └── safety.yaml            # ambang jarak safety_monitor
├── launch/
│   ├── gazebo_house.launch    # simulasi Gazebo (dijalankan terpisah)
│   ├── mapping.launch         # Soal 3: gmapping (+ explorer otomatis / teleop)
│   └── eas_patrol.launch      # Soal 2c/4: AMCL + map_server + move_base + seluruh node misi
├── maps/        map.pgm, map.yaml
├── msg/         ObstacleStatus.msg, PatrolStatus.msg
├── srv/         StartPatrol.srv, SetMode.srv
├── rviz/        patrol.rviz, mapping.rviz
├── worlds/      turtlebot3_house.world (salinan asli, hanya pose kamera GUI yang diubah)
└── scripts/
    ├── mission_manager.py     # urutan titik patroli -> move_base (actionlib), service /start_patrol & /set_mode
    ├── safety_monitor.py      # /scan -> /obstacle_status, gerbang /cmd_vel_nav -> /cmd_vel
    ├── path_metrics.py        # jalur /trajectory/{amcl,odom} untuk RViz + metrik + CSV
    ├── mapping_explorer.py    # pengganti teleop saat pemetaan (rute dari YAML)
    └── pose_analysis.py       # Soal 5: analisis rosbag (quaternion->yaw, plot lintasan)
```

## Instalasi

Ubuntu 20.04 + ROS Noetic:

```bash
sudo apt install ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations ros-noetic-slam-gmapping \
  ros-noetic-amcl ros-noetic-map-server ros-noetic-move-base ros-noetic-dwa-local-planner \
  ros-noetic-rqt-graph python3-matplotlib
mkdir -p ~/eas_ws/src && cd ~/eas_ws/src
git clone https://github.com/Ademas28/eas_5022241066.git
cd ~/eas_ws && catkin_make && source devel/setup.bash
echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
```

> Dunia `turtlebot3_house` memerlukan model `cafe_table`, `first_2015_trash_can`, `mailbox`, `table_marble`
> dari [osrf/gazebo_models](https://github.com/osrf/gazebo_models). Jika Gazebo "hang" saat start,
> salin keempat folder tersebut ke `~/.gazebo/models/`.

## Menjalankan

### 1. Pemetaan (Soal 3)

```bash
# terminal 1
roslaunch eas_5022241066 gazebo_house.launch
# terminal 2: rekam rosbag
rosbag record -O mapping.bag /scan /odom /tf /tf_static /map
# terminal 3: gmapping + explorer otomatis (atau explore:=false lalu pakai teleop)
roslaunch eas_5022241066 mapping.launch explore:=true
#   rosrun turtlebot3_teleop turtlebot3_teleop_key     # alternatif manual
# setelah selesai
rosrun map_server map_saver -f $(rospack find eas_5022241066)/maps/map
```

### 2. Misi patroli (Soal 4) — satu perintah

```bash
# terminal 1 (Gazebo, restart agar robot kembali ke pose awal)
roslaunch eas_5022241066 gazebo_house.launch
# terminal 2: lokalisasi + navigasi + seluruh node misi (+ rekam rosbag)
roslaunch eas_5022241066 eas_patrol.launch record:=true
```

Secara default misi otomatis dimulai (`autostart:=true`). Dengan `autostart:=false`, mulai lewat service:

```bash
# pakai titik dari config/patrol_points.yaml
rosservice call /start_patrol "{names: [], points: [], return_home: true}"
# atau kirim daftar titik sendiri
rosservice call /start_patrol "{names: [A, B], points: [{x: -6.3, y: 3.6, theta: 1.57}, {x: 4.8, y: 2.6, theta: 0}], return_home: true}"
# ubah mode: PAUSE / RESUME / HOME / ABORT
rosservice call /set_mode "mode: 'PAUSE'"
```

Titik patroli juga dapat diganti dengan berkas lain: `roslaunch eas_5022241066 eas_patrol.launch patrol_file:=/path/titik.yaml`.

Hasil misi ditulis ke `results/` (`patrol_results.csv`, `patrol_summary.yaml`, `trajectory.csv`, `metrics_summary.yaml`).

### 3. Analisis pose (Soal 5)

```bash
rosrun eas_5022241066 pose_analysis.py --bag bags/mission.bag --map maps/map.yaml \
    --points config/patrol_points.yaml --out results/analysis
```

## Topic / service / action utama

| Jalur | Jenis | Tipe |
|---|---|---|
| `/scan` | topic | sensor_msgs/LaserScan |
| `/obstacle_status` | topic | eas_5022241066/ObstacleStatus |
| `/cmd_vel_nav` → `/cmd_vel` | topic | geometry_msgs/Twist |
| `/amcl_pose` | topic | geometry_msgs/PoseWithCovarianceStamped |
| `/mission/status` | topic | eas_5022241066/PatrolStatus |
| `/mission/markers` | topic | visualization_msgs/MarkerArray |
| `/trajectory/amcl`, `/trajectory/odom` | topic | nav_msgs/Path |
| `/start_patrol` | service | eas_5022241066/StartPatrol |
| `/set_mode` | service | eas_5022241066/SetMode |
| `move_base` | action | move_base_msgs/MoveBaseAction |

## Catatan

- Frame `map` hasil gmapping berimpit dengan frame dunia Gazebo karena pemetaan dimulai dari pose spawn
  (-3.0, 1.0, 0); oleh karena itu pose awal AMCL = (-3.0, 1.0, 0).
- Plugin diff-drive Gazebo TurtleBot3 memakai `odometrySource=world`, sehingga drift odometri di simulasi kecil.
  Untuk eksperimen drift: `roslaunch eas_5022241066 gazebo_house.launch odom_source:=encoder`
  (odometri dari putaran roda; frame odom berawal di (0,0) dan AMCL tetap diberi pose awal (-3.0, 1.0, 0)).
- Rosbag (`bags/*.bag`) tidak disimpan di repositori karena ukurannya besar; tautan cloud ada di laporan.
