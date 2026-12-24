# Modular Robotic Manipulator System — Dual-Arm 6-DoF & Closed-Loop Control

**Design, Development, and Control of a Modular Robotic Manipulator System**
ROS 2 Jazzy ve Gazebo Harmonic (`gz-sim 8`) üzerinde geliştirilen; bağımsız namespace'li çift 6-DoF kol, eklem uzayında ayna (mirror) **leader–follower** kontrolü ve `gz.transport13` tabanlı **kapalı çevrim (closed-loop) pick-and-place** simülasyon ortamı.

## Öne Çıkan Özellikler

- **Dual-Arm Namespaced Mimari:** `/left_arm` ve `/right_arm` altında ayrı `controller_manager`, `joint_trajectory_controller`, `joint_state_broadcaster` ve TF ön ekleri.
- **Mirror Leader–Follower:** `follower_node.py`, `/left_arm/joint_states` açılarını `~22.7–25 Hz` aralığında düşük geçiren filtre (`alpha=0.85`) ve ayna dönüşümüyle (`q1 -> -q1`, `q5 -> -q5`, parmak takası) `/right_arm`'a yansıtır.
- **Doğrudan Gazebo Pose (`gz.transport13`):** Nesne pozisyonları `/world/dual_arm_world/dynamic_pose/info` üzerinden okunur.
- **Sim-Time (`/clock`) Senkronizasyonu:** `RTF ≈ 0.5` altında yörüngelerin erken kesilmesini önler.
- **3 Durumlu Akıllı Retry (`JAM`/`MISS`/`SLIP`):** `FINGER_OPEN = 0.003 m` alt sınırı ile `lower=0.0` + `q5 != 0` kilitlenmesini önler; temas kaymasında `grip` artırır.
- **Tolerans Tabanlı Başarı:** `closed_loop_pick_place.py`, CSV'deki `success` bayrağını `--tol-mm` (varsayılan `12.0 mm`) eşiğine göre belirler.

## Kurulum ve Çalıştırma

```bash
cd ~/modular_arm_ws && colcon build --symlink-install
source /opt/ros/jazzy/setup.bash && source ~/modular_arm_ws/install/setup.bash

# Terminal 1: Mirror simülasyonu
ros2 launch modular_arm_description dual_arm.launch.py world:=mirror

# Terminal 2: Mirror Follower
python3 ~/modular_arm_ws/data/follower_node.py --mode mirror --grip-mode boost --eval-model box_R --csv ~/modular_arm_ws/data/cl_leader_follower_mirror.csv

# Terminal 3: Closed-Loop Leader
python3 ~/modular_arm_ws/data/closed_loop_pick_place.py --world mirror --arm left_arm
### 2) Sonuç tablosunu ve kapanışı ekle (`>>`):

```bash
cat << 'EOF' >> ~/modular_arm_ws/README.md

## Doğrulanmış Performans Sonuçları

| Eklem / Metrik | Önceki (`leader_follower_mirror.csv`) | Güncel (`cl_leader_follower_mirror.csv`) | Değişim |
| :--- | :---: | :---: | :---: |
| `shoulder_yaw_joint` RMSE | `3.21°` | **`1.28°`** (`0.0223 rad`) | **-60%** |
| `shoulder_pitch_joint` RMSE | `2.44°` | **`1.08°`** (`0.0188 rad`) | **-56%** |
| `elbow_pitch_joint` RMSE | `5.22°` | **`2.99°`** (`0.0522 rad`) | **-43%** |
| `wrist_pitch_joint` RMSE | `12.84°` | **`6.70°`** (`0.1170 rad`) | **-48%** |
| `wrist_roll_joint` RMSE | `3.21°` | **`1.28°`** (`0.0223 rad`) | **-60%** |
| `box_R` Kalkış Yüksekliği | `~52.7 mm` | **`85.5 mm`** (`0.277 -> 0.363 m`) | Tam kalkış |
| `box_R` Hedef Sapması | `~21–23 mm` | **`0.5 mm`** (`0.300, 0.181`) | **~44× iyileşme** |

## Sonraki Adımlar

- Parmak eklemlerinin `effort_controllers/JointGroupEffortController` ile doğrudan kuvvet kontrolüne geçirilmesi.
- İki kolun aynı geniş nesneyi birlikte kavrayıp taşıdığı **cooperative manipulation** aşaması.
