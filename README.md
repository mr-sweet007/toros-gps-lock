# Toros Team — Y-04 GPS Lock (C++17 / ROS 2 / ArduPlane SITL + Gazebo Harmonic)

TEKNOFEST 2026 Savaşan İHA Haberleşme Dokümanı şemasına (`konumBilgileri`, `zaman_farki`, `iha_hizi`, `hss_koordinat_bilgileri`) birebir uyumlu **C++17 GPS Lock** hedef seçimi, CTRV/Lead Pursuit öngörüsü, teğet ön-telafili LOS Ray yaklaşma güdümü, 5 sn kilitli belirsizlik-duyarlı CPA çarpışma önleme ve çoklu-HSS/çokgen güvenlik katmanı.

## Dizin Yapısı

- `src/toros_interfaces/` — ROS 2 özel mesaj tanımları (`EnemyTelemetry.msg`, `HssZone.msg`, `GpsLockStatus.msg`)
- `src/toros_gps_lock/` — Çekirdek C++17 GPS Lock kütüphanesi, ROS 2 düğümü (`gps_lock_ros2_node` — `MAV_CMD_DO_REPOSITION` + pilot manuel devralma koruması) ve bağımsız MAVLink SITL koşucusu (`gps_lock_sitl_runner`)
- `simulation/` — İki uçaklı Mini Talon V-Tail Gazebo Harmonic dünyası (`dual_vtail_runway.sdf`), `mini_talon_vtail_pursuer` modeli (85° burun kamerası dahil) ve ArduPlane V-Tail parametre dosyaları
- `scripts/run_gazebo_sitl_test.sh` — Tek komutla Gazebo + 2x ArduPlane SITL + C++ GPS Lock doğrulama başlatıcısı

## 1. Standalone CMake ile Derleme ve Birim Testi

```bash
cmake -S src/toros_gps_lock -B build/toros_gps_lock -DCMAKE_CXX_COMPILER=/usr/bin/g++ -DCMAKE_BUILD_TYPE=Release
cmake --build build/toros_gps_lock -j4
./build/toros_gps_lock/test_gps_lock
```

## 2. Gazebo Harmonic + 2x ArduPlane SITL Üzerinde Canlı Test

### 3B Gazebo Arayüzü (GUI) ile Görsel İzleme
```bash
# Sabit parkur (manevrasız)
./scripts/run_gazebo_sitl_test.sh --gui --no-evasive

# Gerçekçi yumuşak kaçış
./scripts/run_gazebo_sitl_test.sh --gui --mild

# Sert kaçış + çoklu HSS testi
./scripts/run_gazebo_sitl_test.sh --gui --hss
```

### Arayüzsüz (Headless) Hızlı Doğrulama Testi
```bash
./scripts/run_gazebo_sitl_test.sh
```

Test sonunda terminalde **Y-04 Doğrulama Raporu** (`>= 30 sn` kesintisiz takip ve `< 100 m` ortalama mesafe) basılır ve uçuş telemetrisi `logs/sitl_gps_lock_log.csv` dosyasına kaydedilir.

## 3. ROS 2 (Humble / Jazzy) + MAVROS2 ile Derleme ve Çalıştırma

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select toros_interfaces toros_gps_lock
source install/setup.bash
ros2 launch toros_gps_lock gps_lock.launch.py
```
