# UAV GNSS Dataset

This dataset provides an open benchmark for the development, evaluation, and comparison of high-precision GNSS positioning and trajectory estimation algorithms under real-world UAV flight conditions. It comprises seven flights conducted in an open-sky environment in Saitama, Japan, using a DJI Matrice 600 Pro equipped with a GNSS receiver and antenna.

<img src="fig/uav_platform.jpg" width="640" alt="DJI Matrice 600 Pro equipped with GNSS sensors">

## Features
- **Raw GNSS observations with high-precision reference trajectories:** 10 Hz multi-frequency (L1/L2/L5), multi-GNSS observations (pseudorange, carrier phase, Doppler, and C/N0) from both the UAV and a nearby base station, along with RTK reference trajectories with fixed ambiguity solutions at every epoch.

- **Long-duration UAV flights:** Seven flights totaling over two and a half hours and 25.4 km, enabling the evaluation of long-term positioning accuracy and trajectory drift.

- **GNSS/IMU integration:** 100 Hz IMU measurements for selected flights, supporting the development and evaluation of GNSS/INS integration algorithms.

- **Ready-to-use ROS 2 environment:** ROS 2 bags compatible with the open-source [gnss_ros_standardization](https://github.com/DaikiNiimi/gnss_ros_standardization) framework, enabling the development and evaluation of real-time GNSS positioning algorithms through data replay.

## Download
```
git clone https://github.com/DaikiNiimi/uav-gnss-dataset.git
cd uav-gnss-dataset
python tools/extract.py
```

## Dataset Overview
The flights are grouped by their dynamics: **steady** flights at low speed (max. ≤ 4.0 m/s) and **dynamic** flights at higher speed (max. ≈ 8 m/s). IMU measurements are available for `steady_04`, `steady_05`, and the dynamic flights.

### Steady Flights

<p align="center">
  <img src="fig/steady_trajectories1.jpg" width="900" alt="Trajectories of steady_01 to steady_03">
  <br>
  <em>Flight trajectories (steady_01–03, from left to right). Background imagery: Google Earth.</em>
</p>

<p align="center">
  <img src="fig/steady_trajectories2.jpg" width="900" alt="Trajectories of steady_04 and steady_05">
  <br>
  <em>Flight trajectories (steady_04–05, from left to right). Background imagery: Google Earth.</em>
</p>

| Flight | Date | Time (GPST) | Duration | Height above base | Max. speed | Flight distance | IMU |
|---|---|---|---|---|---|---|---|
| `steady_01` | 2026-03-13 | 04:31:53 – 04:59:39 | 1666 s | 25–29 m | 2.9 m/s | 3.9 km | — |
| `steady_02` | 2026-03-13 | 05:07:50 – 05:37:52 | 1802 s | 23–84 m | 3.3 m/s | 4.4 km | — |
| `steady_03` | 2026-03-13 | 05:45:56 – 06:13:44 | 1668 s | 32–89 m | 2.6 m/s | 3.2 km | — |
| `steady_04` | 2026-10-28 | 04:56:21 – 05:11:05 | 884 s | 20–24 m | 3.9 m/s | 2.2 km | ✓ |
| `steady_05` | 2026-10-28 | 05:32:54 – 05:42:26 | 572 s | 19–22 m | 4.0 m/s | 0.7 km | ✓ |

### Dynamic Flights

<p align="center">
  <img src="fig/dynamic_trajectories.jpg" width="900" alt="Trajectories of dynamic_01 and dynamic_02">
  <br>
  <em>Flight trajectories (dynamic_01–02, from left to right). Background imagery: Google Earth.</em>
</p>

| Flight | Date | Time (GPST) | Duration | Height above base | Max. speed | Flight distance | IMU |
|---|---|---|---|---|---|---|---|
| `dynamic_01` | 2026-10-28 | 05:56:54 – 06:17:12 | 1218 s | 13–19 m | 7.6 m/s | 4.7 km | ✓ |
| `dynamic_02` | 2026-10-28 | 06:31:03 – 06:56:23 | 1520 s | 13–42 m | 8.0 m/s | 6.3 km | ✓ |

## Directory Structure
```
│  README.md
│  SHA256SUMS : Checksums of the data files
│
├─steady_01
│      rover.obs.gz  : RINEX observation data of the UAV
│      base.obs.gz   : RINEX observation data of the base station
│      base.nav      : RINEX navigation data
│      basepos.txt   : Position of the base station antenna
│      reference.pos : Reference trajectory of the UAV antenna
│
├─steady_02, steady_03
│      ...
├─steady_04
│      rover.obs.gz
│      base.obs.gz
│      base.nav
│      basepos.txt
│      reference.pos
│      rover_imu.csv : IMU data
│
├─steady_05
│      ...
├─dynamic_01
│      rover.obs.gz
│      base.obs.gz
│      base.nav
│      basepos.txt
│      reference.pos
│      rover_imu.csv
│
├─dynamic_02
│      ...
├─bags
│  ├─steady_01 : ROS 2 bag of steady_01
│  │      steady_01_0.mcap
│  │      steady_01_1.mcap
│  │      metadata.yaml
│  │      gnss_time_basis.yaml
│  ├─...
│  └─dynamic_02
│         ...
└─tools
       extract.py       : Decompress all observation files
       check_dataset.py : Check the integrity and consistency of the files
       build_dataset.py : How the files were derived from the raw recordings
```

## Sensor Configuration and Data

| | UAV (steady_01–03) | UAV (steady_04–05, dynamic) | Base Station |
|---|---|---|---|
| GNSS receiver | Septentrio mosaic-X5 | Septentrio AsteRx-i3 D Pro+ | Septentrio mosaic-X5 |
| GNSS antenna | Calian HC990XF | Calian HC990XF | Harxon HX-CSX601A |
| GNSS sampling rate | 10 Hz | 10 Hz | 10 Hz |
| GNSS data format | RINEX 3.04 | RINEX 3.04 | RINEX 3.04 |
| IMU | — | Analog Devices ADIS16507-2 | — |
| IMU sampling rate | — | 100 Hz | — |
| IMU data format | — | CSV | — |

- **GNSS observations:** Pseudorange, carrier phase, Doppler, and C/N0
- **Navigation data:** Broadcast ephemerides
- **Base station antenna coordinates (phase center):**
  - `steady_01`–`steady_03`: `35.891204879, 139.570044384, 47.6805` (deg, deg, m)
  - `steady_04`–`steady_05` and dynamic flights: `35.890559840, 139.565898510, 47.4126` (deg, deg, m)
- **Reference trajectories:** 10 Hz post-processed RTK using RTKLIB-EX 2.5.0 (100% fixed solutions), provided in RTKLIB solution format (`reference.pos`)
- **IMU measurements:** Acceleration (m/s²) and angular velocity (deg/s)
- **IMU coordinate frame:** X forward, Y left, Z up
- **GNSS antenna lever arm:** (0.03, -0.03, 0.12) m in the IMU frame

## ROS 2 Bags

All flights are available as ROS 2 bags in MCAP format, compatible with the open-source [gnss_ros_standardization](https://github.com/DaikiNiimi/gnss_ros_standardization) framework. The bags enable the development and evaluation of real-time GNSS positioning and GNSS/INS integration algorithms through data replay. Both bag timestamps and message header timestamps are expressed in GPS time (GPST).

## License
- MIT License, see [LICENSE](LICENSE) (the background imagery of the trajectory figures is not covered)

## Contributors
- [Daiki Niimi](https://github.com/DaikiNiimi) (Department of Applied Mechanics and Aerospace Engineering, Graduate School of Fundamental Science and Engineering, Waseda University): experimental design, data collection, data processing, and dataset curation and maintenance
- [Yusuke Suzuki](https://github.com/Y-Suzuki-1459) (Department of Applied Mechanics and Aerospace Engineering, School of Fundamental Science and Engineering, Waseda University): experimental design, data collection, and data processing
- [Taro Suzuki](https://github.com/taroz) (Department of Advanced Robotics, Faculty of Advanced Engineering, Chiba Institute of Technology): supervision and dataset review

## Maintainer
- Daiki Niimi (daiki.niimi@ruri.waseda.jp)
