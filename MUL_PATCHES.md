# Patches on top of YDLIDAR/ydlidar_ros2_driver `master`

| Patch | Reason | Upstreamable |
|---|---|---|
| `~/is_timeout` topic, sent twice per second | Status for monitoring | yes |
| `backward_ros` dependency | Stack traces of crashes | no |
| `range_offset` parameter | Calibration | yes |
| Scan recovery (`scan_health.hpp`) | Robustness | yes |
| `ydlidar_sdk` 1.2.19 or newer required | Robustness | yes |
