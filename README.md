# Navigation

FieldMarker rover module **04 Lokalisierung** + map building: UWB
(PulsON P440, Time Domain/Humatics RCM ranging modules) trilateration for
rover position, fused with the camera's point cloud (published by
[Quality-Vision-and-Marking-System](https://github.com/FieldMarkerSVBFHAC/Quality-Vision-and-Marking-System))
into a map. ROS2 Jazzy.

Part of [FieldMarkerSVBFHAC](https://github.com/FieldMarkerSVBFHAC).

## What's here

```
navigation/
  uwb_rcm.py              RCM protocol client (framing + GET_CONFIG verified live on hardware)
  uwb_ranging_node.py      Cycles range requests to each anchor, publishes uwb/range/<id>
  trilateration.py         2-anchor bilateration (with side-ambiguity resolution) + 3-anchor trilateration
  trilateration_node.py    uwb/range/* -> rover_pose (PoseStamped) + map->base_link tf
  map_fusion_node.py       camera point cloud + tf -> accumulated map_points (PointCloud2)
config/uwb_anchors.yaml   anchor node IDs + positions - PLACEHOLDERS, fill in before use
launch/navigation.launch.py
```

## What's actually verified vs. still scaffolded

**Verified live on hardware (2026-07-09):** the RCM serial wire protocol
(0xA5 0xA5 sync, big-endian length, big-endian payload fields, CRC16).
A `GET_CONFIG_REQUEST` round-trip correctly decoded this rover's own UWB
module's node ID (106) straight out of the response payload.

**Not yet verified:** `range_to()` (the actual ranging request/response) -
transcribed from the vendor's official header with the same byte-order
assumption that worked for GET_CONFIG, very likely correct, but untested
against a second real anchor. The map fusion node is written to standard
ROS2 APIs (tf2, tf2_sensor_msgs, sensor_msgs_py) but hasn't been run at all -
ROS2/realsense-ros aren't installed on the NUC yet.

## Known architecture gap: no heading

Your field has 2 fixed anchors + 1 mobile tag on the rover. That's enough
for *position* (with a side-ambiguity resolved by `prefer_positive_side` in
`config/uwb_anchors.yaml` - get it wrong and every position mirrors across
the anchor baseline; add a 3rd anchor to remove the ambiguity entirely).
It is **not** enough for *heading* - there's no way to know which way the
rover is facing from 3 static ranging nodes alone. `trilateration_node`
currently publishes identity orientation. This means the point cloud the
camera contributes to the map will land in the right place but the wrong
rotation, until a heading source is added (IMU, a second UWB tag spaced
apart on the rover, or integrating wheel odometry from `motormove`).
Treat the resulting map as positionally right, rotationally unreliable,
until that's addressed.

## Setup still needed

1. Find the 2 anchors' node IDs and physical positions, fill them into
   `config/uwb_anchors.yaml` (see the comments there).
2. Verify `prefer_positive_side` against a known rover position - if
   everything comes out mirrored, flip it.
3. Add a static transform (`tf2_ros static_transform_publisher` or a URDF)
   for the camera's physical offset from `base_link` - `map_fusion_node`
   needs a `map -> <camera frame>` path to exist in tf, which right now
   only has `map -> base_link` from `trilateration_node`.
4. Confirm `map_fusion_node`'s `input_cloud_topic` matches whatever
   `quality_vision`'s RealSense launch actually publishes (default assumes
   the realsense-ros default topic name).

## License

PolyForm Noncommercial 1.0.0 — see `LICENSE`.
