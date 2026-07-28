# Navigation

FieldMarker rover module **04 Lokalisierung**: UWB (PulsON P440, Time
Domain/Humatics RCM ranging modules) ranging and position estimation.
ROS2 Jazzy.

**Mapping itself now uses standard ROS SLAM** (RTAB-Map, RGBD, launched from
[Quality-Vision-and-Marking-System](https://github.com/FieldMarkerSVBFHAC/Quality-Vision-and-Marking-System)'s
`rtabmap_slam.launch.py`) rather than the hand-rolled point-cloud
accumulation this package started with - RTAB-Map estimates the camera's
own motion via visual odometry and does loop closure, which a custom
fusion node would have had to reinvent. UWB's role is now: (a) an
independent position estimate for cross-checking/future fusion, and (b) a
way to place the 2 known anchors onto the SLAM map (see
`record_anchor_position.py` below) - not the primary localization signal.

Part of [FieldMarkerSVBFHAC](https://github.com/FieldMarkerSVBFHAC).

## Final vision

Reliable autonomous positioning (SLAM as primary, UWB for anchor placement
and future cross-checking) feeding a path-follower that
[Geometrie-Control-Software](https://github.com/FieldMarkerSVBFHAC/Geometrie-Control-Software)'s
drawn/recorded field paths can be sent to - "drive this path" doesn't exist
here yet (today this package only does live SLAM + anchor recording, no
path following), see TODO. That's also the entry point the planned "leave
your rest area and mark this field" command would call into.

## What's here

```
navigation/
  uwb_rcm.py                RCM protocol client (framing + GET_CONFIG verified live on hardware)
  uwb_ranging_node.py        Cycles range requests to each anchor, publishes uwb/range/<id>
  trilateration.py           2-anchor bilateration (with side-ambiguity resolution) + 3-anchor trilateration
  trilateration_node.py      uwb/range/* -> rover_pose (PoseStamped). tf broadcast OFF by
                             default now - RTAB-Map owns map->base_link, see below.
  record_anchor_position.py  One-shot tool: stand the rover at an anchor, record SLAM's
                             current position estimate as that anchor's map coordinate.
  map_fusion_node.py         Superseded by RTAB-Map for the primary map - kept for
                             reference/future use (e.g. fusing UWB as an extra SLAM
                             constraint), not part of the default pipeline anymore.
config/uwb_anchors.yaml     anchor node IDs + positions - PLACEHOLDERS, fill in before use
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
against a second real anchor.

## How to place the 2 UWB anchors on the map

1. Bring up the camera + SLAM (`quality_vision`'s
   `realsense_pointcloud.launch.py` then `rtabmap_slam.launch.py`) and
   drive the rover around a bit so RTAB-Map has localized.
2. Physically position the rover exactly at anchor 1's location, then run:
   `ros2 run navigation record_anchor_position --anchor-id <its node ID>`
3. Repeat at anchor 2.
4. Copy the printed/recorded x/y values into `config/uwb_anchors.yaml`'s
   `anchor_x` / `anchor_y` (matching order with `anchor_node_ids`).

## Known gap: no heading from UWB alone

2 fixed anchors + 1 mobile tag gives *position* (with a side-ambiguity
resolved by `prefer_positive_side` - get it wrong and every position
mirrors across the anchor baseline; a 3rd anchor would remove the
ambiguity entirely, per your instruction this is deferred for now). It's
not enough for *heading* on its own - not an issue for the current
RTAB-Map-based mapping (which gets its own pose from visual odometry
instead), but relevant if UWB position is ever fused in as an additional
SLAM constraint later.

## TODO

- [ ] Verify `range_to()` against a second real anchor - transcribed from
      the vendor header, same byte-order assumption that worked for
      `GET_CONFIG`, but untested.
- [ ] Record both UWB anchors' positions on the SLAM map (see steps above) -
      `config/uwb_anchors.yaml` still has placeholders.
- [ ] Build the actual "drive this path" entry point - needed by
      [Geometrie-Control-Software](https://github.com/FieldMarkerSVBFHAC/Geometrie-Control-Software)'s
      planned flow and doesn't exist anywhere yet.
- [ ] Heading-from-UWB-alone gap (see above) - only matters once/if UWB
      position gets fused into SLAM as an extra constraint; not blocking
      today's RTAB-Map-only pipeline.
- [ ] `prefer_positive_side` needs verifying against a known rover position
      before trusting UWB position for anything - wrong setting mirrors
      every reported position across the anchor baseline.

## License

PolyForm Noncommercial 1.0.0 — see `LICENSE`.
