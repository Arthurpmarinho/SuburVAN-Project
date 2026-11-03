# Format 2: keyframe poses and clouds (B → C)

**Status: DRAFT.** Owner of the producer side: Axis B.

| Field | Decision | Status |
|---|---|---|
| Transform convention | 4×4 homogeneous matrix `T_world_scan` (maps points from the scan frame to the world frame), rotation block top-left, translation in the last column, metres | open |
| Origin | The first scan's vehicle frame is the world origin | open |
| Relative poses | Between every pair of consecutive scans, 10 Hz | open |
| Keyframe criterion | New keyframe when travelled distance or rotation since the last keyframe exceeds a threshold (values to be tuned) | open |
| Clouds | Filtered cloud of each keyframe, in its own scan frame | open |
| Timestamps | Same clock as Format 1 | open |
| File format | To be defined | open |
