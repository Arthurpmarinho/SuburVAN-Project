# Interfaces between axes

Each format is a **contract**. As long as a format does not change, every axis can rewrite
anything inside its own folder without breaking the others.

| Format | From → To | What flows | What must be frozen |
|---|---|---|---|
| [Format 1](format_1_fused_cloud.md) | A → B | Fused point cloud, 10 Hz | Vehicle frame, units, timestamp field, file format |
| [Format 2](format_2_keyframe_poses.md) | B → C | Keyframe poses and their clouds | Transform convention, origin frame, keyframe criterion |
| [Format 3](format_3_map_descriptors.md) | C → D | Map and descriptor database | Map format, grid resolution, Scan Context format |

The right-hand column is the one people forget. "We exchange poses" is not enough: two people can
write a transformation matrix with different conventions and both be right. **Write the convention down.**

Status of each field: **DRAFT** until the four axes agree in week zero, then **FROZEN**.
To change a frozen field, open a pull request that edits the format file and tag every axis owner.
