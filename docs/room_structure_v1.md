# Room structure v1 — T006 geometric baseline

`engine/scripts/extract_room_structure.py` consumes a reconstructed TSDF mesh and
its T004 manifest. Coordinates are right-handed Z-up, floor X/Y, in meters.
`contracts/room_structure.v1.json` is separate from the older X/Z layout contract.

```sh
python3 engine/scripts/extract_room_structure.py \
  --mesh-manifest outputs/T006/runs/41069043/tsdf/mesh_manifest.json \
  --roi-config outputs/T006/runs/41069043/roi_main_room_config.json \
  --output-dir outputs/my_geometry_run --scene-id 41069043
```

## Wall evidence

- `observed_intervals_xy` preserves disjoint projected support after all plane
  merging and selective snapping. `observed_length_m` sums these intervals.
- `observed_segment_xy` is the largest contiguous supported interval, or null.
  `extent_segment_xy`/`extent_length_m` describe the entire envelope, which can
  contain unobserved holes. Consumers must not treat that envelope as observed.
- A projected sample gap greater than `--max-wall-support-gap` (default 0.30 m)
  stays unknown; isolated groups of fewer than three points do not establish
  observed length. This tolerance accommodates sample spacing, not missing walls.
- Footprint segments distinguish `observed_wall`, `inferred_intersection` at
  corners, and `unknown_gap` both between and within walls. An internal unknown
  gap prevents CLOSED/COMPLETE, measured area/volume and a closed shell OBJ.

These intervals describe horizontal boundary support, not a complete observed
wall surface. Door/window recognition and per-pixel opening completeness remain
outside this baseline. Sparse/occluded observations may conservatively stay PARTIAL.

## Floor and ceiling evidence

Area, orientation and elevation alone do not establish a room boundary. A
qualifying horizontal patch must contact structural vertical patches in at least
two directions separated by 15 degrees. Contacts require 10 nearby points within
0.25 m of the fitted surface and 0.35 m in X/Y of the observed horizontal patch.
The wall must extend at least 0.5 m inward. Substantial wall observations beyond
the proposed boundary in two directions contradict a floor/ceiling hypothesis
(at least 20 points and 10% of each patch beyond 0.25 m).

Distances use the fitted plane, so a translated, rotated or slightly tilted scan
does not need an assumed absolute floor height. `boundary_context` records
candidate IDs, acceptance/rejection and thresholds; unused horizontal candidates
retain a rejection reason. Without enough context the surface is unknown. No
default floor or ceiling height is inserted, and height/volume require both.

`COMPLETE` means enough baseline planar evidence inside the selected ROI. It does
not establish construction accuracy, automatic multi-room segmentation, or device
recorder validation. A missing floor yields INSUFFICIENT_EVIDENCE in this baseline;
walls and their observed intervals are still exported as evidence.

## Verification

```sh
python3 engine/scripts/test_room_structure.py --output-dir outputs/my_geometry_tests
```

The suite checks a rotated/translated room with furniture, missing walls/ceiling,
internal wall gaps with snapping enabled/disabled, missing floor with a table,
cabinet tops, invalid input and removal of obsolete generated OBJ on an
insufficient rerun. T006 review/fix artifacts are kept in separate output folders.
