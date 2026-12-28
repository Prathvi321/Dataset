# BV100 · Manual bench vise

This training sample contains 16 unique models and 23 installed pieces. The assembled vise has a 40 mm jaw opening. Its nominal jaw width is 100 mm and its height is 150 mm. Dimensions follow the supplied BV100 drawing, revision A. The complete machine and the exploded view share the same mesh data, part identities and orientations. Only their placements differ.

## Start here

- Open `machines/machine_001_bench_vise/assembly_full.glb` in a glTF viewer. All geometry and materials are embedded. Select a named mesh node to inspect one piece.
- Open `assembly_exploded.glb` in the same folder for an inspection layout that separates all 23 pieces. This is an illustration of the parts, not a disassembly path.
- Use `parts.jsonl` or `bom.csv` to find a particular part. These paths are relative to this dataset root. Each of the 16 folders under `parts_library` contains a centred `model.glb`, `model.step`, a 1024 × 1024 `iso.png` and `part_base.json`. Each image has its own camera in the local part frame.
- For solid modelling, use `assembly_full.step` or any of the 23 STEP files in `parts_in_place`. These STEP files retain the installed coordinates in millimetres. STEP preserves the CAD surfaces. GLBs are triangle meshes.

## Part identities and placement

The revised BV100 part numbers run from 01 through 16. For instance, `p06_serrated_jaw_plate` is one geometry. Its installed copies end in `_01` and `_02`. The fixed and moving plates face in opposite directions. Reusing a mesh reduces storage and keeps geometry identical across instances.

Each row of `instances.jsonl` in the machine directory refers to one installed piece. The row's `instance_id` matches its GLB node name. The field `part_ref` matches the shared library folder and GLB mesh name. The integer `part_number` gives the semantic label, while `mask_id` identifies one installed instance. The same mapping is in `machine_metadata.json`, alongside 33 part relationships, ideal motion limits and the screw travel equation. Paths inside a metadata file are relative to the file itself unless stated otherwise.

**Coordinates.** The stored vertices and instance translations use a right-handed, Z-up millimetre frame. The origin of a standalone part is the midpoint of its precise CAD bounding box. The assembly origin is on the underside of the base at the swivel axis. X points towards the handle. Y runs across the jaws. Rotate a local point by the instance quaternion (x, y, z, w), then add the instance translation to get assembly coordinates. For the exploded view, use the exploded translation.

A single root transform converts CAD coordinates into the standard glTF display frame. For a point in millimetres, the result is (x, z, −y) / 1000 in metres. A viewer that has already applied the root transform needs no further scaling. Training code can use the raw mesh arrays and child transforms in millimetres. Vertices are shared at sharp edges. The files omit vertex normals so readers can derive flat normals from the outward face winding.

## Images, masks and depth

The machine folder holds four assembled views and one exploded view. Each 1024 × 1024 transparent PNG in `renders` has two matching single-channel data images with the same filename.

- `masks` contains 8-bit integer instance IDs from 1 to 23. Zero is background. Convert each ID to a semantic label using the instance record. Resample masks with nearest-neighbour interpolation.
- `depth` contains unsigned 16-bit orthographic depth measured parallel to the camera's forward axis. Multiply by 0.1 to get mm. Zero is background. Read these files without converting to RGB or 8-bit data.
- `cameras.json` records orthographic scale, camera position, right/up axes, a vector toward the camera, visible pixel counts and silhouette intersection over union. Pixel (0, 0) is at the top left. A pixel centre is (column + 0.5, row + 0.5). The ground truth uses one nearest surface sample at the pixel centre. The colour images are antialiased, so a few boundary pixels can differ.

## Python example

Install NumPy and SciPy in your Python environment. From the unpacked BV100 folder, run the verification and pose tests with assertions turned on.

```sh
python tools/verify_geometry.py
python tools/load_training.py
```

For a training loop, add the included tools directory to the Python path.

```python
import sys
sys.path.insert(0, "tools")
from load_training import load
vertices_mm, faces, class_id, instance_id = load(gap_mm=25, swivel_degrees=15)
# labels index triangles, not vertices
moving_jaw_faces = faces[class_id == 11]
```

The loader also accepts `load(exploded=True)`. It constructs ideal rigid poses from the 40 mm reference, keeps the handle centred and holds the spring at its installed length. The GLB files are static. The loader is a geometric exercise, without contact dynamics or material simulation. For generalisation tests, keep all views, repeated pieces and poses of this single design in the same split.

## Provenance and checks

The assets derive from the original BV100 CAD solids built in this conversation. The main screw and nut use matching helical profiles. Their meshes sample the 4 mm lead directly, and the spring mesh follows its installed helical sweep. Other surfaces were tessellated from the solids. Small M6, M8 and M10 threads are nominal cylinders. Handle stops are integral. The split washer is shown compressed. Finish colours describe appearance only.

The reports in `validation` give the following checks.

- `step.json` records installed solid bounds and volumes after STEP import.
- `geometry.json` covers edge incidence, vertex fans, connectedness, winding, signed volume, duplicate or degenerate triangles, component dimensions and exact reuse of the indexed geometry in both GLB assemblies.
- `blender.json` records the Blender import and per-part triangle overlap test. Pairs sharing vertices were excluded. The checks concern individual parts. The assembled file intentionally retains distinct contacting surfaces.

The reported size error is the largest per-axis bounding-box dimension difference from the CAD solid. It does not bound local surface error. These are nominal educational models with no verified manufacturing fit, load rating or physical material properties. No third-party certification or commercial licence is granted by this dataset. `SHA256SUMS` lists the file checksums.
