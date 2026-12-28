# EGP20 · External gear pump

**Machine 002 · design EGP20-A · dataset 1.0**

One original synthetic pump with 12 distinct part models, 23 installed pieces and 50 mechanical relationships. Start with the illustrated nine-page `research/EGP20-Research.pdf`. It explains the flow path, gear geometry, two displacement approximations and the limits of the evidence. This is an educational CAD and AI training example. No physical pump was built or tested.

## Open the model

The machine directory is `machines/machine_002_external_gear_pump/`. Each GLB embeds all of its assets.

| File in the machine directory | Use |
|---|---|
| `assembly_full.step` | Inspect the complete 23-solid boundary representation in CAD. |
| `assembly_full.glb` | View the closed pump with all 23 pieces. The housing hides the mesh. |
| `assembly_exploded.glb` | Inspect all components in a separated layout. These translations are for identification, without disassembly sequencing. |
| `assembly_open.glb` | View the rotors with the front hardware removed. Eleven pieces remain, including hidden parts. |
| `gear_motion.glb` | Play the open assembly in an animation-capable glTF viewer. The drive makes one turn in four seconds. |
| `parts_in_place/` | Import any of 23 STEP solids in their installed coordinates. |

Find each part using `bom.csv` or `parts.jsonl`. Each type under `parts_library/` has a centred `model.step`, `model.glb`, a 1024 × 1024 `iso.png` and `part_base.json` with nominal dimensions, candidate material, function, mesh statistics and local camera. STEP preserves CAD surfaces. GLBs use tessellated geometry.

## Coordinates and supervision

The CAD origin lies halfway between the two shaft axes on the gear mid-plane. Axes are right handed. The drive axis passes through (−20, 0, 0) mm, the idler axis through (20, 0, 0) mm. Both are parallel to Z. Viewing from +Z toward the origin places the keyed input on the left and the +Y inlet above it. The positive drive direction is counterclockwise in that view. The outlet is on −Y.

- `machine_metadata.json` holds the full machine record. Its interactions link installed pieces by name. Some edges describe a clearance, constraint or intended function. Graph adjacency alone does not imply physical contact.
- `instances.jsonl` has one row per piece. `instance_id` matches the node name, `part_ref` the mesh and library folder, `part_number` the semantic class (1–12) and `mask_id` the installed instance (1–23). `placements.json` contains the base transforms from CAD.
- The origin of each individual model is the midpoint of its CAD bounding box. Rotate local coordinates by `rotation_xyzw`, then add `translation_mm` or `exploded_translation_mm`. The reference 9° idler offset is already in its geometry. The animated key is a child of the drive. Use global transforms when reading that file.
- Raw GLB vertices are in the CAD frame. One root maps (x, y, z) in mm to (x, z, −y) / 1000 in glTF metres. Apply that mapping only once. Triangle winding gives the outward normal. The mesh shares edge vertices and omits explicit normals.
- The full pump spans 154 × 96 × 85.04 mm. The animated pair has one independent rotation, with the idler increment equal to the negative drive increment. This prescribed animation keeps backlash centred and does not simulate tooth forces.

## Training inputs and targets

All paths in the root indexes, training records and COCO image filenames are relative to this EGP20 directory. Asset paths in machine and part descriptors are relative to their containing directory. Read JSON and JSONL as UTF-8. The numeric IDs are local to EGP20. Keep the family ID with them when combining machines.

| Training file | Contents |
|---|---|
| `training/questions.jsonl` | 46 prompts and answers, including 10 image questions. Each has an evidence type, file references, relevant classes and optional source IDs or PDF page. |
| `training/failure_hypotheses.jsonl` | Seven possible mechanisms, alternative explanations and observations that could distinguish them. These are hypotheses without recorded failures. |
| `training/coco_instances.json` | Seven images and 79 visible instance annotations. Boxes use [left, top, width, height] in pixels. Masks use uncompressed COCO run lengths in column-major order, starting with background. |
| `training/visibility.jsonl` | All 161 view and instance combinations with state visible, occluded or removed. A zero-area item has a null box. |
| `training/surface_pairs.npz` | 94,208 corresponding points with assembled and exploded coordinates, outward triangle normals, class and instance labels, zero-based triangle index and barycentric weights. |

Each piece contributes 4,096 points drawn in proportion to triangle area within the piece. Sampling includes interior and mating surfaces. The distribution upweights small parts compared with sampling by whole-machine area. A row in `xyz_mm` and the matching row in `xyz_exploded_mm` represent the same surface location. Exploded poses change only translation. The face index refers to the output of `motion.load(view="full")` at the reference angle.

### Images, masks and depth

There are four full views, two open views and one exploded view in the machine directory. Each 1024 × 1024 RGBA render in `renders/` has a matched grayscale PNG in `masks/` and `depth/`. Use the values directly. PNG viewers can make the low integer labels appear black.

- The 8-bit masks encode `mask_id`. Background is 0. Use nearest-neighbour interpolation for labels.
- The unsigned 16-bit depth value multiplied by 0.1 gives millimetres from the camera plane along its forward direction. Background is 0. Preserve 16-bit precision.
- `cameras.json` gives orthographic scale and basis vectors in the CAD frame, source scenes, image paths, per-instance visible pixel counts and silhouette overlap. Pixel centres are (column + 0.5, row + 0.5) from the upper left. The label rasterizer samples the closest surface at each pixel centre. Antialiasing on the colour image can produce slight boundary differences.
- For pixel centre (u, v), set s = frame_width_mm / width_px. The 3D point equals camera_position_mm + (u − width_px/2) × s × camera_right + (height_px/2 − v) × s × camera_up − depth_mm × towards_camera.

## Try the data

From this directory, run Python with NumPy and SciPy installed. The labels returned by the mesh loader index triangles.

```python
import json
import sys
import numpy as np
from pathlib import Path
sys.path.insert(0, "tools")
from motion import load

vertices_mm, faces, classes, instances = load(angle_rad=0.25, view="open")
drive_faces = faces[classes == 4]
with np.load("training/surface_pairs.npz", allow_pickle=False) as points:
    key_points_mm = points["xyz_mm"][points["mask_id"] == 23]
questions = [json.loads(x) for x in Path("training/questions.jsonl").read_text(encoding="utf-8").splitlines()]
print(drive_faces.shape, key_points_mm.shape, questions[0]["question"])
```

Use `view="full"` for the closed assembly or `view="exploded"` with zero angle for the inspection layout. To train a visual model, supply the question and image as input. Keep answers, mask references and supporting evidence separate unless retrieval is part of the task. Keep EGP20 together in any evaluation of generalisation to unseen machines. A held-out view tests viewpoint transfer within a known design. This package supplies one family and no independent test split.

## Evidence and engineering limits

- `research/sources.json` indexes 12 external publications, their URLs and the subject each supports. The PDF uses the same S01–S12 IDs. Published engineering references provide background. The CAD dimensions, colours, assumed efficiencies and numerical cases were chosen for this example. No third-party geometry or source PDFs are included.
- `research/equations.json` supplies symbols, SI values and LaTeX for 14 relations. `physics.json` in the machine directory contains the inputs and reference outputs. `synthetic_scenarios.csv` has 27 formula-generated cases C01–C27. Shaft speed is in revolutions per second. Pressure rise is in Pa. Displacement and flow use cubic metres per revolution and cubic metres per second.
- The primary displacement estimate assumes symmetric engagement with coefficient k = 1. The second estimate uses a gear annulus. Neither resolves actual port timing or leakage. The efficiencies are independent inputs. No speed or pressure in the examples is an operating recommendation.
- `materials_library.json` links six candidate material families to reasons and trade-offs. The finish colours are visual labels. There are no certified grades, friction coefficients, physical tests, pressure ratings, CFD or structural analyses.
- The geometry uses integral shafts, spline approximations of involutes, rounded root transitions, nominal M6 cylinders, installed seal envelopes, fixed wear plates and schematic communication windows. Threads, seal squeeze, detailed lip construction, running deformation and tolerances require separate engineering. The drive hub, motor and hydraulic circuit are outside the assembly.

## Reproduction and checks

The checks used Python 3.12, NumPy 2.3.5, SciPy 1.17.0, CadQuery 2.7.0 and Blender 4.3.2. Run with Python assertions enabled. The physics check uses only the standard library. Geometry, motion and sampling use NumPy and SciPy.

```sh
python tools/physics.py
python tools/verify_geometry.py
python tools/motion.py
python tools/surfaces.py
```

To generate a fresh set of GLBs from the included STEP parts and placements, install CadQuery 2.7 and run `python tools/export_glb.py . ../EGP20-export` here. Use a new destination. To rebuild the CAD first, run `build_cad.py` from an empty working directory. It writes an EGP20 subdirectory with STEP and placement files. Pass that directory to the exporter. Rebuilding CAD or GLBs alone does not regenerate annotations, renders or external evidence.

- `validation/step.json` records imported CAD bounds and volumes. `validation/geometry.json` reports geometry consistency, watertightness, edge and vertex checks, mesh versus solid volume and axis sizes. A bounding-box discrepancy cannot bound local profile error.
- `validation/interference.json` reports the 253 pairs screened at the reference pose. 64 surviving pairs were evaluated as solid intersections. No common volume exceeded 0.00001 mm³.
- `validation/gear_sweep.csv` records mid-plane separation at 721 positions spaced by half a degree. A finite sweep does not establish continuous or loaded contact.
- `validation/blender.json` reports assembly import and nonadjacent triangle overlap checks. `validation/animation.json` records the 97 sampled animation poses.
- `SHA256SUMS` covers all other delivered files. On a system with sha256sum, run `sha256sum -c SHA256SUMS` in this directory to verify file integrity.
