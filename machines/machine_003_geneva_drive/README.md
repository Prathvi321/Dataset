# GD04-R2 · Four-slot external Geneva drive

**Machine 003 · synthetic mechanical dataset · version 2.0 · 28 December 2026**

This is one revised mechanical design based on the supplied GD04 example. It contains 14 distinct part models and 21 installed pieces. The input makes four positive turns while the output makes one negative turn with four dwells. Begin with the illustrated 12-page guide in `research/GD04-Research.pdf`. Read `manifest.json` for the entry points and provenance.

## Inspect the machine

The machine directory is `machines/machine_003_geneva_drive/`. The GLBs are self-contained.

| File or directory | Purpose |
|---|---|
| `assembly_full.step` | Full CAD assembly with 21 solid components at mid-index. |
| `assembly_full.glb` | Complete labelled mesh at 0° input. Each mesh node represents an installed piece. |
| `assembly_exploded.glb` | Separated inspection pose. Only the translations change. |
| `GD04-Motion.glb` | Play this clip in an animation-capable viewer. Four indexes in 12 seconds at 20 rpm. Start angle −90° and end angle 1,350°. |
| `phase_*.glb` | Six additional input poses at −45°, −20°, +20°, +45°, +90° and +180°. |
| `parts_in_place/` | One STEP export per installed piece in the assembled reference frame. |
| `machine_metadata.json` | Component graph, 36 relationships, machine frame, kinematics and assets. |
| `instances.jsonl` | Installed IDs, semantic IDs, material references, motion groups, pivots and transforms. |

At the dataset root, `parts.jsonl` and `bom.csv` index every distinct part. The 14 subdirectories of `parts_library` each have a local `model.step`, `model.glb`, `iso.png` and `part_base.json`. These last records include nominal dimensions, purpose, inspection considerations, mesh statistics and local cameras. STEP preserves CAD geometry. GLBs store tessellated surfaces. An exploded layout is an identification aid and does not define disassembly paths.

### Coordinate conventions

The CAD basis is right handed, in mm with Z up. The origin is the input axis at the underside of the main plate, excluding the four feet. The output shaft is at (40√2, 0, 0) mm. View from +Z for counterclockwise positive angles. The reference pin centre lies at (40, 0) mm. Input 0° is mid-index. Entry and exit lie at −45° and +45° respectively, repeated every 360°. The output angle is continuous and decreases by 90° per input revolution. The small blind hole in the wheel distinguishes otherwise similar orientations.

A local part is centred at its CAD bounding-box midpoint. For column vectors, apply the quaternion rotation in (x, y, z, w) order, then add the translation. The root of each GLB converts (x, y, z) mm to (x, z, −y) / 1,000 metres for standard glTF display. Do not apply this mapping twice. Mesh vertices are shared at edges. Triangle winding defines outward normals. In the motion GLB, two extra pivot nodes carry the input and output rotations. Read hierarchy transforms before comparing a mesh with a world-space position.

Class numbers `part_number` run from 1 to 14. The `part_ref` matches the shared part folder and mesh name. Each `instance_id` matches the installed node name. Instance labels `mask_id` run from 1 to 21. In particular, the pin is class 6, instance 7 and the wheel is class 7, instance 8. Use `GD04-R2` with these local IDs when combining machines. Paths in root indexes and training records are relative to this dataset directory. The machine and part descriptors resolve paths within their own directories.

## Training data

| File under training/ | Records | Use |
|---|---:|---|
| `questions.jsonl` | 67 | Evidence-linked questions and answers including 22 with images. Keep answers and evidence separate from prompts during evaluation. |
| `part_retrieval.jsonl` | 14 | Descriptions, nominal dimensions and matched STEP, mesh and image targets. Some features require the generator or CAD target for full detail. |
| `relationships.jsonl` | 36 | Functional, mechanical and clearance edges using installed IDs. Edges do not necessarily indicate contact. |
| `assembly_sequence.jsonl` | 8 | Conceptual CAD assembly stages with checks. |
| `failure_hypotheses.jsonl` | 8 | Alternative explanations and evidence to seek for each symptom. No physical faults were measured. |
| `pose_targets.jsonl` | 252 | One model-to-world and model-to-camera transform for each part in each machine image, including hidden instances. |
| `visibility.jsonl` | 252 | Visible or occluded state, projected pixel area and visible box. |
| `coco_instances.json` | 180 | Visible objects in 12 images. Uncompressed COCO RLE is column-major, starting with a background run. Boxes use [left, top, width, height] in pixels. |
| `surface_pairs.npz` | 86,016 | Matched 3D surface points from the assembled and exploded layouts. |

### Rendering and depth

The twelve assembly images comprise five assembled reference views, an exploded view and six top-view motion poses. The machine directory provides `renders/`, `masks/` and `depth/` with matching 1024 × 1024 PNGs. There are also 14 independent part portraits. Use the machine's `cameras.json` for projection, pose, visibility, image paths and scene files. Image IDs in the training tables follow the one-based order in that camera list.

- Masks contain 8-bit instance IDs with background 0. Preserve integer values and use nearest-neighbour resampling.
- Depth is unsigned 16-bit orthographic distance along the forward axis. One count is 0.1 mm. Zero denotes background. Avoid converting these PNGs to 8-bit images.
- In the camera frame X points right, Y down, Z forward. With pixel centre (u, v) = (column + 0.5, row + 0.5), set s = frame_width_mm / width_px. A foreground sample in camera mm is ((u − width_px/2)s, (v − height_px/2)s, 0.1 × depth). For world coordinates, use the camera position plus camera X times camera_right, minus camera Y times camera_up, minus camera Z times towards_camera.
- Pixel labels sample the nearest surface at the centre. Antialiased colour silhouettes can differ at the boundary. Missing pixels in an image can indicate occlusion. The geometry remains installed.

### Python example

Use Python 3 with NumPy and SciPy, with the unpacked GD04-R2 directory as working directory.

```python
import json
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, "tools")
from load_training import load, wheel_angle_rad

v_mm, faces, semantic, instance = load(driver_angle_deg=22.5)
wheel_faces = faces[semantic == 7]
assert np.isclose(wheel_angle_rad(360), -np.pi / 2)
with np.load("training/surface_pairs.npz", allow_pickle=False) as cloud:
    pin_xyz = cloud["xyz_mm"][cloud["mask_id"] == 7]
questions = [json.loads(row) for row in Path("training/questions.jsonl").read_text(encoding="utf-8").splitlines()]
print(len(questions), wheel_faces.shape, pin_xyz.shape)
```

Both mesh labels index triangles. `load(exploded=True)` returns the static separated layout. In the NPZ, `xyz_mm` and `xyz_exploded_mm` are paired by row. The fields `normal`, `part_number`, `mask_id`, `face_index` and `barycentric` describe the reference surface. A zero-based face index and its weights let you recover the same point in a new pose returned by the loader. Points are sampled by triangle area within each piece, with 4,096 points per instance. This balances instance sizes and includes normally hidden surfaces.

## Engineering evidence

The quantitative reference data are in the machine directory.

- `physics.json` summarises the model and case C23. `mass_properties.csv` uses STEP volume moments with the candidate densities in `materials_library.json`. Results depend on grade assumptions and simplified hardware geometry.
- `trajectories.csv` contains 2,881 time samples at 240 Hz. The indexing law is ideal. In a straight slot the second derivative has different one-sided limits at switching. Blank acceleration fields indicate that discontinuity. The GLB uses quaternion interpolation between samples.
- `scenarios.csv` contains 45 hypothetical combinations of constant input speed, resisting torque and added inertia. The formulas use SI quantities. Peak samples use 1,800 angular midpoints per active stroke. Negative input torque denotes ideal braking. C23 at 30 rpm is independent of the 20 rpm animation.
- `research/equations.json` contains 19 LaTeX relations. `research/sensitivity.json` shows four examples of uncertainty arithmetic with illustrative dimensional bounds. `research/sources.json` identifies 14 references and the scope of each. No third-party CAD or reference PDFs are bundled.

### Reproduce the checks

Keep Python assertions enabled. The tested environment used Python 3.12, NumPy 2.3.5, SciPy 1.17.0, CadQuery 2.7.0, Blender 4.3.2, Pillow and the GEOS C library 3.13.1 on Linux. Only the STEP and CAD generation tools need CadQuery. The physics script uses the Python standard library. The label check requires Pillow. The section sweep requires libgeos_c.

```sh
python tools/verify_step.py
python tools/verify_geometry.py
python tools/verify_sweep.py
python tools/physics.py
python tools/verify_labels.py
python tools/surfaces.py
blender -b --factory-startup --python-exit-code 1 --python tools/verify_animation.py
sha256sum -c SHA256SUMS
```

`validation/` records imported solid properties, reference intersections, indexed mesh checks, nonadjacent triangle tests, Blender animation tests and the 1,441-pose section sweep. The STEP checker compares valid solid counts, bounding boxes, centres and volumes. The mesh dimension metric compares bounding extents, not local surface error. The sweep samples selected horizontal sections at Z = 16, 30 and 42.4 mm and selected body pairs. It cannot certify every 3D contact or assess deflection under load.

To regenerate the CAD and GLBs in **a fresh working directory**, run the following commands with the absolute tools path from the unpacked dataset.

```sh
python /path/to/GD04-R2/tools/build_cad.py
python /path/to/GD04-R2/tools/export_glb.py GD04-R2 glb-output
```

The builder writes STEP files and placements. The exporter writes all 23 GLBs in the requested output tree. Both describe this particular design. Related dimensions must be reconsidered together for other slot counts or throws.

The optional vision scripts work on **a separate unpacked copy**, launched from the directory containing that copy. They write renders, cameras, masks and COCO records. Run them on the supplied geometry, with Blender, Python and a C++17 compiler. The 14 per-part camera records are also written to work/cam_parts.json. Rendering can vary by platform. If geometry changes, the original poses, metadata, research calculations and checksums require new verification.

```sh
mkdir -p work
for mode in full exp phases parts
do
  blender -b --factory-startup --python-exit-code 1 --python GD04-R2/tools/vision/render.py -- "$mode"
done
g++ -O3 -std=c++17 -fPIC -shared GD04-R2/tools/vision/mask.cpp -o work/mask.so
python GD04-R2/tools/vision/labels.py
python GD04-R2/tools/vision/coco.py
```

## Use and limitations

All assets derive from this revised synthetic CAD example. The prior GD04 archive supplied the concept and starting dimensions. The new design has relocated mounting feet, a revised sector, a 34 mm handle throw, new shaft couplings, spacing and retention hardware. The original uploaded files are unchanged. The mechanical label graph represents intended relationships. The analytic trajectory centres clearance, ignores backlash take-up and assumes co-rotation of clamped pieces. Threads use nominal cylinders. The mounting bed, external load hardware, production drawings and qualification tests are outside the dataset. Friction, impact, strength and fatigue life have no measured labels. No operating limit, commercial licence or certification is granted here.

Keep all GD04 revisions and all repeated views together when measuring generalisation to new machines. The repeated labels and simulated speeds provide related tasks for a single design. This dataset has no independent validation set of physical devices.
