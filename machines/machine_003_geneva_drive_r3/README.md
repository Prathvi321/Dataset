# Simple Geneva drive | GD04-R3

Play `machines/machine_003_geneva_drive/GD04-Motion.glb`. The crank turns four times in 12 seconds. Each pass indexes the wheel clockwise by 90°. Watch the small off-centre hole to track the wheel through the four similar silhouettes. The reference for dimensions is mid-index at 0° input. The clip starts at −90°, so the reference pose first occurs at 0.75 s.

Open `research/GD04-Research.pdf` for the component map, dimensioned section, motion curves, worked load case, fit assumptions and evidence boundaries. Page 12 examines the gap between the prescribed wheel angle and the interference limits. Page 13 compares seven slot counts. Only the four-slot row has corresponding CAD.

## Scope and provenance

This is a synthetic training dataset. Revision 3 retains the GD04-R2 mechanical design, part IDs, calibrated images and many of the earlier labels. It packages the CAD once per part and rebuilds the animation from those solids. It adds a clearance experiment, STEP checks on both sides of selected contact limits, analytical design comparisons and new question records. Keep **all GD04 revisions in the same split** and do not count them as independent designs. To test generalisation to other machines, hold out entire design families.

The equations assume constant positive input speed, tangential pin entry and ideal centreline tracking. Geometric clearance lets the real contact position differ from that trajectory. The load cases are calculations, the failure records are hypotheses and the sequence is a conceptual installation order. No measured strength, speed rating, fatigue life or failure probability is supplied. Threads are nominal envelopes. The mounting bed, lubrication, preload, impact and elastic deformation are outside the model.

## Join keys and coordinates

- `bom.csv` indexes classes 1–14. Join `part_ref` to each folder in `parts_library` and `material_ref` to `materials_library.json`. A folder holds one local STEP, one portrait and a record of dimensions, function, inspection and camera. Feature coordinates are relative to functional axes in the reference layout. STEP origins are at local bounding-box centres.
- In the machine folder, `instances.jsonl` connects 21 unique GLB node names to mask IDs and classes. The pin is class 6 and mask 7. The wheel is class 7 and mask 8. Use each mesh once per node. At zero input, add `translation_mm` without rotating. The separated picture uses `exploded_translation_mm` and identity rotations. View that layout only as an identification aid.
- Read `machine_metadata.json` for pivots, signs and assets. CAD is right handed, Z up in mm. The GLB root maps (x,y,z) to (x,z,−y)/1000 in metres. Apply the transform hierarchy once. The two animated pivot nodes carry the input and output groups. The kinematics solver preserves turn count. At entry and exit, velocity is zero and the second derivative is undefined.
- Match the same PNG basename in `renders`, `masks`, `depth` and `cameras.json`. Each view is orthographic. Integer mask values are instance IDs. Depth is forward camera distance, unsigned 16-bit, 0.1 mm per count. Both label images reserve zero for the background. Use nearest-neighbour sampling for discrete labels.
- Pixel centres begin at (0.5, 0.5) in the top left. Subtract camera position from a point in mm. Project onto right, negative up and negative towards-camera for X, Y, Z. Scale X and Y by image width divided by frame width in mm, then add half the image dimensions. The camera axes are right, down and forward. Portrait cameras use local part coordinates.
- In `training`, relationship edges and assembly operations use instance IDs. Questions and failure hypotheses link to part classes. Question evidence paths start at the dataset root. Source IDs link to `research/sources.json`. Supply questions and optional images to a model and hold back answer, evidence and part references during evaluation.
- `physics.json` and `scenarios.csv` describe the assumptions and 45 computed cases. Input speed in the CSV is in revolutions per second. C23 is a 30 rpm example. The animation runs at 20 rpm. `research/equations.json` gives variable definitions and units. Volume moments in `validation/solid_properties.json` are geometric quantities in mm⁵ before density conversion.

## Python example

Run from this directory. The loader uses Python 3, NumPy, SciPy and Pillow. Each face indexes vertices from zero and has a class and an instance label. Poses give instance ID, part reference, rotation matrix and translation in mm for column vectors. A camera selects its saved input angle and layout. Pixel boxes are visible x, y, width, height.

```python
import sys
sys.path.insert(0, "tools")
from load_training import load, poses, points, boxes
from physics import instant, props

vertices, faces, classes, ids = load(driver_angle_deg=20)
view_poses = list(poses(camera="phase_+020.png"))
visible = boxes("exploded_view.png")
cloud = points(20, n=2048, seed=4)
load_case = instant(20, 30, 0.2, props()["J_output_kg_m2"] + 0.0005)
```

For corresponding surface points, hold the seed and point count fixed across angles. Sampling is balanced per instance and weighted by triangle area within each part. Hidden surfaces are included. The optional exports below avoid stored phase meshes, repeated CAD instances, pose tables and clouds.

## Reproduce and verify

Tested with Python 3.12, NumPy 2.3.5, SciPy 1.17.0 and Pillow 13.0.0. Use an interpreter with assertions enabled. CAD operations use CadQuery 2.7.0, the sweep uses the GEOS C library and the animation test uses Blender 4.3.2. Use new output paths. Run only the commands needed for your task.

```sh
sha256sum -c SHA256SUMS
python3 tools/load_training.py
python3 tools/verify_geometry.py
python3 tools/compare_slots.py
python3 tools/physics.py
blender -b --factory-startup --python-exit-code 1 --python tools/verify_animation.py
```

Generate the optional assembled STEP and local GLBs, or omit either export flag. Rebuild the motion GLB, export a continuous angle table and replay the clearance tests as needed.

```sh
python3 tools/export_cad.py ../derived --assembly --parts
python3 tools/verify_step.py ../derived/GD04-Assembly.step
python3 tools/export_glb.py ../derived/rebuilt.glb
python3 tools/physics.py ../derived/trajectory.csv
python3 tools/verify_sweep.py ../derived/gaps.csv
python3 tools/verify_limits.py
```

To verify every mask and depth sample on Linux, run the following commands.

```sh
mkdir -p ../derived
g++ -O3 -shared -fPIC tools/vision/mask.cpp -o ../derived/mask.so
python3 tools/vision/labels.py ../derived/mask.so
```

For fresh solid construction, run `python3 ../GD04-R3/tools/build_cad.py` inside an empty sibling directory. For new renders, use a disposable copy and run `blender -b --factory-startup --python-exit-code 1 --python tools/vision/render.py -- scene` and then repeat with `parts` in place of `scene`. Rendering replaces images and camera records. To generate matching labels in a copy, point the label script at the compiled library with the masks and depth directories absent. Existing PNG labels are checked. Kernel and renderer versions may change numerical results. Checksums apply to the distributed files.
