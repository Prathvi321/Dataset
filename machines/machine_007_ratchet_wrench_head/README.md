# RW24 | Ratchet wrench head

Open `machines/machine_007_ratchet_wrench_head/RW24-Motion.glb` and play the eight-second clip. The witness arrow on the drive insert advances four teeth. For the internal motion, compare the working, climb, clear and seating images in `renders`. See `research/RW24-Research.pdf` for an illustrated part key, section diagrams, motion curves, worked calculations, verification and sources.

This is one original synthetic mechanical design with a 24-tooth wheel and a spring-biased sliding pawl. The stud is removable for opposite-face use. Only the installed orientation is animated. The assembly represents the wrench head and integral short lever. A mating socket, load fixture, thread helices, lubricant and detent insertion process are outside the CAD model.

## Mechanical interpretation

The lever drives counterclockwise viewed from +Z. A full cycle lasts 2 s and advances the wheel 15°. The return travels 15.8°, including the modelled 0.8° allowance. The phase intervals are start-inclusive and end-exclusive. The external load holds the output on return. Free backdrive, slip and impact are outside the prescribed trajectory. Maximum pawl lift is 2.71 mm. The spring contracts by local X scaling between moving and fixed seats. This is a visual approximation of changing pitch. Use the STEP reference volumes for mass properties.

The annotations describe nominal geometry and conditional engineering examples. The resistance, load application point, material grade, free lengths and active turn counts are assumptions. An average load over a rectangular face cannot establish root strength or wear life. Hypothetical fit ranges are given in `research/sensitivity.json`. The dataset provides no rated torque, certification or production specification.

## Read the data

- Start at `manifest.json`. The sole part index is `bom.csv`. Its part reference selects a folder under `parts_library`, containing one `model.step`, `iso.png` and `part_base.json`. Each model is a local centred solid. Feature coordinates refer to the functional reference frame at time zero. Bore and pocket sizes are nominal. Material keys link to `materials_library.json`.
- Each installed node uses the `instance_id` in `instances.jsonl`. The 23 mask IDs are distinct from the 13 part numbers. Use the translation in mm and identity rotation for zero-time assembly. The inspection view uses separated translations. The CAD origin is on the wheel axis at the tooth midplane. Z is up. The GLB root maps (x,y,z) to (x,z,−y)/1000 metres. The two pivot nodes carry the housing and output groups. Apply the complete hierarchy once.
- Match a PNG basename across `renders`, `masks`, `depth` and `cameras.json`. The 12 views are 1024 × 1024. Mask pixels are 8-bit instance IDs. Depth pixels are unsigned 16-bit values in 0.1 mm units. Zero means background. `hidden_mask_ids` gives intentionally removed parts. An object can also be absent because of cropping or occlusion. Individual 768 × 768 portraits use local cameras.
- The camera system is orthographic. Pixel centres start at (0.5, 0.5) at the upper left. Subtract the camera position and take dot products with right, negative up and negative towards-camera. Scale the first two coordinates by image width divided by frame width in mm, then add half the image dimensions. The third coordinate is forward depth. Preserve integer IDs during resampling.
- The 45 rows in `scenarios.csv` combine effort radius, force and cycle frequency. `physics.json` gives model constants and spring estimates. Mass uses geometric moments in mm⁵ and density in kg/m³. `research/equations.json` provides definitions and units. Source IDs link to `research/sources.json`. The geometry and motion are specific to RW24.
- Training edges link instances. Each sequence record lists newly introduced pieces. The final insertion moves the existing stud group. Failure examples describe hypotheses. Questions include evidence relative to this root and optional image paths. Avoid passing the answer, evidence or part references into the prompt. Keep the entire RW24 family together for tests of generalisation to unseen designs. Different images or loads are correlated samples of this mechanism.

## Python example

Run from the unpacked RW24 directory. The loader needs NumPy, SciPy and Pillow. It derives poses, visible boxes and surface samples so the archive needs no extra pose meshes or point clouds.

```python
import sys
sys.path.insert(0, "tools")
from load_training import load, poses, points, boxes
from kinematics import state

pose = state(1.2)
vertices_mm, triangles, classes, ids = load(time_s=1.2)
camera_poses = list(poses(camera="climb.png"))
visible = boxes("exploded_view.png")
cloud = points(1.2, n=2048, seed=24)
```

Triangles index vertices from zero. Classes and IDs label faces. Each pose contains mask ID, part reference, rotation, translation and scale. Apply scale before rotation, then add translation. Without a camera the target frame is CAD. A camera selects its saved time, layout and frame. `poses` includes hidden parts, while `load(camera=...)` excludes explicitly hidden parts. Boxes describe visible pixels in x, y, width, height order. The point sampler weights triangles by reference surface area within each instance. Hold the seed fixed across times for correspondence.

## Rebuild and verify

Tested with Python 3.12, NumPy 2.3.5, SciPy 1.17.0, Pillow 13.0.0, CadQuery 2.7.0, Blender 4.3.2 and the GEOS C library. Keep Python assertions enabled. Run only the relevant commands.

```sh
sha256sum -c SHA256SUMS
python3 tools/load_training.py
python3 tools/verify_geometry.py
python3 tools/physics.py
python3 tools/verify_sweep.py
python3 tools/verify_contact.py
blender -b --factory-startup --python-exit-code 1 --python tools/verify_animation.py
```

The exporter generates the assembled STEP or individual GLBs. Omit either flag as needed. Use a new destination. The last two scripts optionally produce the full clip trajectory and the first-cycle section check as CSV files.

```sh
python3 tools/export_cad.py ../derived --assembly --parts
python3 tools/verify_step.py ../derived/RW24-Assembly.step
python3 tools/export_glb.py ../derived/rebuilt.glb
python3 tools/physics.py ../derived/trajectory.csv
python3 tools/verify_sweep.py ../derived/section.csv
```

To replay segmentation and depth on Linux, compile the included rasteriser.

```sh
mkdir -p ../derived
g++ -O3 -shared -fPIC tools/vision/mask.cpp -o ../derived/mask.so
python3 tools/vision/labels.py ../derived/mask.so
```

For independent CAD construction, run `python3 ../RW24/tools/build_cad.py` from a new empty sibling folder. To render again, work on a disposable copy. Run `blender -b --factory-startup --python-exit-code 1 --python tools/vision/render.py -- scene`, then repeat with `parts` in place of `scene`. These commands overwrite images and camera records. The label tool verifies existing label PNGs and generates missing ones. Software versions can affect pixels and triangle layouts. Checksums describe only the files originally distributed.
