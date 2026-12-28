# HD48 | Manual hand drill

Open `machines/machine_006_hand_drill/HD48-Motion.glb` and play the animation. For the numbered component map, open page 2 of `research/HD48-Research.pdf`. Pages 3–7 give the geometry, equations, assumptions and inspection points. The last two pages describe validation and the sources.

HD48 is one original synthetic design for assembly reasoning, 3D segmentation, pose recovery and engineering calculations. Keep the entire design in the same data split. Grouping by image, angle or question would leak the same parts into evaluation. The supplied geometry and calculations do not establish load ratings, manufacturing fits, cutting performance or continuous contact.

## Data relationships

- Read `bom.csv` for design IDs and quantities. Join its material keys to `materials_library.json` and source IDs to `research/sources.json`. Each `parts_library/<part_ref>/` holds one centred STEP solid, one transparent portrait and one JSON record with dimensions, functional role, inspection note and local camera.
- In the machine directory, join GLB node names to `instance_id` in `instances.jsonl`. The two bushes share a STEP and mesh. Treat part numbers as classes and mask IDs as instances. For example, masks 13 and 14 both refer to class 13. Use `machine_metadata.json` for coordinates and motion. The root converts millimetres in the right-handed CAD frame to glTF metres, with Y up.
- Read `physics.json` for SI parameters. `scenarios.csv` contains steady examples with units in the column names. Speeds, torques and force components are magnitudes. The signed angular relationship appears in the research guide and motion code. Efficiencies, hand loads and feed are assumed. Validation records separate measured geometry from model outputs.
- The training graph connects instances. The sequence assigns each instance once in a conceptual order. Questions reference part classes, optional images, supporting files relative to this directory and any applicable source IDs. Diagnostic questions describe hypothetical faults.
- The same filename joins each RGBA render, 8-bit instance mask, 16-bit depth PNG and camera. Zero means background in both label channels. Multiply raw depth by 0.1 for millimetres along the camera forward axis. The eight installed views show zero crank angle. Only the inventory uses separated centres, indexed by mask ID minus one. Portrait cameras are local to each part.

For orthographic projection, subtract the camera position from a point in mm. Dot that vector with camera right, negative camera up and negative towards-camera to obtain camera X, Y and depth. Multiply X and Y by image width divided by frame width in mm. Add half the image dimensions. Pixel centres start at (0.5, 0.5) in the upper left. Read the mask as integers and use nearest-neighbour resampling.

## Use the supplied loader

Run inside `HD48`. The loader uses Python 3, NumPy, SciPy and Pillow. The following example derives training targets without storing separate pose, box and point-cloud files.

```python
import sys
sys.path.insert(0, "tools")
from load_training import load, poses, points, boxes

vertices_mm, faces, part_number, mask_id = load(driver_angle_deg=30)
view_poses = list(poses(camera="assembly.png"))
visible = boxes("inventory.png")
cloud = points(30, n=2048, seed=48)
```

Faces index vertices from zero. Both label arrays index faces. Each pose gives mask ID, part reference, rotation and translation for local-to-camera transformation using column vectors. Without a camera, poses are local-to-CAD. Boxes are visible pixel bounds in x, y, width, height order. Sampling allocates n points per instance by surface area, including hidden faces. Reuse a seed across angles for correspondence.

## Verify and export

Use an ordinary Python interpreter with assertions enabled. The tested environment used Python 3.12, NumPy 2.3.5, SciPy 1.17.0 and Pillow 13.0.0. CAD tools also use CadQuery 2.7.0. The motion test uses Blender 4.3.2. Run the commands independently as needed.

```sh
sha256sum -c SHA256SUMS
python3 tools/load_training.py
python3 tools/physics.py
python3 tools/verify_geometry.py
blender -b --factory-startup --python-exit-code 1 --python tools/verify_motion.py
```

Create an assembled STEP and local GLBs on demand. Omit either flag to build only the other format. Use a fresh destination. The last command below makes a new animated model from the STEP files.

```sh
python3 tools/export_cad.py ../derived --assembly --parts
python3 tools/verify_step.py ../derived/HD48-Assembly.step
python3 tools/export_glb.py ../derived/new.glb
```

To recompute labels against the included views on Linux, run the following commands.

```sh
mkdir -p ../derived
g++ -O3 -shared -fPIC tools/vision/mask.cpp -o ../derived/mask.so
python3 tools/vision/labels.py ../derived/mask.so
```

For a fresh CAD construction, run `python3 ../HD48/tools/build_cad.py` from an empty sibling directory. To regenerate images, work on a disposable copy of the dataset. Run `blender -b --factory-startup --python-exit-code 1 --python tools/vision/render.py -- scene` and repeat with `parts` in place of `scene`. These commands replace images and camera records. Kernel and renderer versions can change tessellation or pixels. Checksums apply to the original distribution only.
