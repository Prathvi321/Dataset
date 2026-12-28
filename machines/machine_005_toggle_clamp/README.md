# TC60 | Vertical hold-down toggle clamp

Original synthetic CAD and mechanics dataset, machine 005, version 1.0. A 60 mm reach clamp has a red manual lever, two toggle plates, an adjustable spindle and a physical closed stop. All assets describe one nominal design except the separate analytical training exercise.

## Open first

- **research/TC60-Research.pdf** covers the mechanism, calculations, application limits, validation and 17 linked references. **research/TC60-Part-Sheets.pdf** includes one dimension sheet per unique part. **research/TC60-Preview.mp4** shows one opening and return with synchronized angle and height labels.
- Under **machines/machine_005_toggle_clamp/** open **TC60-Cutaway.glb** to see the heel and sleeve, **TC60-Motion.glb** for the complete animated mechanism, or **assembly_full.step** for CAD. Enable animation in a glTF 2 viewer. **assembly_full.glb** and **assembly_exploded.glb** are static.
- Start ingestion from **manifest.json**, **parts.jsonl**, **bom.csv**, **machine_metadata.json** inside the machine directory and **training/questions.jsonl**. JSONL files contain one UTF-8 object per line. Evidence and index paths are relative to TC60. Camera views, machine assets and installed STEP paths are relative to the machine directory. Part assets are relative to the corresponding part folder.

## Example loading from the TC60 directory

```python
from pathlib import Path
import sys, json, numpy as np
sys.path.insert(0, "tools")
from load_training import load
V, F, part, instance = load(driver_angle_deg=35)
assert V.shape[1] == 3 and F.shape == (144892, 3)
link_faces = F[part == 7]
sample = np.load("training/surface_pairs.npz", allow_pickle=False)
assert sample["xyz_mm"].shape == (122880, 3)
qa = [json.loads(s) for s in Path("training/questions.jsonl").read_text(encoding="utf-8").splitlines()]
print(len(qa), len(link_faces), np.unique(instance))
```

## File map

| Data | Interpretation |
| --- | --- |
| parts_library/pNN_name/ | Local CAD origin at the bounding-box midpoint. STEP solid, indexed GLB mesh, RGBA preview, three SVG views and part_base.json. Front, right and top projections look from −Y, +X and +Z. Hidden edges are dashed. SVG curves use polygonal approximations. |
| parts_in_place/ | One world-space STEP per installed instance at lock. No additional transform needed. |
| placements.json, instances.jsonl | 30 rows ordered by mask ID. The second file adds material and reference pivot. Rotate locally, then translate. The exploded layout changes translations only. |
| joints.json, training/relationships.jsonl | Four ideal revolute pairs and 48 labelled physical or design relationships. The graph includes contacts and clearances. The two side plates move as one group. |
| section_display.step, section_NNN.glb | The front cheek above Z = 8 mm has been removed for display. The base uses the complete part origin and mask ID 1. All 16 other part meshes are unchanged. Handle angles are 0, 4, 10, 20, 35, 50, 65 and 75 degrees. |
| physics.json, mass_properties.json | SI mass and inertia estimates from imported solids and assumed densities. Centroidal inertias refer to a parallel Y axis. No material certifications. |
| trajectories.csv | Unloaded six-second motion including endpoints. 1,441 rows at 240 Hz. Video frame j at 24 fps corresponds to sample 10j. |
| scenarios.csv, reference_cycle_C23.csv | 45 summaries from equivalent heights 14.1–14.5 mm, system stiffness 100–300 N/mm and hand radii 60–90 mm. C23 has 3,001 rows in angle order from lock to 75° to lock in 0.05° increments. No time law for this quasi-static trace. |
| research/ | 21 equations, 14 clearance examples, sources and scopes, reports, video. Source IDs indicate background. Dimensions, model assumptions and numerical labels originate here. |
| training/assembly_sequence.jsonl | Nine conceptual stages assigning each installed item once. Placement order does not prove tool access or physical assembly feasibility. |
| training/fault_hypotheses.jsonl | Ten diagnostic hypotheses. One out-of-range collision has geometric evidence. No field failure rates or measured service observations. |
| training/questions.jsonl | 99 tasks with evidence paths, part references and optional sources. 28 require images. training/messages.jsonl reformats the 71 text tasks under the same IDs. Avoid counting them twice. |
| training/part_retrieval.jsonl | 17 records pairing images, three orthographic views, nominal dimensions, roles and target GLB and STEP files. |
| validation/ | Solid and mesh checks, collision screening, motion, energy, section and rebuild evidence. SHA256SUMS covers every packaged file except itself. |

## Geometry and physics

The bed is Z = 0. Pivot D is at (0,0,40) mm and A at (−40,0,40) mm. B is the moving handle knee and C is the moving arm knee. AB = 24, BC = 26 and DC = 30 mm. Viewed from −Y with +Z up, the positive handle coordinate turns counterclockwise about −Y. t = 0 means the heel touches the sleeve at lock. The label 4° describes handle rotation to the aligned position, not the included angle of the links. Use only 0 through 75° for nominal motion. At 79° the lever interferes with the arm. validation/excluded_pose.json contains this negative example. There is no physical opening limiter.

The four-body closure uses the upper branch. The two side links and knee pins are in the link group, with inner bushes assigned to handle and arm. Pin spin, axial play, arm flex, friction, inertia, gravity and hardware deformation are omitted. The spindle stack moves rigidly with the arm. Its as-modelled ends are wider than the finished arm bore. The spindle represents the final captive shape. Assembly would require forming an end after capture or designing a detachable end. Threads are plain nominal cylinders.

The spring model uses the centre of the bottom face of the pad. It does not calculate lowest rim height, distributed pressure or physical pad distortion. No actual workpiece is included. Force is positive upward on the pad. The balance torque opposes this load, positive toward opening. The stop carries that moment at lock. Tangential effort is the actuator equivalent. The ideal force ratio field is empty at alignment because the height derivative vanishes. contact_end_deg is the last loaded grid sample on opening. The released spring energy is conservative, and release_energy_J is the positive barrier from lock to alignment. No safe loads, holding rating, fatigue life, physical tests or production tolerances are claimed.

## Coordinates and labels

STEP and world poses are Z-up mm. The GLB root maps CAD (x,y,z) to (x,z,−y)/1000 metres. Apply that mapping only once. Quaternions are x,y,z,w. Tool state() accepts radians, returning mm and radians. transform() and load() accept handle degrees. CSV headers include units. The analytical sweep uses mm and radians or degrees as labelled.

- part_number 1–17 is a class ID. part_ref is its unique string. instance_id identifies one installed copy. mask_id 1–30 is stable in this assembly. Background is 0. Face labels refer to the triangle order returned by load(). All static meshes are rigid. The clamp arm carries a fixed spindle setting.
- cameras.json lists 16 orthographic, 1024-square views. For point P in world mm and camera location C, form q = A(P−C) with A rows [camera_right, −camera_up, −towards_camera]. Pixel coordinates are q.xy times width_px/frame_width_mm plus half the image dimensions. Pixel centres start at (0.5,0.5) from the top left. Positive camera Z points forward. Depth is the visible surface's q.z rounded to 0.1 mm in a 16-bit grayscale PNG. Depth zero is background. Masks are 8-bit PNGs with one instance ID per pixel. Read raw channel values. RGB alpha is antialiased, masks sample pixel centres.
- training/coco_instances.json provides 314 visible segmentations and xywh boxes. RLE is uncompressed in column-major order, starting with the number of background pixels. The visibility and pose tables each contain 480 rows including occluded objects. Join on image_id and mask_id. The display_section flag identifies the altered base. Poses map local geometry into world or camera space and include no scale. Ambiguous poses on symmetric parts are canonical labels.
- training/surface_pairs.npz contains 4,096 area-weighted points per instance including hidden surfaces. xyz_mm and xyz_exploded_mm refer to the same surface locations. normal is a unit face normal. face_index is zero-based in load() order. barycentric has weights in that triangle's vertex order. Labels part_number and mask_id are per point. Sampling is balanced across instances, not proportional to their relative sizes.

## Evaluation groups

Keep every TC60 view, part, caption and pose in one design split. Independent CAD or hardware is needed for real-world evaluation. Report mask IoU, per-class retrieval, symmetry-aware pose error, corresponding-point distance or travel and effort errors with units.

training/linkage_variants.csv contains 13 input-link lengths, four reaches and 151 handle angles per geometry. It holds AD = 40 mm, DC = 30 mm, and AB + BC = 50 mm. Each arm is re-zeroed at its own locked attitude. There are 5,436 training rows, 1,208 validation rows and 1,208 test rows. All angles and reaches sharing an AB length stay together. Validation holds out 19.5 and 22 mm. Testing holds out 23.5 and 24 mm. Keep the main TC60 data out of this separate exercise since it uses 24 mm. These are 52 centreline examples without new solids or interference guarantees.

For independent estimates use the delivered face order. Re-export from the supplied STEP files reproduced all 29 GLBs exactly in the generation environment. A fresh CAD build can change triangle order around the grip fillets even with the same dimensions. Regenerate any index-based labels on a new mesh. Compare validation/rebuild.json with validation/fresh_cad.json for these two checks. The archive includes original geometry and source links without copies of external papers, images or CAD.

## Reproduce and verify

Tested with Python 3.12, NumPy 2.3.5, SciPy 1.17.0, Pillow 13.0.0 and CadQuery 2.7.0. Blender 4.3.2 is used for rendering and motion import. Python alone can run physics.py and design_sweep.py. Use a working copy for regeneration. Some utilities populate missing paths and some overwrite generated assets. Checks use Python assertions, which require running without optimization.

From TC60, verify integrity before changing any files.

```bash
sha256sum -c SHA256SUMS
python3 tools/verify_geometry.py
python3 tools/verify_step.py
python3 tools/verify_motion.py
python3 tools/verify_limit.py
python3 tools/verify_labels.py
python3 tools/physics.py
python3 tools/design_sweep.py
python3 tools/surfaces.py
blender -b --factory-startup --python-exit-code 1 --python tools/verify_animation.py
```

For an independent CAD rebuild, begin in the parent containing TC60. Choose an empty output directory. Export inputs include library solids and placements.

```bash
mkdir tc60_rebuild
cd tc60_rebuild
python3 ../TC60/tools/build_cad.py
python3 ../TC60/tools/export_glb.py TC60 GLB
```

tools/project_parts.py generates missing SVG views in an existing data tree with part metadata. For optional image regeneration use a disposable copy of TC60 in a separate parent. Run the following from that parent on Linux. The illustration, research text and hand-authored part records are supplied separately from the generators.

```bash
mkdir -p work
for pass in full exp phases parts
do
  blender -b --factory-startup --python-exit-code 1 --python TC60/tools/vision/render.py -- "$pass"
done
g++ -O3 -shared -fPIC TC60/tools/vision/mask.cpp -o work/mask.so
python3 TC60/tools/vision/labels.py
python3 TC60/tools/vision/coco.py
python3 TC60/tools/verify_labels.py
```

The image pipeline depends on the original camera setup. If changing it, update the part camera records and regenerate pose_targets.jsonl in a new working copy. CAD parameter changes also require revisiting linkage equations, placements, labels, fasteners, clearance checks and all derived research. Distribution hashes apply to the supplied files only.
