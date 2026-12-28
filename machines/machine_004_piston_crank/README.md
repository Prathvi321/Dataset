# SC50 | Single-cylinder piston crank

An original synthetic CAD and mechanics dataset. One open, centred, planar mechanism with a 50 mm bore, 40 mm stroke and 80 mm rod. Version 1.0, December 2026. All views and supervision derive from this geometry except the separate analytical linkage sweep.

## Open first

- Read **research/SC50-Research.pdf** for the mechanism, calculations, application limits, validation and 17 linked sources. **research/SC50-Part-Sheets.pdf** contains a nominal dimension sheet for each design. **research/SC50-Preview.mp4** is a silent six-second cutaway with synchronized labels.
- In **machines/machine_004_piston_crank/** open **SC50-Cutaway.glb** to see the internals, **SC50-Motion.glb** for full motion or **assembly_full.step** for exact CAD. Enable animation playback in a glTF 2 viewer. **assembly_full.glb** and **assembly_exploded.glb** are static.
- Begin programmatic loading with **manifest.json**, **parts.jsonl**, **bom.csv**, **machine_metadata.json** inside the machine folder, and **training/questions.jsonl**. All JSONL rows are independent UTF-8 objects. Evidence and index paths are relative to SC50. Camera, in-place STEP and machine asset paths are relative to the machine directory. Part asset paths are relative to their part folder.

## Example loading from the SC50 directory

```python
from pathlib import Path
import sys, json, numpy as np
sys.path.insert(0, "tools")
from load_training import load
V, F, part, instance = load(driver_angle_deg=90)
assert V.shape[1] == 3 and F.shape == (149846, 3)
piston_faces = F[part == 11]
sample = np.load("training/surface_pairs.npz", allow_pickle=False)
assert sample["xyz_mm"].shape == (114688, 3)
qa = [json.loads(s) for s in Path("training/questions.jsonl").read_text(encoding="utf-8").splitlines()]
print(len(qa), len(piston_faces), np.unique(instance))
```

## How the files relate

| Data | Interpretation |
| --- | --- |
| parts_library/pNN_name/ | Local coordinates at the CAD bounding-box midpoint. STEP B-rep, indexed triangle GLB, RGBA preview, front/right/top SVG and part_base.json. Projection direction is from −Y, +X and +Z respectively. Hidden edges are dashed. SVG curves are polygonal approximations. |
| parts_in_place/ | One world-space STEP for every installed instance at TDC. No additional transform required. |
| placements.json, instances.jsonl | 28 rows in mask ID order. The latter adds material and reference pivot. Apply rotation then translation. In the exploded layout use exploded_translation_mm and the same local rotation. |
| joints.json, training/relationships.jsonl | Four ideal kinematic pairs and 44 physical or design relationships. Only the ideal joints define mobility. The exploded layout is an identification aid. |
| section_display.step, section_NNN.glb | Display barrel uses the complete barrel's local origin. Above Z = 50 mm the front half-wall is absent. Mask ID 6 and class 3 persist. Eight static section scenes are spaced by 45°. Only that display component has altered mesh geometry. |
| physics.json, mass_properties.json | Model assumptions, group masses and SI inertia from re-imported analytic solids. Material densities are illustrative. Individual centroid inertias use the local parallel Y axis. |
| trajectories.csv | 1,441 samples including both endpoints over 6 s. Two positive revolutions at 20 rpm and 240 samples/s. Frame denotes a sample index. Video frame j at 24 fps corresponds to sample 10j. |
| scenarios.csv, reference_cycle_C23.csv | 45 extrema summaries at 0.25° spacing. C23 retains all 1,441 rows for one turn at 300 rpm. Force is downward with constant magnitude on both strokes. Negative drive torque means energy absorption. Static guide and rod magnitudes exclude inertia. |
| research/ | Sources with scope, 21 equations, 13 clearance examples, reports and preview. Source numbers indicate background. SC50 geometry, masses and label values are project-specific. |
| training/assembly_sequence.jsonl | Nine conceptual placement steps. Each piece appears once. Tool access, insertion, manufacturing, assembly forces and torque specifications are outside scope. |
| training/fault_hypotheses.jsonl | Ten possible symptoms, causes and inspections. Synthetic design review examples without observed failures, rates or service authority. |
| training/questions.jsonl | 98 examples with task, evidence paths, optional source IDs and part references. 28 use an image. training/messages.jsonl is a reformatted subset of the 70 text examples with the same IDs. Avoid counting these twice. |
| training/part_retrieval.jsonl | 17 image and three-view drawing records with dimensions, intended role and corresponding CAD targets. |
| validation/ | Reimport and topology records, interference screening, motion and derivative checks, regeneration hashes. SHA256SUMS includes all packaged files except itself. |

### Coordinates and labels

CAD is Z-up, in mm. Origin at the main axis in the mid-plane of the rod. View from −Y with +X right and +Z up. Crank angle increases clockwise from top dead centre about +Y. The glTF root converts CAD point (x,y,z) to (x,z,−y)/1000 metres. Do not apply this twice. Quaternions follow x,y,z,w. In trajectories and scenarios, columns marked deg and rpm are explicit exceptions to SI. In tools/kinematics.py, state() accepts radians and transform() accepts degrees.

- part_number 1–17 is a class ID. part_ref is its unique string. instance_id identifies one installed copy. mask_id 1–28 is stable in this assembly. Background is 0. Face labels refer to the triangle order returned by load(). All static meshes are rigid. The wrist pin translates with the slider and has no independent spin.
- cameras.json lists 16 orthographic, 1024-square views. For point P in world mm and camera location C, form q = A(P−C) with A rows [camera_right, −camera_up, −towards_camera]. Pixel coordinates are q.xy times width_px/frame_width_mm plus half the image dimensions. Pixel centres start at (0.5,0.5) from the top left. Positive camera Z points forward. Depth is the visible surface's q.z rounded to 0.1 mm in a 16-bit grayscale PNG. Depth zero is background. Masks are 8-bit PNGs with one instance ID per pixel. Read raw channel values. RGB alpha is antialiased, masks sample pixel centres.
- training/coco_instances.json provides 245 visible segmentations and xywh boxes. RLE is uncompressed in column-major order, starting with the number of background pixels. The visibility and pose tables each contain 448 rows including occluded objects. Join on image_id and mask_id. The display_section flag identifies the altered cylinder. Poses map local geometry into world or camera space and include no scale. Ambiguous poses on symmetric parts are canonical labels.
- training/surface_pairs.npz contains 4,096 area-weighted points per instance including hidden surfaces. xyz_mm and xyz_exploded_mm refer to the same surface locations. normal is a unit face normal. face_index is zero-based in load() order. barycentric has weights in that triangle's vertex order. Labels part_number and mask_id are per point. Sampling is balanced across instances, not proportional to their relative sizes.

### Evaluation and limits

All 16 images, renders, questions, section scenes and repeated pieces belong to a single design. Keep family SC50 together in any CAD benchmark split. Independent geometry or real photographs are needed for generalization testing. Preserve visibility-zero instances as occluded. Treat tiny visible slivers and rings with care. Useful checks include mask IoU, per-class retrieval, pose error modulo symmetry, paired surface distance and travel or torque error in the stated units.

training/linkage_variants.csv is a separate analytical exercise with 13 rod ratios, four throws and 180 phase angles per combination. The split holds all angles and scales of a given ratio together. 6,480 training rows, 1,440 validation rows and 1,440 extrapolation test rows. The last two ratios are 5.25 and 5.50. The labels follow known equations so there is no independent measured ground truth. No variant CAD, physical clearance or strength is implied. Avoid providing the equations to a predictor when testing its ability to infer them.

The full model is an educational open linkage. It has no gas cycle or compression ratio, functional ring tension, helical threads, bearing fit classes, preload, oil film, contact dynamics, compliance, balance or validated material choices. Nominal gaps and the ±0.02 mm sensitivity exercise are design assumptions. No physical prototype, pressure test, continuous collision proof, safety rating or fabrication release exists. The assembly sequence is a CAD description. Reference links point to their respective publishers. No external model, source paper or third-party photograph is bundled.

## Reproduce and verify

Tested with Python 3.12, NumPy 2.3.5, SciPy 1.17.0, Pillow 13.0.0 and CadQuery 2.7.0. Blender 4.3.2 is used for rendering and motion import. Python alone can run physics.py and design_sweep.py. Use a working copy for regeneration. Some utilities populate missing paths and some overwrite generated assets. Checks use Python assertions, which require running without optimization.

From SC50, verify integrity before changing any files.

```bash
sha256sum -c SHA256SUMS
python3 tools/verify_geometry.py
python3 tools/verify_step.py
python3 tools/verify_motion.py
python3 tools/verify_labels.py
python3 tools/physics.py
python3 tools/design_sweep.py
python3 tools/surfaces.py
blender -b --factory-startup --python-exit-code 1 --python tools/verify_animation.py
```

For an independent CAD rebuild, begin in the parent containing SC50. Choose an empty output directory. Export inputs include library solids and placements.

```bash
mkdir sc50_rebuild
cd sc50_rebuild
python3 ../SC50/tools/build_cad.py
python3 ../SC50/tools/export_glb.py SC50 GLB
```

tools/project_parts.py generates missing SVG views in an existing data tree with part metadata. For optional image regeneration use a disposable copy of SC50 in a separate parent. Run the following from that parent on Linux. The illustration, research text and hand-authored part records are supplied separately from the generators.

```bash
mkdir -p work
for pass in full exp phases parts
do
  blender -b --factory-startup --python-exit-code 1 --python SC50/tools/vision/render.py -- "$pass"
done
g++ -O3 -shared -fPIC SC50/tools/vision/mask.cpp -o work/mask.so
python3 SC50/tools/vision/labels.py
python3 SC50/tools/vision/coco.py
python3 SC50/tools/verify_labels.py
```

The image pipeline depends on the original camera setup. If changing it, update the part camera records and regenerate pose_targets.jsonl in a new working copy. CAD parameter changes also require revisiting linkage equations, placements, labels, fasteners, clearance checks and all derived research. Distribution hashes apply to the supplied files only.
