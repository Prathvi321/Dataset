# HT02 | Manual hand tools and fasteners

Start with **research/HT02-Research.pdf** for the illustrated guide, **coverage.csv** to find an item and **manifest.json** for paths and counts. Everything needed for the examples and training streams is local. No electric tools are included.

There are 158 profiles across 17 groups. Of these, 102 have one original CAD example each and 56 carry text and variation data only. Geometry covers pickaxes, axes, shovels, hand drivers, pliers, hammers, bottle openers, screws, bolts, nails, wrenches, saws, blades, scissors, hand needles, measuring and levelling tools, wood and masonry chisels and a G-clamp. Dimensions apply to a teaching design. These models are not replicas of the supplied listings.

## Open the files

1. Extract the ZIP. For a working example, open `machines/machine_036_combination_pliers/assembly_full.glb` in an animation-capable glTF viewer and play the clip. Its companion `assembly_full.step` is the complete nominal CAD assembly. Each of the 102 folders contains both files with no external model dependencies.
2. Inspect `renders/assembly.png` and the exploded view in a multipart folder. Use the same filename in `masks` and `depth` for its integer labels. The suffix identifies one camera and pose in `cameras.json`.
3. Join `instances.jsonl` to the global `bom.csv` using `part_ref`. Each part folder contains `model.step`, `model.glb`, `part_base.json` and `iso.png`. Shared parts are indexed once. A prefix such as bench or nut_driver indicates the first design defining a shared component. The instance name identifies its local use. The part file and full assembly are independent exports, including where the whole object is one solid.

The 49 multipart examples and 53 single-piece examples use 180 distinct library entries across 218 installed instances. The 32 motion clips comprise 10 moving multipart models, 14 threaded fasteners demonstrating free advance and 8 driven fasteners demonstrating axial entry. The other 70 models are static. No additional staged GLBs are needed.

## Training without internet access

From the extracted HT02 directory, use Python 3.10 or later. The loader uses only the standard library. It emits one UTF-8 JSON object per line to standard output. Pick the mode needed by your pipeline.

```sh
python3 tools/load_training.py text > ../HT02-text.jsonl
python3 tools/load_training.py vqa > ../HT02-vqa.jsonl
python3 tools/load_training.py vision > ../HT02-vision.jsonl
```

| Stream | Rows | How to use it |
| --- | ---: | --- |
| text | 213 | Task selection, conceptual reasoning, calculations and diagnosis as user and assistant messages |
| vqa | 151 | Local image questions, with an instance mask for part identification tasks. Provide the mask as an additional input for those tasks. |
| vision | 477 | One row per pose and view, with image, mask, depth, camera, instance, GLB and STEP paths |

The streams are projections of stored records, so do not pool the raw records and exports as independent samples. The paths are relative to HT02. Map them to the image input convention of your training framework. No HTTP request or external media retrieval is performed. The 53 CAD-envelope questions require access to geometry and are left out of the text and image-only exports.

## Records and joins

- `training/tools.jsonl` is the profile table. The group ID joins `groups.jsonl`. Role-specific example material IDs join `materials_library.json`. Physics IDs select the catalogue namespace of `research/equations.json`. Family context and tool context are complementary. All fields ending in mm describe millimetres, with other units indicated by suffix.
- `training/questions.jsonl` stores 241 image, CAD and reasoning tasks. Each evidence path is local. `failure_hypotheses.jsonl` stores 18 symptom and check pairs. `interfaces.jsonl` holds 37 cross-tool fit judgements. Conditional fits require the stated checks. Missing pairs are unknown.
- `training/relationships.jsonl` has component membership, prescribed motion and 133 directed mechanical or visual relationships. Subjects and objects resolve within a tool to instance IDs, the machine ID, named motion groups or the reference frame. The indicated pair freedoms are descriptive. They cannot be summed to infer system mobility.
- `training/assembly_sequence.jsonl` gives 165 ordered scene placements with checks. This is an assembly reconstruction order. Finished pins, overmoulds and similar integrated geometry are placed directly. Manufacturing, forming, insertion paths and real removal clearances are outside the sequence.
- `training/vision.jsonl` indexes the local images and their evidence. Keep every view of one design, nearby variants, repeated part geometries and their questions together during evaluation. The family split label is a starting point. Group repeated part references and exclude examples crossing a holdout. The current collection has no claim of independent test performance.
- `validation` contains STEP reimport and mesh results, reference-pose overlaps, four additional sampled poses per moving multipart model, numerical checks, animation channel tests and visible-object counts. Measured properties of solids are distinct from contextual material choices in the profile table.

## Geometry, time and image conventions

CAD uses millimetres, a right-handed frame and +Z as the modelling up axis. The local component origin and the assembly origin are their respective reference bounding-box centres. Part coordinates already include reference orientation. Place each centred part with its `translation_mm`. For the exploded view, replace it with `exploded_translation_mm`. Explosions are inspection layouts and may contain projection overlap. A camera cropped to a working end is marked detail. Reference, reverse and top are separate fitted orthographic projections.

GLB buffers are in metres. The scene root rotates by −90° about X to map CAD +Z to glTF +Y. Before this root transform, assembly nodes are named by instance ID. A moving node can have a pivot-local mesh origin. Use the instance translations for reconstructing centred STEP parts, and the glTF transforms when reading a GLB. Do not apply both.

Each clip lasts 3 s with 97 sampled keys. At a key time t the fraction is q = (1 − cos(2πt/3)) / 2. Rotate reference geometry through q times the indicated angle around the CAD axis and pivot, then add q times the shift. The working pose is the maximum stroke at 1.5 s. These are prescribed kinematics. The ratchets show the output index only. The G-clamp uses an ideal guide bore. Nail motion represents the approach axis. No workpiece, deformation, cut progression, or impact contact is simulated. The spirit-level inserts and water-level marks are static proxies. See each machine's simplifications field for omissions.

For a W by H view let s equal frame_width_mm / W. The RGB is a synthetic CAD render. A mask is an 8-bit greyscale PNG with local `mask_id` values. Depth is 16-bit optical-axis distance. Zero is background in both. For column u, row v and nonzero depth code d, approximate the CAD position with

```
P_mm = camera_position_mm
     + (u + 0.5 - W/2) * s * camera_right
     - (v + 0.5 - H/2) * s * camera_up
     - d * mm_per_depth_unit * towards_camera
```

The rasteriser resolves RGB with antialiasing and a soft shadow on the background. The closest covered sample in each 2 × 2 block determines the mask and depth together. Pixel-centre reconstruction can differ by one quarter pixel along each image axis before rounding. Camera observations give visible-pixel counts and zero-based top-left [x, y, width, height] boxes, excluding shadows and occluded pixels. The calibration convention also applies to component previews, which have RGB only.

## Research and interpretation

Geometry values are in `machine_metadata.json` under variant_dimensions. A model may use a different material from the profile example. For the model, the assigned finish key points to an assumed density within the relevant material's visual_materials table. Multiply volume in mm³ by 10⁻⁹ and density in kg/m³ to obtain a proxy mass. Colours indicate finishes. A single finish cannot describe a material stack, temper or coating thickness.

The 23 material notes cover property mechanisms, trade-offs, wear and care. The independent `illustrative_axes` values are teaching examples. Do not interpret lists as ordered product combinations. Needle, sweep, grit and driver codes must be read with the family. The 62 published specification examples in `research/reference_examples.jsonl` and 13 coarse-thread comparisons in `research/metric_hex.csv` are separate evidence. AF is across flats. Distinguish thread diameter, head AF and drive square. TPI denotes teeth per inch. One inch equals 25.4 mm.

Each machine's `physics.json` links a scenario ID and states the geometric inputs. `scenarios.csv` varies selected inputs, including hypothetical ones. See the scenarios namespace in `research/equations.json` and the executable definitions in `tools/mechanics.py`. The 333 scenario rows use SI with angles in radians, distance in metres, mass in kg and force in N. The 28 catalogue examples include explicit workshop-unit conversions. The first scenario is a sample, not a recommendation. Scenario output ranges appear in `research/sensitivity.json`.

External addresses are isolated in the research register and the supplied-link review. The data do not require a connection. The 121 source entries are bibliographic leads and may include indexed excerpts. Of the seven supplied marketplace URLs, five had indexed code matches, the TOMAHAWK example is a category comparison and B07V9F1WBG remains unresolved. The live listings could not be inspected directly. Context references support related concepts and do not certify every authored dimension. Source documents, retailer photographs and branded CAD are excluded.

## Recheck and rebuild

Run `python3 tools/validate.py` with NumPy and Pillow for file integrity, relationships, binary GLB geometry, animation keys, images, masks, depth and formula checks. SHA256SUMS covers every other delivered file. The historical solids and interference records come from Open Cascade. The mesh checks weld coincident CAD face seams at 10⁻⁶ mm before testing edge pairing. Independent normal vertices remain at sharp boundaries in the GLB. The STEP reports use reference solids. Small tessellation errors are expected. Sweeps cover four additional displacement fractions only. They do not prove continuous collision freedom.

For optional CAD experiments the included scripts use CadQuery 2.7, NumPy, Pillow and a C++17 compiler. From this folder, rebuild to separate scratch directories. For example,

```sh
python3 tools/build_cad.py ../scratch-out ../scratch-mesh scissors
g++ -std=c++17 -O3 -shared -fPIC tools/raster.cpp -o ../scratch-mesh/raster.so
python3 tools/render.py ../scratch-out ../scratch-mesh scissors
python3 tools/check_parts.py . parts
python3 tools/check_parts.py . sweep
```

The rebuild example uses Linux process forking. The optional scripts regenerate geometry and views for inspection. They create per-design components before the shared-part consolidation used in this release. The release catalogue, training annotations and guide are curated separately. The original text profiles are boundary conditions for the examples, not manufacturing instructions. No design here has a certified tolerance, load rating, electrical protection or safety approval.
