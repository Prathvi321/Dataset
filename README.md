# Mechanical Assembly CAD & Multimodal Training Dataset

A unified Stage-5 relational dataset of **8 primary synthetic mechanical machine designs** plus the **HT02 Hand Tools & Fasteners Pack (102 CAD assemblies)** (**302 unique parts**, **400+ total installed part instances**) with multi-format CAD (`.step`, `.glb`), kinematic/cutaway/section animations, depth & instance segmentation masks, surface point clouds (`.npz`), COCO annotations, assembly sequences, physics/equation models, research PDFs, and validation reports.

## Machines & Packs

| ID | Code | Name | Unique Parts | Total Instances | Description |
| --- | --- | --- | ---: | ---: | --- |
| `machine_001_bench_vise` | `BV100` | BV100 Manual Bench Vise | 16 | 23 | Hand-driven spindle bench vise with 40 mm jaw opening and swivel base. |
| `machine_002_external_gear_pump` | `EGP20` | External Spur Gear Pump | 12 | 23 | External spur gear pump with port housing, wear plates, seals, and animated gear motion. |
| `machine_003_geneva_drive` | `GD04-R2` | Four-Slot External Geneva Drive | 14 | 21 | Intermittent-motion Geneva mechanism (4 input turns per output revolution), Revision 2. |
| `machine_003_geneva_drive_r3` | `GD04-R3` | Four-Slot External Geneva Drive (Rev 3) | 14 | 21 | Revision 3 of the Geneva drive design family with updated slot comparison, limits validation, and motion assets. |
| `machine_004_piston_crank` | `SC50` | Single-Cylinder Piston Crank | 17 | 28 | Planar slider-crank mechanism (50 mm bore, 40 mm stroke, 80 mm connecting rod). |
| `machine_005_toggle_clamp` | `TC60` | Vertical Hold-Down Toggle Clamp | 17 | 30 | 60 mm reach vertical hold-down toggle clamp with lever, toggle plates, adjustable spindle, and closed stop. |
| `machine_006_hand_drill` | `HD48` | Manual Hand Drill | 19 | 25 | Bevel-gear manual hand drill with bearing frame, palm/side handles, two-bush spindle, and 3-jaw split-collet chuck. |
| `machine_007_ratchet_wrench_head` | `RW24` | Ratchet Wrench Head | 13 | 23 | 24-tooth pawl-and-ratchet wrench head with housing, inspection cover, sliding pawl, detent ball/spring, and drive insert. |
| `HT02` | `HT02` | Manual Hand Tools & Fasteners Pack | 180 | 200+ | Collection of 102 synthetic hand tool and fastener CAD assemblies (`machines/HT02/machine_001_pickaxe/` .. `machine_102_*`). |

## Repository Layout

```text
dataset-repo/
├── README.md                  # Unified Dataset Card
├── LICENSE.txt                # CC BY 4.0 License
├── materials_library.json     # Merged material definitions across all machines
├── bom.csv                    # Merged Bill of Materials with `machine` column
├── parts.jsonl                # Merged part catalog with `machine` field
├── machines/
│   ├── machine_001_bench_vise/
│   ├── machine_002_external_gear_pump/
│   ├── machine_003_geneva_drive/
│   ├── machine_003_geneva_drive_r3/
│   ├── machine_004_piston_crank/
│   ├── machine_005_toggle_clamp/
│   ├── machine_006_hand_drill/
│   ├── machine_007_ratchet_wrench_head/
│   └── HT02/                  # 102 hand tool & fastener assemblies
├── parts_library/
│   └── <machine_prefix>_<part_ref>/
├── research/<MACHINE>/
├── tools/<MACHINE>/
├── training/<MACHINE>/
└── validation/<MACHINE>/
```

## License

Released under [CC BY 4.0](LICENSE.txt).
