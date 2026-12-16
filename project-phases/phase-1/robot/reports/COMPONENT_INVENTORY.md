# Component Inventory — `brazo-robotico` STL set

**Date:** 2026-12-16  
**Phase:** 1 (specification only)  
**Source:** 21 binary STL files at `/home/kvn/Downloads/brazo-robotico-stls/` (not in git). Same 21 files as the original `brazo-robotico-arduino-diy-con-control-de-smartphon…zip`; no STEP or assembly file in that archive.  
**Onshape:** not inspected. See [ASSEMBLY_JOINT_ANALYSIS.md](ASSEMBLY_JOINT_ANALYSIS.md#onshape-access).  
**Reproduce:** `python3 scripts/stl_geometry_audit.py /home/kvn/Downloads/brazo-robotico-stls --json robot/reports/data/stl_geometry_audit.json`

**Labels:** **STL-MEASURED** = computed from mesh vertices by the script. **OBSERVED** = geometric evidence that supports a role but does not prove it. **UNKNOWN** = not determinable from these files. Nothing here is CAD-derived or physically verified.

## Per-part measurements

Bounding boxes are axis-aligned in the STL file frame (mm, file +Y up). They are mesh extents, not kinematic lengths. Volume is the enclosed mesh volume. For the four non-watertight meshes it is approximate. Mass needs density and infill, which are **UNKNOWN**.

| Part | Triangles | Extent X × Y × Z (mm) | Volume (cm³) | Watertight | Non-manifold edges |
|------|-----------|------------------------|--------------|------------|--------------------|
| `Base` | 46434 | 164.63 × 56.75 × 172.92 | 116.30 | no | 52 |
| `Tapa Base` | 2522 | 89.80 × 5.35 × 90.00 | 8.02 | yes | 0 |
| `Pata1` | 3254 | 49.89 × 14.94 × 123.32 | 11.28 | yes | 0 |
| `Pata2` | 3166 | 108.37 × 14.94 × 82.93 | 11.28 | yes | 0 |
| `Pata3` | 3166 | 108.31 × 14.94 × 82.98 | 11.28 | yes | 0 |
| `Pata4` | 3254 | 49.91 × 14.94 × 123.24 | 11.28 | yes | 0 |
| `Pata5` | 3582 | 126.23 × 14.94 × 18.00 | 11.28 | yes | 0 |
| `Eje Central` | 64376 | 98.00 × 94.78 × 98.00 | 99.77 | no | 74 |
| `Tapa Eje` | 2546 | 72.49 × 88.68 × 15.32 | 6.11 | yes | 0 |
| `Antebrazo` | 44324 | 47.43 × 161.93 × 27.52 | 84.22 | no | 28 |
| `Brazo` | 101574 | 112.70 × 60.36 × 38.02 | 52.52 | no | 139 |
| `Seguro de servomotor` | 744 | 7.65 × 11.68 × 12.00 | 0.55 | yes | 0 |
| `Muneca` | 7508 | 54.75 × 44.51 × 38.02 | 21.50 | yes | 0 |
| `Base de la garra` | 5734 | 83.23 × 38.00 × 40.76 | 19.91 | yes | 0 |
| `Engranaje1` | 10100 | 50.12 × 16.90 × 26.10 | 4.08 | yes | 0 |
| `Engranaje2` | 8094 | 50.12 × 16.90 × 26.72 | 3.48 | yes | 0 |
| `Barra1` | 2648 | 40.62 × 16.84 × 14.34 | 2.61 | yes | 0 |
| `Barra2` | 2644 | 40.58 × 16.84 × 14.67 | 2.61 | yes | 0 |
| `Pinza1` | 1980 | 64.82 × 16.84 × 23.00 | 7.28 | yes | 0 |
| `Pinza2` | 1988 | 64.97 × 16.84 × 22.43 | 7.32 | yes | 0 |
| `Tapa garra` | 1544 | 42.19 × 2.00 × 40.09 | 2.50 | yes | 0 |

None of the meshes has open boundary edges. `Base`, `Eje Central`, `Antebrazo`, and `Brazo` have non-manifold edges, so volume-based interference tests on them are unreliable.

## Classification

| Class | Parts | Moving? | Evidence | Status |
|-------|-------|---------|----------|--------|
| Fixed base | `Base`, `Tapa Base`, `Pata1` … `Pata5` | No | `Tapa Base` screw holes are coaxial with `Base` holes (r = 1.5 / 2.333 / 3.5 mm, < 0.00001 mm). The five legs have equal volume (11.28 cm³), centroids 106.49 mm from the `joint_1` axis, spaced 72.00°. | **OBSERVED** (legs: placement only; no fastener feature found) |
| Base-yaw link (`link_1` candidate) | `Eje Central`, `Tapa Eje` | Yes, about `joint_1` | `joint_1` circles (**STL-MEASURED**; recorded as **MEASUREMENT** in `ROBOT_SPEC.md`). `Tapa Eje` holes coaxial with `Eje Central` holes (r = 1.5 mm, < 0.00001 mm). | `joint_1` **VERIFIED**; cover fastening **OBSERVED** |
| Upper link between shoulder and elbow (`link_2` candidate) | `Antebrazo` | Yes | Horn seat at each end, 120.000 mm apart. | **OBSERVED** |
| Distal arm link (`link_3` candidate) | `Brazo`, `Seguro de servomotor` | Yes | Elbow servo hole grid. `Seguro` pin holes coaxial with `Brazo` holes (r = 1.0 mm). | **OBSERVED** |
| Wrist (`link_4` candidate) | `Muneca` | Yes | Roll-axis rim and horn hole pattern. | **OBSERVED** |
| Gripper sub-assembly | `Base de la garra`, `Engranaje1`, `Engranaje2`, `Barra1`, `Barra2`, `Pinza1`, `Pinza2`, `Tapa garra` | Internally yes | Pins coaxial within the gripper (< 0.00001 mm). Gripper sits about 100 mm away from the wrist in the file frame. | **OBSERVED**; wrist mounting **UNKNOWN** |
| Servo housings | none | — | No servo body is modelled. Servo positions are inferred only from mounting holes. | **UNKNOWN** |
| Fasteners | none | — | Screws, pins, and bearings are not modelled. | **UNKNOWN** |

The Spanish file names do not follow the kinematic order. `Antebrazo` ("forearm") is the link between shoulder and elbow. `Brazo` ("arm") is the link between elbow and wrist. File names are kept as-is. The `link_N` mapping is in [ASSEMBLY_JOINT_ANALYSIS.md](ASSEMBLY_JOINT_ANALYSIS.md#candidate-link-mapping).

## Placement in the file frame

The STL files share one coordinate frame. The base, legs, `Eje Central`, `Antebrazo`, `Brazo`, `Seguro de servomotor`, and `Muneca` sit in a single posed arm configuration. The gripper parts sit in their own flat layout near file X ≈ −70 … −173 mm, Y ≈ 185 … 211 mm, and `Tapa garra` floats at Y ≈ 320 mm. Their positions relative to the wrist are not an assembly pose.

## Component hierarchy (candidate)

```text
Base (fixed)  + Tapa Base + Pata1..Pata5            [fastened, OBSERVED]
└── joint_1 (revolute, VERIFIED axis)
    Eje Central + Tapa Eje                          [link_1 candidate]
    └── shoulder (revolute, OBSERVED)
        Antebrazo                                   [link_2 candidate]
        └── elbow (revolute, OBSERVED)
            Brazo + Seguro de servomotor            [link_3 candidate]
            └── wrist roll (revolute, OBSERVED)
                Muneca                              [link_4 candidate]
                └── (mount UNKNOWN, not placed)
                    Gripper sub-assembly            [1 actuated DOF, OBSERVED]
                      Base de la garra + Tapa garra
                      Engranaje2 (driven) ⟷ gear mesh ⟷ Engranaje1
                      Barra1, Pinza1 / Barra2, Pinza2 (passive linkage)
```
