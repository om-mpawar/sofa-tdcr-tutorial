# Lab data

Copies of the files the tutorial's Parts 6 and 7 read, from the lab's TDCR projects (copied 2026-12-01).

| Path | What | From |
|---|---|---|
| `std6_module/std6_one_section_sym.vtk` | tetrahedral mesh of one notched module (mm) | `tdcr-twin/data/meshes/` |
| `std6_module/std6_one_section_sym.cables.json` | the module's three tendon paths | `tdcr-twin/data/cables/` |
| `std6_module/backbone_std6_1s_sym_test_g0.npz` | SOFA 25.06 results for the gravity-free test poses: tendon commands `dl`, backbones `C` at `stations` | `tdcr-twin/results/` |
| `std6_module/robot_params.json` | the module's material and geometry numbers | `tdcr-twin/tdcr/params.py` |
| `sofa_two_section_routed/` | the two-module robot's reference scene (`scene.py`, `params.json`, `cables.json`, mesh, stored results); see its own `README.md` | `sofa_two_section_routed/` |

Units: mm, kg, s (forces in mN, Young's modulus in kPa).
