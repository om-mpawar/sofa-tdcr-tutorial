# Two-module tendon-driven continuum robot: SOFA scene

A finite-element model of a printed two-module rolling-disc notched tendon-driven continuum robot (TDCR), with its
six tendons routed as on the real robot. It is meant as a reference for rebuilding the same robot in another simulator
(for example MuJoCo): every geometric, material and actuation parameter is in `params.json`, the tendon paths are in
`cables.json`, and `results/` holds what SOFA predicts for a set of demo commands.

![The five demo poses](images/poses.png)

*The five demo poses from `results/`. In module 1 each channel carries a section-1 and a section-2 wire; the image draws them slightly apart so both are visible.*

## Folder

| Path | What it is |
|---|---|
| `scene.py` | the SOFA scene: interactive in `runSofa`, or batch (`--run`) to reproduce `results/` |
| `params.json` | every parameter: geometry, material, mass, gravity, clamp, joint, tendons, solver, demo commands |
| `cables.json` | the six tendon paths, point by point, with servo (pull) point and anchor |
| `mesh/two_module.vtk` | tetrahedral mesh of the two stacked modules (legacy ASCII VTK, mm) |
| `cad/module.stl`, `cad/module.step` | one module with its six channels (y up, mm) |
| `cad/module.json` | the module's CAD parameters: notch centres, channel positions, volume, mass |
| `results/poses.csv` | per demo pose: the six commands, tip position, the six tendon tensions |
| `results/centrelines.csv` | per demo pose: the backbone centreline every 5 mm |
| `results/nodes.npz` | rest and deformed positions of every mesh node and every tendon point |
| `images/poses.png` | the demo poses rendered |

## The robot

Each module is a TPU tube 160 mm long (outer diameter 25 mm, inner 14 mm) with two families of rolling-disc notches
at 90 degrees to each other (10 + 9 notches, cut by a 30 mm disc, each leaving two 4 mm bridges). Six 1.8 mm channels
run the full length at radius 9.5 mm, every 60 degrees. Two modules are stacked: module 1 from y = 0 to 160 mm,
module 2 from 160 to 320 mm. The base of module 1 is clamped.

## Tendon routing

All six tendons start at servo points below the base (y = -10 mm) and run up the channels. Both sections use the
channels at lab 0, 120 and 240 degrees:

| Tendon | Section | Channel (lab azimuth) | From | Ends at (anchor) |
|---|---|---|---|---|
| `s1_lab000` | 1 | 0 deg | servo below the base | top of module 1, y = 155 mm |
| `s1_lab120` | 1 | 120 deg | servo below the base | top of module 1, y = 155 mm |
| `s1_lab240` | 1 | 240 deg | servo below the base | top of module 1, y = 155 mm |
| `s2_lab000` | 2 | 0 deg | servo below the base, through module 1 | top of module 2, y = 315 mm |
| `s2_lab120` | 2 | 120 deg | servo below the base, through module 1 | top of module 2, y = 315 mm |
| `s2_lab240` | 2 | 240 deg | servo below the base, through module 1 | top of module 2, y = 315 mm |

In module 1 each of these channels carries two wires: section 1's and section 2's. The channels at 60, 180 and 300
degrees are empty in a two-module robot (a four-module robot routes sections 3 and 4 through them).

**Frames.** The scene frame has the backbone along +y. Tendon names use the lab frame, with z along the backbone:
x_lab = x, y_lab = -z, z_lab = y, and azimuths measured from +x_lab towards +y_lab. So lab 120 degrees is scene
azimuth 240 degrees (`azimuth_deg` in `cables.json` is the scene azimuth; `azimuth_lab_deg` the lab one).

**How a tendon is modelled.** Each tendon is a SoftRobots `CableConstraint` through the points listed in
`cables.json`, mapped into the tetrahedra that contain them. The points sit in the channel wall on the side a pulled
tendon bears on (radius 10.55 mm, i.e. channel radius + hole radius + 0.15 mm), every 1 mm. Where a notch cuts the
channel there is no material, so those points are dropped and the tendon spans the notch as a straight chord. Every
point has been checked to lie inside the mesh.

**Actuation.** Displacement control: each command is how far the servo reels the tendon in (positive, mm) or pays it
out (negative). Tendons are pull-only (`minForce = 0`): a tendon can pull but never push, and a paid-out tendon goes
slack. Commands are in the order of `cables.json`: `s1_lab000, s1_lab120, s1_lab240, s2_lab000, s2_lab120, s2_lab240`.

## Coupling

Because section 2's tendons run through module 1, the two sections are coupled in two ways, and the demo poses come in
pairs that show each:

- **Pulling section 2 bends module 1 too.** A section-2 tendon loads every cross-section it passes, including all of
  module 1. Compare `s2_pull__s1_held` and `s2_pull__s1_slack`: only section 2 is pulled, yet module 1 bends.
- **Held tendons act back.** A tendon held at command 0 keeps its length. When module 1 bends, the path of a section-2
  tendon on the outside of the bend gets longer, so it goes taut and pulls module 2 back. Compare
  `s1_pull__s2_held` (section 2 held at 0) with `s1_pull__s2_slack` (section 2 paid out): the tip ends in a different
  place although section 1's commands are identical. The same happens to section 1's held tendons in
  `s2_pull__s1_held`.
- `s_curve` pulls section 1 towards lab 0 degrees and section 2's 120 and 240 degree tendons together (net direction
  180 degrees), so module 2 bends back the other way.

In the interactive scene, press 1 (section 1, lab 0 degrees) and then 4 (section 2, lab 0 degrees) to see the same
effects live.

## Results

| Pose | Commands (mm) | Module 1 top x, y | Tip x, y | Taut tendons (N) |
|---|---|---|---|---|
| `s1_pull__s2_held` | 8, -4, -4, 0, 0, 0 | 43.9, 148.8 | 126.9, 284.7 | s1_lab000 2.91, s2_lab120 0.81, s2_lab240 0.81 |
| `s1_pull__s2_slack` | 8, -4, -4, -8, -8, -8 | 50.0, 146.8 | 151.1, 270.7 | s1_lab000 2.38 |
| `s2_pull__s1_held` | 0, 0, 0, 12, -6, -6 | 34.0, 152.3 | 126.2, 280.1 | s1_lab120 1.32, s1_lab240 1.32, s2_lab000 2.63 |
| `s2_pull__s1_slack` | -8, -8, -8, 12, -6, -6 | 48.2, 147.8 | 160.6, 259.0 | s2_lab000 2.13 |
| `s_curve` | 10, -5, -5, -8, 14, 14 | 19.9, 150.9 | 9.1, 301.9 | s1_lab000 6.75, s2_lab120 5.41, s2_lab240 5.41 |

Tensions are in N, positions in mm (scene frame). `results/centrelines.csv` has the full centreline of each pose every
5 mm (from a rigid fit of each cross-section's nodes), which is the best quantity to compare against.

## Running it

Needs SOFA 25.06 with the SofaPython3 and SoftRobots plugins, and numpy.

```bash
runSofa -l SofaPython3 scene.py          # interactive: hold Ctrl and press 1-6 to pull, Shift+1-6 to release, 0 to reset
python scene.py --run                    # batch: re-creates results/ (a few minutes per pose)
python scene.py --run --commands my.csv  # your own commands: rows of name, d1..d6 (mm)
PARALLEL_FEM=1 python scene.py --run     # multithreaded FEM (MultiThreading plugin), same results, faster
```

Run batch mode with SOFA's Python environment (SofaPython3 and SoftRobots on `PYTHONPATH`). The scene is quasi-static with a large time step, so in the GUI each step takes a couple of seconds on a laptop: press a key, then let it run a few steps to settle (`PARALLEL_FEM=1` helps).

## Model and parameters

All values are in `params.json`. In short (units: mm, kg, s, so forces are in mN and stresses in kPa):

| Item | Value |
|---|---|
| Material | linear elastic, corotational tetrahedral FEM (`polar`), E = 56 MPa (TPU 95A, measured), Poisson 0.48 |
| Mass | 33.7 g per module, spread by volume (density 1.2046e-6 kg/mm^3 = 1204.6 kg/m^3) |
| Gravity | 9810 mm/s^2 along -y (robot upright) |
| Clamp | nodes with y in [-1, 4] mm held by stiff springs (1e8) |
| Joint | the two modules are separate bodies tied at y = 160 mm by about 4200 stiff springs (1e5 mN/mm each): effectively bonded |
| Tendons | pull-only cables, displacement-controlled, servo points at y = -10 mm |
| Solver | implicit Euler with dt = 1 s and Rayleigh damping 0.1/0.1, used as a route to the static equilibrium (the results are quasi-static, not dynamic) |
| Contact | none: notch faces do not collide, so keep bends moderate (the demo poses stay well clear) |

## Notes for rebuilding it in MuJoCo

- MuJoCo works in SI units: E = 5.6e7 Pa, density = 1204.6 kg/m^3, lengths in m, gravity 9.81 m/s^2.
- The tendons map naturally onto MuJoCo spatial tendons through sites placed along each channel (the `points` in
  `cables.json`, divided by 1000). Section 2's sites must also run through module 1, in the same channels as section
  1's: that is what creates the coupling.
- Pull-only: restrict each tendon actuator's force so that it can only shorten the tendon. A tendon that is paid out
  must be able to go slack rather than push.
- Displacement control: drive each tendon's length to (rest length - command), for example with a stiff position
  actuator on the tendon. Commands are relative to the tendon being just taut at rest.
- The notches carry almost all of the bending (a notch keeps about 1/280 of the plain tube's bending stiffness), so a
  coarse model must resolve them, or lump each notch into a compliant joint.
- Compare against `results/centrelines.csv` and the tip positions; for a fair comparison use the same gravity
  direction, clamp and commands.
