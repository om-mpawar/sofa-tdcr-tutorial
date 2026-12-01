"""
Two-module rolling-disc notched tendon-driven continuum robot in SOFA. Six tendons, all starting at servos below the
base: section 1's in the channels at lab 0/120/240 deg up to the top of module 1, section 2's in the same channels,
through module 1, up to the top of module 2.

Needs SOFA 25.06 with SofaPython3 and the SoftRobots plugin, and numpy. Everything else is in this folder:
params.json (every physical parameter), cables.json (tendon routing), mesh/two_module.vtk (tetrahedral mesh).

Interactive, in the SOFA GUI:
    runSofa -l SofaPython3 scene.py
    keys (hold Ctrl in runSofa): 1 2 3 pull section 1's tendons (lab 0/120/240 deg), 4 5 6 section 2's
    (same channels), 1 mm per press; Shift releases (! @ # $ % ^); 0 sets every command to zero.
    Try 1 alone, then 4 alone: pulling a section-2 tendon bends module 1 too (coupling).

Batch, to reproduce results/:
    python scene.py --run                         # the demo poses of params.json
    python scene.py --run --commands my.csv       # rows: name, d1..d6 (mm, order of cables.json)
"""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
P = json.load(open(os.path.join(HERE, "params.json")))
MESH = os.path.join(HERE, "mesh", "two_module.vtk")
CABLES = json.load(open(os.path.join(HERE, "cables.json")))["tendons"]
L_MOD = P["geometry"]["module_length_mm"]
PARALLEL_FEM = os.environ.get("PARALLEL_FEM") == "1"          # multithreaded FEM (MultiThreading plugin)


# ------------------------------------------------------------------------------------------------- mesh helpers
def read_vtk(path):
    """Legacy ASCII VTK -> points (N, 3), tetrahedra (M, 4), body offsets from the title line."""
    with open(path) as f:
        f.readline()
        title = f.readline()
    offsets = [0]
    for tok in title.split():
        if tok.startswith("offsets="):
            offsets = [int(v) for v in tok.split("=")[1].split(",")]
    tok = open(path).read().split()
    i = tok.index("POINTS")
    n = int(tok[i + 1])
    pts = np.array(tok[i + 3:i + 3 + 3 * n], float).reshape(n, 3)
    j = tok.index("CELLS")
    m, size = int(tok[j + 1]), int(tok[j + 2])
    flat = np.array(tok[j + 3:j + 3 + size], int).reshape(m, 5)
    return pts, flat[flat[:, 0] == 4, 1:], offsets


def joint_springs(pts, offsets, y_joint, band=6.0, k=3, ks=1.0e5, kd=1.0):
    """Springs tying module 1 to module 2 at the joint: each node of module 1 within `band` of y_joint to its k
    nearest nodes of module 2 in the same band (ties at the k-th distance included); rest length = initial distance."""
    idx = np.arange(len(pts))
    near = np.abs(pts[:, 1] - y_joint) < band
    low = np.where(near & (idx < offsets[1]))[0]
    up = np.where(near & (idx >= offsets[1]))[0]
    springs = []
    for i in low:
        d = np.linalg.norm(pts[up] - pts[i], axis=1)
        dk = np.sort(d)[min(k, len(d)) - 1]
        for j in up[d <= dk + 1e-9]:
            springs.append([int(i), int(j), ks, kd, float(np.linalg.norm(pts[j] - pts[i]))])
    return springs


# ------------------------------------------------------------------------------------------------------- scene
def build(root, visual=False):
    plugins = ["SoftRobots", "Sofa.Component.AnimationLoop", "Sofa.Component.Constraint.Lagrangian.Correction",
               "Sofa.Component.Constraint.Lagrangian.Solver", "Sofa.Component.Engine.Select",
               "Sofa.Component.LinearSolver.Direct", "Sofa.Component.Mapping.Linear", "Sofa.Component.Mass",
               "Sofa.Component.ODESolver.Backward", "Sofa.Component.SolidMechanics.FEM.Elastic",
               "Sofa.Component.SolidMechanics.Spring", "Sofa.Component.StateContainer", "Sofa.Component.IO.Mesh",
               "Sofa.Component.Topology.Container.Constant", "Sofa.Component.Topology.Container.Dynamic"]
    if PARALLEL_FEM:
        plugins.append("MultiThreading")
    if visual:
        plugins += ["Sofa.Component.Topology.Mapping", "Sofa.Component.Visual", "Sofa.Component.Setting",
                    "Sofa.GL.Component.Rendering3D", "Sofa.GL.Component.Shader"]
    root.addObject('RequiredPlugin', pluginName=plugins)
    if visual:
        root.addObject('DefaultVisualManagerLoop')
        root.addObject('VisualStyle', displayFlags='showVisual showBehaviorModels showInteractionForceFields')
        root.addObject('BackgroundSetting', color=[0.13, 0.15, 0.18, 1.0])
        root.addObject('LightManager')
        root.addObject('DirectionalLight', direction=[1, -0.4, 1], color=[1.0, 1.0, 1.0, 1.0])
        root.addObject('DirectionalLight', direction=[-1, -0.2, -0.6], color=[0.45, 0.5, 0.6, 1.0])
        root.addObject('InteractiveCamera', name='camera', position=[480, 220, 480], lookAt=[0, 150, 0],
                       fieldOfView=45, zNear=1.0, zFar=2000.0)
    root.gravity.value = P["gravity_mm_s2"]
    root.dt.value = P["solver"]["dt_s"]
    root.addObject('FreeMotionAnimationLoop')
    root.addObject('GenericConstraintSolver', name='constraint_solver', maxIterations=500, tolerance=1e-6,
                   computeConstraintForces=True)

    tdcr = root.addChild('TDCR')
    tdcr.addObject('EulerImplicitSolver', rayleighMass=0.1, rayleighStiffness=0.1)
    tdcr.addObject('SparseLDLSolver', name='linear_solver', template='CompressedRowSparseMatrixMat3x3d')
    tdcr.addObject('GenericConstraintCorrection', linearSolver='@linear_solver')

    body = tdcr.addChild('body')
    body.addObject('MeshVTKLoader', name='loader', filename=MESH)
    body.addObject('TetrahedronSetTopologyContainer', src='@loader', name='topo')
    body.addObject('MechanicalObject', name='dofs', template='Vec3d')
    body.addObject('MeshMatrixMass', massDensity=P["mass"]["density_kg_per_mm3"], lumping=True)
    body.addObject('ParallelTetrahedronFEMForceField' if PARALLEL_FEM else 'TetrahedronFEMForceField',
                   youngModulus=P["material"]["youngs_modulus_kPa"], poissonRatio=P["material"]["poisson_ratio"],
                   method='polar')
    body.addObject('BoxROI', name='fixBox', box=[-13, -1, -13, 13, 4, 13])
    body.addObject('RestShapeSpringsForceField', points='@fixBox.indices', stiffness=1e8)

    pts, _, offsets = read_vtk(MESH)
    body.addObject('StiffSpringForceField', name='joint', object1='@dofs', object2='@dofs',
                   spring=joint_springs(pts, offsets, L_MOD))

    cables = []
    for t in CABLES:
        node = body.addChild(t["name"])
        node.addObject('MechanicalObject', name='dofs', position=t["points"])
        node.addObject('CableConstraint', indices=list(range(len(t["points"]))), pullPoint=t["servo"],
                       value=[0.0], valueType='displacement', hasPullPoint=True, minForce=0.0,
                       drawPoints=visual, drawPullPoint=visual)
        node.addObject('BarycentricMapping', name='mapping', mapForces=False, mapMasses=False)
        cables.append(node)

    if visual:
        visu = body.addChild('visu')
        visu.addObject('TriangleSetTopologyContainer', name='surfTopo')
        visu.addObject('TriangleSetTopologyModifier')
        visu.addObject('Tetra2TriangleTopologicalMapping', input='@../topo', output='@surfTopo')
        visu.addObject('OglModel', name='visual', color=[0.85, 0.51, 0.17, 0.55])
        visu.addObject('IdentityMapping', input='@../dofs', output='@visual')
    return body, cables


def createScene(rootNode):
    """runSofa entry point: the robot, drawn, with keyboard control of the six tendons."""
    import Sofa.Core

    class Keys(Sofa.Core.Controller):
        def __init__(self, cables, step=1.0, limit=20.0):
            super().__init__()
            self.cables, self.step, self.limit = cables, step, limit

        def onKeypressedEvent(self, event):
            key = event['key']
            pull, release = "123456", "!@#$%^"
            if key in pull:
                i, d = pull.index(key), self.step
            elif key in release:
                i, d = release.index(key), -self.step
            elif key == '0':
                for c in self.cables:
                    c.CableConstraint.value = [0.0]
                return
            else:
                return
            c = self.cables[i].CableConstraint
            c.value = [float(np.clip(c.value[0] + d, -self.limit, self.limit))]
            print("commands (mm): " + "  ".join(f"{n.name.value}={n.CableConstraint.value[0]:+.0f}"
                                                for n in self.cables))

    _, cables = build(rootNode, visual=True)
    rootNode.addObject(Keys(cables))
    return rootNode


# ------------------------------------------------------------------------------------------------------- batch
def centreline(rest, pos, offsets, stations, slab=1.0):
    """Centreline point at each station s: rigid (Kabsch) fit of the rest nodes within `slab` mm of y = s to their
    deformed positions, applied to the rest centre (0, s, 0). Stations up to 160 use module 1, above it module 2."""
    idx = np.arange(len(rest))
    out = []
    for s in stations:
        body = idx < offsets[1] if s <= L_MOD else idx >= offsets[1]
        sel = body & (np.abs(rest[:, 1] - s) < slab)
        A, B = rest[sel], pos[sel]
        ca, cb = A.mean(0), B.mean(0)
        U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
        D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
        R = Vt.T @ D @ U.T
        out.append(cb + R @ (np.array([0.0, s, 0.0]) - ca))
    return np.array(out)


def run(poses, ramp=10, check=6, tol=1e-3, max_steps=400):
    import Sofa
    import Sofa.Simulation
    root = Sofa.Core.Node("root")
    body, cables = build(root)
    Sofa.Simulation.initRoot(root)
    rest = np.array(body.dofs.position.value, dtype=float)
    _, _, offsets = read_vtk(MESH)
    top = np.where(rest[:, 1] > rest[:, 1].max() - 0.5)[0]
    stations = np.arange(0.0, 2 * L_MOD + 1e-9, 5.0)
    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    prev, rows, lines, nodes = np.zeros(6), [], [], {"rest": rest.astype(np.float32)}
    for name, cmd in poses.items():
        cmd, t0 = np.asarray(cmd, float), time.time()
        last, steps, moved = rest[top].mean(0), 0, np.inf
        while steps < max_steps:
            f = min(1.0, (steps + 1) / ramp)
            for c, a0, v in zip(cables, prev, cmd):
                c.CableConstraint.value = [float(a0 + f * (v - a0))]
            Sofa.Simulation.animate(root, root.dt.value)
            steps += 1
            if steps > ramp and steps % check == 0:
                cur = np.array(body.dofs.position.value, dtype=float)[top].mean(0)
                moved, last = float(np.linalg.norm(cur - last)), cur
                if moved < tol:
                    break
        pos = np.array(body.dofs.position.value, dtype=float)
        C = centreline(rest, pos, offsets, stations)
        tension = [float(c.CableConstraint.force.value) / 1000.0 for c in cables]       # mN -> N
        rows.append([name, *cmd, *np.round(C[-1], 3), *np.round(tension, 4), steps, f"{moved:.1e}"])
        lines += [[name, s, *np.round(p, 4)] for s, p in zip(stations, C)]
        nodes[name] = pos.astype(np.float32)
        for c in cables:
            nodes[f"{name}__{c.name.value}"] = np.array(c.dofs.position.value, dtype=np.float32)
        prev = cmd
        print(f"{name:16s} {steps:5d} steps {time.time() - t0:5.0f} s  settled to {moved:.1e} mm  tip "
              f"{np.round(C[-1], 1)}  tension (N) {np.round(tension, 3)}")
    names = [t["name"] for t in CABLES]
    with open(os.path.join(HERE, "results", "poses.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["pose", *[f"cmd_{n}_mm" for n in names], "tip_x_mm", "tip_y_mm", "tip_z_mm",
                    *[f"tension_{n}_N" for n in names], "steps", "last_tip_motion_mm"])
        w.writerows(rows)
    with open(os.path.join(HERE, "results", "centrelines.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["pose", "s_mm", "x_mm", "y_mm", "z_mm"])
        w.writerows(lines)
    np.savez_compressed(os.path.join(HERE, "results", "nodes.npz"), **nodes)
    print("-> results/poses.csv, results/centrelines.csv, results/nodes.npz")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--commands", help="CSV with rows: name, d1..d6 (mm)")
    a = ap.parse_args()
    if a.run:
        if a.commands:
            poses = {r[0]: [float(v) for v in r[1:7]] for r in csv.reader(open(a.commands)) if r and r[0] != "name"}
        else:
            poses = {k: v for k, v in P["demo_poses"].items() if k != "order"}
        run(poses)
    else:
        print(__doc__)
