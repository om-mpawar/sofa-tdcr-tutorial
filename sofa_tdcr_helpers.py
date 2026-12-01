"""
Helpers for SOFA_FEM_TDCR_tutorial.ipynb: everything that is NOT part of the FEM pipeline itself.

    connect_sofa(root)        make a SOFA binary install importable from this Python (Windows, macOS, Linux)
    quiet()                   hide SOFA's console chatter inside a block, keep its warnings and errors
    free(root)                release a finished scene
    box_mesh, tube_mesh       structured tetrahedral meshes made with numpy (pipeline step 1, see the notebook)
    tet_volumes               signed volume of every tetrahedron
    draw_mesh                 matplotlib view of a mesh's surface edges
    centreline                backbone of a deformed TDCR (rigid fit of cross-section slabs), as tdcr-twin does it

Only numpy, matplotlib and the standard library are used, so it works on all three platforms.
"""
import ctypes
import os
import platform
import sys
from contextlib import contextmanager
from pathlib import Path

import numpy as np

SOFA_PACKAGES = ("SofaPython3", "SoftRobots", "STLIB")      # plugins whose Python packages we import


# ----------------------------------------------------------------------------------------------- connecting SOFA
def connect_sofa(root):
    """Make the SOFA install at `root` importable from the running Python, then import it.

    SOFA's Python bindings are compiled C++ libraries. Python must (1) be the version they were built for (3.12),
    (2) find the Python packages (sys.path), and (3) let the operating system find SOFA's shared libraries."""
    root = Path(root).expanduser().resolve()
    if sys.version_info[:2] != (3, 12):
        raise RuntimeError(f"SOFA's binaries are built for Python 3.12; this kernel is {sys.version.split()[0]}. "
                           "Pick a Python 3.12 kernel (see the setup table).")
    if not (root / "plugins" / "SofaPython3").is_dir():
        raise FileNotFoundError(f"No SOFA install at {root} (expected plugins/SofaPython3 inside it). "
                                "Set SOFA_ROOT to the folder you unzipped.")
    os.environ["SOFA_ROOT"] = str(root)                    # SOFA uses it to find its plugins
    for pkg in SOFA_PACKAGES:                              # (2) the Python packages
        site = root / "plugins" / pkg / "lib" / "python3" / "site-packages"
        if site.is_dir() and str(site) not in sys.path:
            sys.path.insert(0, str(site))
    system = platform.system()
    if system == "Windows":                                # (3) DLLs live in bin\ folders
        dll_dirs = [root / "bin", *sorted((root / "plugins").glob("*/bin"))]
        for d in dll_dirs:
            if d.is_dir():
                os.add_dll_directory(str(d))
        os.environ["PATH"] = os.pathsep.join([str(d) for d in dll_dirs if d.is_dir()] + [os.environ.get("PATH", "")])
    elif system == "Linux":
        # SOFA's bindings ask the system for libpython3.12.so.1.0 by name. A system Python (Ubuntu, Colab) has it on
        # the library path already; standalone builds (uv, conda, pyenv) keep it next to the interpreter, where the
        # system does not look. Loading it up front works in both cases.
        import sysconfig
        libdir, soname = sysconfig.get_config_var("LIBDIR"), sysconfig.get_config_var("INSTSONAME") or ""
        for lib in [Path(sys.base_prefix) / "lib" / "libpython3.12.so.1.0",
                    *([Path(libdir) / soname] if libdir and ".so" in soname else [])]:
            if lib.exists():
                ctypes.CDLL(str(lib), mode=ctypes.RTLD_GLOBAL)
                break
    import contextlib, io
    with contextlib.redirect_stdout(io.StringIO()):        # SofaPython3 prints a "Checking SOFA_ROOT" banner
        import Sofa, Sofa.Core, Sofa.Helper, Sofa.Simulation   # noqa: E401,F401
    return Sofa.Helper.GetVersion()


# --------------------------------------------------------------------------------------------- console messages
@contextmanager
def quiet(echo=True):
    """SOFA writes [INFO] lines for every plugin load and scene check straight to the console. Inside this block
    they are hidden (Linux, macOS; on Windows Jupyter does not show them in the notebook anyway), while warnings
    and errors are collected and printed at the end."""
    import Sofa.Helper

    kept = []

    class Keep(Sofa.Helper.MessageHandler):
        def process(self, m):
            if m["type"] in ("Warning", "Error"):
                kept.append(f"[{m['type']}] {m['sender']}: {m['message'].strip()[:300]}")

    redirect = platform.system() != "Windows"
    if redirect:
        sys.stdout.flush(); sys.stderr.flush()
        saved = os.dup(1), os.dup(2)
        null = os.open(os.devnull, os.O_WRONLY)
        os.dup2(null, 1); os.dup2(null, 2)
    try:
        with Keep():
            yield kept
    finally:
        if redirect:
            os.dup2(saved[0], 1); os.dup2(saved[1], 2)
            for fd in (*saved, null):
                os.close(fd)
        if echo:
            for line in kept:
                print(line)


def free(root):
    """Release a scene you are done with (a big FEM scene holds hundreds of MB: its factorised matrix)."""
    import gc
    import Sofa.Simulation
    Sofa.Simulation.unload(root)
    gc.collect()


# ---------------------------------------------------------------------------------------------- meshing (step 1)
# A hexahedron (cube) is cut into 6 tetrahedra that all share its main diagonal (corner 0 to corner 7). Cutting every
# cube of a grid the same way makes neighbouring cubes agree on the shared faces, so the mesh has no cracks.
# Corner numbering: v = a + 2 b + 4 c for the corner at (a, b, c) in {0, 1}^3.
_CUBE_TO_TETS = [(0, 1, 3, 7), (0, 1, 5, 7), (0, 2, 3, 7), (0, 2, 6, 7), (0, 4, 5, 7), (0, 4, 6, 7)]


def _grid_tets(n0, n1, n2, periodic1=False):
    """Tetrahedra of an n0 x n1 x n2 grid of cubes; node (i, j, k) has index i + (n0+1) (j + N1 k)."""
    N0, N1 = n0 + 1, (n1 if periodic1 else n1 + 1)
    i, j, k = np.meshgrid(np.arange(n0), np.arange(n1), np.arange(n2), indexing="ij")
    i, j, k = i.ravel(), j.ravel(), k.ravel()
    corners = np.stack([(i + a) + N0 * (((j + b) % N1) + N1 * (k + c))
                        for c in (0, 1) for b in (0, 1) for a in (0, 1)], axis=1)      # (cubes, 8)
    return corners[:, np.array(_CUBE_TO_TETS)].reshape(-1, 4)


def tet_volumes(pts, tets):
    a, b, c, d = (pts[tets[:, q]] for q in range(4))
    return np.einsum("ij,ij->i", np.cross(b - a, c - a), d - a) / 6.0


def _positive(pts, tets):
    """Swap two corners of every inverted tetrahedron so that all have positive volume."""
    tets = tets.copy()
    neg = tet_volumes(pts, tets) < 0
    tets[neg, 2], tets[neg, 3] = tets[neg, 3], tets[neg, 2].copy()
    return tets


def box_mesh(L, W, H, nx, ny, nz):
    """Beam along +x from 0 to L, cross-section W (y) x H (z) centred on the x axis. -> points (N, 3), tets (M, 4)."""
    x, y, z = np.linspace(0, L, nx + 1), np.linspace(-W / 2, W / 2, ny + 1), np.linspace(-H / 2, H / 2, nz + 1)
    Z, Y, X = np.meshgrid(z, y, x, indexing="ij")
    pts = np.c_[X.ravel(), Y.ravel(), Z.ravel()]
    return pts, _positive(pts, _grid_tets(nx, ny, nz))


def tube_mesh(r_in, r_out, length, nr=2, nt=24, ny=48):
    """Tube along +y (base at y = 0), cut into nr x nt x ny curved cubes. The azimuth wraps around."""
    r = np.linspace(r_in, r_out, nr + 1)
    th = np.linspace(0, 2 * np.pi, nt, endpoint=False)
    y = np.linspace(0, length, ny + 1)
    Y, T, R = np.meshgrid(y, th, r, indexing="ij")
    pts = np.c_[(R * np.cos(T)).ravel(), Y.ravel(), (R * np.sin(T)).ravel()]
    return pts, _positive(pts, _grid_tets(nr, nt, ny, periodic1=True))


def read_vtk(path):
    """Legacy ASCII VTK tetrahedral mesh (the lab's format) -> points (N, 3), tetrahedra (M, 4)."""
    tok = Path(path).read_text().split()
    i = tok.index("POINTS")
    n = int(tok[i + 1])
    pts = np.array(tok[i + 3:i + 3 + 3 * n], float).reshape(n, 3)
    j = tok.index("CELLS")
    m, size = int(tok[j + 1]), int(tok[j + 2])
    flat = np.array(tok[j + 3:j + 3 + size], int)
    if size == 5 * m:                                       # only tetrahedra: fast path
        cells = flat.reshape(m, 5)
        return pts, cells[cells[:, 0] == 4, 1:]
    tets, k = [], 0
    for _ in range(m):
        if flat[k] == 4:
            tets.append(flat[k + 1:k + 5])
        k += flat[k] + 1
    return pts, np.array(tets)


def surface_edges(tets):
    """Edges of the boundary triangles (faces used by exactly one tetrahedron)."""
    faces = np.sort(np.concatenate([tets[:, [0, 1, 2]], tets[:, [0, 1, 3]], tets[:, [0, 2, 3]], tets[:, [1, 2, 3]]]), 1)
    uniq, count = np.unique(faces, axis=0, return_counts=True)
    tri = uniq[count == 1]
    edges = np.sort(np.concatenate([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [0, 2]]]), 1)
    return np.unique(edges, axis=0)


def draw_mesh(ax, pts, tets, color="0.3", lw=0.3, swap_yz=False):
    """Wireframe of the mesh surface on a 3D matplotlib axis. swap_yz=True draws y (a TDCR's backbone) upwards."""
    from mpl_toolkits.mplot3d.art3d import Line3DCollection
    P = pts[:, [0, 2, 1]] if swap_yz else pts
    ax.add_collection3d(Line3DCollection(P[surface_edges(tets)], colors=color, linewidths=lw))
    used = P[np.unique(tets)]                                    # frame only the drawn elements
    lo, hi = used.min(0), used.max(0)
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect(np.maximum(hi - lo, 1e-9))                 # true proportions


def draw_cube_split(ax):
    """One cube and the 6 tetrahedra it is cut into (all share the diagonal from corner 0 to corner 7)."""
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    corners = np.array([[a, b, c] for c in (0, 1) for b in (0, 1) for a in (0, 1)], float)
    colours = ["#4C78A8", "#F58518", "#54A24B", "#E45756", "#72B7B2", "#B279A2"]
    centre = corners.mean(0)
    for tet, col in zip(_CUBE_TO_TETS, colours):
        v = corners[list(tet)]
        v = v + 0.35 * (v.mean(0) - centre)                       # pull the pieces apart to see them
        faces = [v[[0, 1, 2]], v[[0, 1, 3]], v[[0, 2, 3]], v[[1, 2, 3]]]
        ax.add_collection3d(Poly3DCollection(faces, facecolor=col, edgecolor="k", linewidths=0.4, alpha=0.75))
    ax.set_xlim(-0.2, 1.2); ax.set_ylim(-0.2, 1.2); ax.set_zlim(-0.2, 1.2); ax.set_box_aspect((1, 1, 1))


# ------------------------------------------------------------------------------------------- post-processing
def kabsch(P, Q):
    """Rotation R and translation t minimising |R P + t - Q| over the rows (a rigid fit, no reflection)."""
    mp, mq = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((P - mp).T @ (Q - mq))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, mq - R @ mp


def centreline(rest, pos, stations, half_slab=2.5):
    """Backbone of a robot whose axis is +y at rest: for every station s, the nodes within half_slab of y = s are
    fitted rigidly from rest to deformed, and the fit is applied to the axis point (0, s, 0).
    Same method as tdcr-twin's tdcr/backbones.py."""
    out = []
    for s in stations:
        idx = np.where(np.abs(rest[:, 1] - s) <= half_slab)[0]
        R, t = kabsch(rest[idx], pos[idx])
        out.append(R @ np.array([0.0, s, 0.0]) + t)
    return np.array(out)
