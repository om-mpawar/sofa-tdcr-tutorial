# Simulating soft robots with SOFA

A hands-on notebook that goes from a first SOFA scene to the lab's tendon-driven continuum robot (TDCR). No
background in mechanics is assumed: the finite element method is explained as a 9-step recipe, done once by hand in
numpy, then with SOFA components, and every step is checked against a known answer.

[![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/om-mpawar/sofa-tdcr-tutorial/blob/main/SOFA_FEM_TDCR_tutorial.ipynb)

| Part | What you do |
|---|---|
| 0 | Set up: Google Colab, or your own computer (Windows, macOS, Linux) |
| 1 | Your first SOFA scene |
| 2 | The finite element method as a recipe |
| 3 | The recipe by hand in numpy (optional) |
| 4 | The same recipe with SOFA components |
| 5 | Tendons, and a simple tendon-driven tube |
| 6 | The lab's robot module, compared with the lab's own results |
| 7 | The lab's two-module robot |
| 8 | Notes for lab members, and the 3D viewer |

## Run it

**On Google Colab:** click the badge above and run the cells in order. The first cell downloads SOFA (about a
minute), and the whole notebook runs in about 10 minutes. Colab cannot open the 3D viewer window (Part 8).

**On your own computer:** install [SOFA v26.06](https://www.sofa-framework.org/download/) and Python 3.12. Part 0 of
the notebook has the steps for each system. Then, in this folder:

```
uv venv --python 3.12 .venv
uv pip install --python .venv numpy scipy matplotlib jupyterlab
uv run --python .venv jupyter lab SOFA_FEM_TDCR_tutorial.ipynb
```

## What is here

| Path | What |
|---|---|
| `SOFA_FEM_TDCR_tutorial.ipynb` | the tutorial (saved with its outputs, so you can read it without running it) |
| `sofa_tdcr_helpers.py` | helpers the notebook imports: connecting SOFA, mesh making and drawing, backbone fitting |
| `lab_data/` | copies of the lab's robot files used in Parts 6 and 7 (see `lab_data/README.md`) |

Tested with SOFA v26.06.00 and Python 3.12.
