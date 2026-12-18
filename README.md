# DXF Polyline Optimizer

**A free DXF editor written in Python, for everyone: it turns fragmented DXF outlines into clean,
light polylines without ever leaving a tolerance band you control.**

Outlines exported from 3D modelers, CAM tools, mesh slicers and scanners often reach your CAD
as thousands of loose pieces: tiny `LINE`s, short arcs, splines, broken polylines, sometimes just
`POINT`s. In CAD that means heavy files and polylines you cannot offset, fillet or cut cleanly.

DXF Polyline Optimizer reads such a drawing, **joins** the pieces, **simplifies** them inside a
**guaranteed tolerance band** (with real arcs where the shape is curved) and writes a **generic DXF**
that any CAD or CAM opens.

![Main window](docs/screenshot-main.png)

*494 scrambled `LINE`s with gaps and duplicates become 4 polylines with 16 vertices and 8 true arcs.*

- **One Python file, no dependencies.** Standard library only, with a Tkinter GUI and a command line.
  The open-source [ezdxf](https://github.com/mozman/ezdxf) library is optional (only for DXF R2010
  output).
- **Generic DXF for any CAD.** The default output is DXF R12, the most widely supported DXF flavour,
  read by virtually every CAD, CAM, laser and CNC program.

---

## Features

| | |
|---|---|
| **Join** | Chains pieces whose endpoints are closer than a gap *x*. Removes duplicated edges, goes straight through T/X junctions and links `POINT` sequences into polylines. The *Suggest* button reads the gap distribution of the drawing and proposes *x* for you. |
| **Simplify** | Douglas-Peucker or Visvalingam-Whyatt, keeps sharp corners, merges short segments, and **fits true arcs** (bulges): a fillet made of 50 segments becomes one arc, and splines become arcs and lines. |
| **Tolerance guarantee** | Every output segment and arc is checked against the original with an exact Hausdorff test. The result never leaves the ±band. You can cap the band with the **form tolerance** of your drawing (±*t*): the result never moves farther than *t* from the original. |
| **Report card** | Step 4 gives the result a score from 0 to 100 (100 = ready for CAD) and lists every check in plain words: accuracy, gaps left open, crossings, very short segments, debris. Each warning has a *show* link that zooms on it and, when possible, a one-click fix ("join them", "merge them", "discard them"). |
| **Delete by hand** | Dirt on a scan or a stray piece of the export becomes a polyline of its own: click it (or Shift+drag a box around several) and press **Del**. Deleted polylines are left out of the result, of the checks and of the saved file; **Ctrl+Z** undoes, and the report lists them with a *restore* link. |
| **Topology** | Crossings that the simplification would create (two outlines closer than twice the tolerance) are detected and fixed by reducing the tolerance locally. Crossings that already exist in the drawing are kept and reported. Outer outlines and holes are recognised. |
| **Export** | DXF R12 polylines (any CAD), R12 lines + arcs (simple CAM), or DXF R2010 `LWPOLYLINE` (with ezdxf). Closed outlines get a consistent direction (outer CCW, holes CW, or the opposite) and inner contours can be written first, which is the usual cutting order. |
| **Input** | ASCII DXF R12 to R2018: `LINE`, `POINT`, `LWPOLYLINE`, `POLYLINE` (2D/3D, bulges), `ARC`, `CIRCLE`, `ELLIPSE`, `SPLINE` (control points, rational, or fit points only), and `INSERT` (nested, scaled, rotated, mirrored, arrayed blocks). Handles object coordinate systems and outlines drawn on the XZ or YZ plane. |

---

## Quick start

Requirements: **Python 3.8+** with Tkinter. Tkinter comes with the official Python installers; on
some Linux distributions it is a separate package, usually called `python3-tk`.

```bash
# just download the single file and run it
python dxf_polyline_optimizer.py                # opens the window
python dxf_polyline_optimizer.py drawing.dxf    # opens the window with a file
```

Or install it as a command:

```bash
pip install .                 # from a clone of this repository
pip install ".[r2010]"        # also installs ezdxf, for DXF R2010 output
dxf-polyline-optimizer drawing.dxf
```

Try it on the drawings in [`examples/`](examples/).

---

## How to use the window

The left panel follows the job in five steps. Every option has a tooltip, and less common options
sit under **More options**.

1. **Open.** Pick the layers to process. Layers that are off or frozen in the drawing start
   unchecked.
2. **Join.** Set the gap *x*, or press **Suggest**. The summary tells you how many polylines you got
   and how many ends are still open (red rings in the view).
3. **Simplify.** Move the slider from *precise* to *light*. The value is the half width of the
   tolerance band (±); *Show the band in the view* draws it in green around the original. If your
   drawing has a profile or form tolerance, switch on *Form tolerance limit ±* and type it: from
   then on the slider cannot go beyond it. *Detect arcs* gives the biggest saving.
4. **Check.** Read the report card. The score starts at 100 and every warning takes some points
   off. Each line says in plain words what was found:
   - *show* zooms on the place in the drawing; press it again for the next one;
   - the blue link next to it fixes the problem in one click (for example *join them* raises the
     gap x of step 2 just enough).
5. **Export.** Choose the format and the outline direction, then **Save optimized DXF…**

![Report card](docs/screenshot-check.png)

*The gap x was set too small on purpose: the report finds the 442 gaps, shows them one by one and
offers to join them in one click.*

The drawing area has **layers** that you switch on only when you need them. By default only the
result and the issues are on.

| Layer | Shows |
|---|---|
| **Result** | The simplified polylines: blue = straight segments, orange = arcs. You can also colour them by distance from the original: blue = on the original, orange = at the edge of the tolerance band. |
| **Original** | The joined input, dashed. |
| **Tolerance band** | The ± band around the original (green) and the point of largest distance: the result never leaves it. The same switch is in step 3. When the band is thinner than a pixel, switching it on zooms on the point of largest distance. |
| **Issues** | Red ring = open end, red cross = crossing not fixed, yellow diamond = crossing that is already in the drawing. |

*show* on the **Accuracy** check also draws the green ± band and zooms on the point of largest
distance, together with the dashed original.

![Accuracy check: the tolerance band around the original](docs/screenshot-compare.png)

*"show" on the Accuracy check: a freeform outline of 6,000 lines became 35 vertices (27 arcs). The
dashed original sits in the middle of the green ±0.5 band and the result never leaves it.*

Click a polyline to inspect it (vertices before → after, arcs, length, area, maximum distance).
Mouse wheel = zoom, drag = pan, double click or `F` = fit, `Esc` = back to the normal view.

### Deleting spurious polylines

Dirt on a scanned or measured profile, or a stray piece of the export, ends up as a polyline of
its own and spoils the checks. Remove it by hand:

- click it to select it; **Shift+click** adds or removes more, **Shift+drag** a box selects every
  polyline lying completely inside it;
- press **Del** (or Backspace): the polylines disappear from the result, from the checks of step 4
  and from the saved file;
- **Ctrl+Z** undoes the last deletion. Step 4 lists what was deleted: *show* draws it dashed red,
  *restore them* brings everything back.

A deletion stays when you change the tolerance or the gap x. It is undone only if the piece
becomes part of a larger polyline (for example after raising x).

![Specks of dirt selected for deletion](docs/screenshot-delete.png)

*`examples/profile_with_dirt.dxf`: a measured profile of 2,400 lines with five specks of dirt. The
checks cannot tell dirt from a real hole (score 100, but "3 outer outlines, 2 holes"). Five
Shift+drag boxes select the specks; Del removes them, and the result is one clean outline.*

---

## Command line

Without `-o` the window opens. With `-o` the file is processed in batch mode:

```bash
python dxf_polyline_optimizer.py part.dxf -o part_light.dxf --tol 0.02
python dxf_polyline_optimizer.py part.dxf -o part_light.dxf --limit 0.05         # form tolerance ±0.05
python dxf_polyline_optimizer.py scan.dxf -o scan.dxf --join 0.05 --format r12lines --orient outer-cw
```

```text
$ python dxf_polyline_optimizer.py examples/fragmented_part.dxf -o part_light.dxf --limit 0.05
Join gap chosen automatically: 886 endpoints with gaps ≤ 0.002462, next distance 2.454. Suggested x = 0.004923.
DXF Polyline Optimizer 0.1.0
  Read      494 entities {'LINE': 494}
  Join      x = 0.004923: 494 elements -> 4 polylines (3 closed, 1 open), 2 open ends, 25 duplicates removed, ...
  Simplify  ±0.01389: 470 -> 16 vertices (-96.6%), 8 arcs
  Check     max deviation 0.0116, form tolerance ±0.05: OK
  Topology  1 outer + 2 holes, 0 crossings fixed, 4 crossings already in the drawing

Quality score 92/100 – Ready for CAD
  [WARN] Crossings in the drawing (-8): 4 crossings are already in the original drawing and were kept. ...
  [ OK ] Accuracy: Never more than 0.01293 away from the original drawing: inside the form tolerance ±0.05.
  [ OK ] No gaps: 1 open polyline with ends far from any other end: it looks intentional (a centre line, a single edge).
  [ OK ] Crossings: Simplifying created no crossings.
  [ OK ] Short segments: No segment is shorter than 0.01389.
  [INFO] Result: 470 → 16 vertices (−96.6%), 8 arcs. 1 outer outline, 2 holes, 1 open polyline.

  Written   part_light.dxf (r12) in 0.03 s
```

| Option | Meaning |
|---|---|
| `--join X` | Join endpoints closer than X (default: suggested automatically) |
| `--tol E` | Tolerance band ±E (default: 1/10,000 of the drawing size) |
| `--limit T` | Form tolerance ±T: the result never deviates more than T from the original |
| `--method dp\|vw\|none` | Simplification method |
| `--corner DEG` | Keep corners sharper than DEG degrees (0 = off, default 30) |
| `--min-seg L` | Merge segments shorter than L, only where the band allows it |
| `--no-arcs`, `--max-radius R` | Disable arc fitting / largest arc radius |
| `--no-fix-crossings` | Do not fix crossings created by the simplification |
| `--layers A,B` / `--mix-layers` | Layers to process / allow joining across layers |
| `--points near\|file`, `--no-points` | How `POINT` entities are linked |
| `--min-fragment L` | Discard polylines shorter than L |
| `--plane auto\|xy\|xz\|yz`, `--sampling S` | Projection plane / chord error used to read curves |
| `--format r12\|r12lines\|r2010` | Output flavour (R2010 needs ezdxf) |
| `--orient outer-ccw\|outer-cw\|keep`, `--no-inner-first` | Direction and order of closed outlines |
| `--out-layer NAME`, `--reference` | Write everything on one layer / also write the original on `ORIGINAL_REFERENCE` |

---

## About the output

- **DXF R12 polylines** are 2D `POLYLINE`s with bulges.
  - Many CAD programs turn them into light polylines (`LWPOLYLINE`) when they open the file, or
    offer a command to convert them.
  - Layer names are made R12-safe: uppercase letters, digits, `$`, `_` and `-`, at most 31
    characters.
- **R12 lines + arcs** is meant for CAM software that does not understand bulges.
- **R2010** writes native `LWPOLYLINE`s, keeps the original layer names and stores the drawing units.
  It needs the optional ezdxf library: `pip install ezdxf`.
- Lengths are always in drawing units. The 3D outline is projected on the detected plane and
  written on XY.

---

## How it works

1. **Reading.**
   - A small ASCII DXF parser implements the object coordinate system (arbitrary axis algorithm),
     block transformations, bulges, ellipses and NURBS evaluation (De Boor).
   - Splines given only by fit points use the usual CAD convention: a cubic with chord-length
     parametrisation and natural or given end tangents.
   - Curves are sampled with a chord error of 1/100,000 of the drawing size.
2. **Joining.**
   - Endpoints are clustered with a spatial grid and union-find, then duplicated edges are removed.
   - Where three or more pieces meet, the straightest continuations are paired.
   - `POINT`s are chained nearest-neighbour, with a small penalty for turning.
   - The suggested gap looks for the largest jump in the distribution of the gaps between free
     endpoints.
3. **Simplifying.**
   - Output vertices are always original points.
   - Douglas-Peucker or Visvalingam-Whyatt run between protected vertices (endpoints and sharp
     corners, found with a windowed turning angle).
   - Arcs are fitted greedily on the kept vertices: a three-point circle, refined by a
     golden-section search on the sagitta with both endpoints fixed.
   - A polish pass slides line/arc transitions to drop vertices.
   - Every element is verified exactly:
     - **lines:** distance of every original point to the chord;
     - **arcs:** radial error of every point, inward dip of every original chord, and monotone
       angular coverage.
4. **Topology.**
   - Result segments go into a grid and are tested for proper crossings.
   - A crossing counts as *existing* when the original outlines also cross, touch or end near it.
     Otherwise it is *new*, and the elements involved are re-simplified with half their tolerance
     until the crossing disappears.
   - Nesting depth (outer, hole, island) comes from containment tests. Direction and cut order are
     applied at export.
5. **Report card.** The score starts at 100. Points are taken off for:

   | Problem | Points |
   |---|---|
   | Accuracy beyond the form tolerance (simplification plus endpoint snapping) | 40 |
   | Crossings created by simplifying that are left | 30 |
   | Gaps between polyline ends that were not joined | 5 each, max 30 |
   | Crossings already in the drawing | 2 each, max 10 |
   | Segments shorter than the tolerance | 1 each, max 10 |
   | Polylines shorter than 0.5 % of the drawing size (debris) | 2 each, max 10 |

   An end counts as a gap when another end is closer than 1 % of the drawing size. Ends far from
   everything are treated as intentional (centre lines, single edges). The labels are: 90 or more
   = ready for CAD, 70–89 = usable but read the warnings, below 70 = needs attention.

Measured on the examples (pure Python, one core):

| Input | Result |
|---|---|
| 494 fragmented `LINE`s, ±0.01 | 16 vertices (8 arcs), under 0.1 s in total |
| 6,000-line freeform outline, ±0.01 | 119 vertices (116 arcs), 0.3 s in total |
| 60,000-line outline (10 MB DXF), ±0.01 | 119 vertices (117 arcs): 1.6 s to read, 0.9 s to join, 1.1 s to simplify |

---

## Tests

```bash
python -m unittest discover -s tests      # standard library only; pytest works too
```

The suite checks the reader against analytic geometry (arcs in mirrored coordinate systems, blocks,
splines, ellipses, bulges). It re-measures the tolerance band of every result with an independent
sampled Hausdorff distance, and covers crossing repair, nesting, direction, cut order, the report
card and the command line. If ezdxf is installed, a few extra tests use it as an independent reader
to cross-check the geometry and to audit the files written; otherwise they are skipped.

The example drawings are generated by `python tools/make_examples.py examples` (standard library
only).

---

## Limits and ideas

- Binary DXF is not read (export as ASCII DXF). Surfaces and solids (`3DFACE`, `MESH`, `3DSOLID`,
  `REGION`, `BODY`), hatches, texts and dimensions are skipped and listed in step 1.
- Consecutive arcs are not forced to be tangent: each arc is fitted inside the band independently.
  Tangent-continuous biarcs (G1) for smoother CNC motion would be a nice addition.
- Other ideas: holes on their own layer, kerf offset, drag and drop, a translated interface.

Contributions are welcome.

## License

[MIT](LICENSE)
