# Changelog

## 0.1.0 – first release

- **Reading:** ASCII DXF with `LINE`, `POINT`, `LWPOLYLINE`, `POLYLINE` (2D/3D, bulges), `ARC`,
  `CIRCLE`, `ELLIPSE`, `SPLINE` (control points, rational, fit points) and nested, scaled, rotated,
  mirrored or arrayed blocks; object coordinate systems; automatic detection of the drawing plane.
- **Join:** endpoints closer than a gap *x* are chained into polylines, with a suggested *x* (never
  so large that short pieces collapse), duplicate removal, straight continuation at T/X junctions
  and linking of `POINT` sequences.
- **Simplify:** Douglas-Peucker or Visvalingam-Whyatt, sharp-corner protection, short-segment
  merging and true arc fitting, always inside the tolerance band (exact Hausdorff check of every
  element); optional cap from a form tolerance ±t.
- **Topology:** crossings created by the simplification are fixed, crossings already in the drawing
  are kept and reported, outer outlines and holes are recognised.
- **Check:** a report card with a score from 0 to 100, plain-language checks, *show* links and
  one-click fixes.
- **Delete by hand:** select polylines in the view (click, Shift+click, Shift+drag a box) and press
  Del to leave dirt and stray pieces out of the result, the checks and the saved file; Ctrl+Z
  undoes, the report lists the deletions and restores them.
- **Export:** generic DXF R12 (polylines with arcs, or lines + arcs) for any CAD/CAM, or DXF R2010
  light polylines with the optional ezdxf library; consistent direction of closed outlines and inner
  contours first.
- Tkinter interface in five explained steps with switchable view layers (result, original, green
  tolerance band, issues), and a command line for batch use.
