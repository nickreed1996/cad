# STEP AP242 export: a named B-rep as an ISO 10303-21 file

Design note for the STEP writer in `cad/io` (M6, SPEC §11.1 and §11.3). Status: phase 1 planned.
Read SPEC §11, docs/algorithms/naming.md and the orientation conventions at the top of
src/cad/topo/body.hpp first.

## What phase 1 writes
One part: the body `build_part` returns (planes and cylinders; lines and circles) and its face
names, as an AP242 file another CAD tool opens as a solid. That is the M6 exit "STEP opens in other
CAD tools". Assemblies, PMI, colours and STEP import are later (M7, M8).

SPEC §11.3: the generative names go into the faces' `name` attribute, so a CAM or inspection tool
that shows face names shows `cable_slot.floor`, `mount[3].bore`. This costs nothing: every STEP
representation item has a name string.

## File structure (ISO 10303-21)
A STEP file is text: a header section, then a data section of numbered entity instances, one per
line, each `#<n>=<ENTITY>(<attributes>);`. References are `#<n>`, `$` is an unset optional
attribute, `*` a derived one, enumerations are `.T.` / `.F.` / `.MILLI.`, strings are in single
quotes, lists in parentheses.

    ISO-10303-21;
    HEADER;
    FILE_DESCRIPTION(('cad part'),'2;1');
    FILE_NAME('bracket','1970-01-01T00:00:00',(''),(''),'cad 0.1.0','cad','');
    FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }'));
    ENDSEC;
    DATA;
    #1=...;
    ENDSEC;
    END-ISO-10303-21;

- The time stamp is fixed at the epoch, so the same part gives the same bytes in every build and on
  every day (D-004; reproducible-build practice). A tool that needs a real date reads the file's
  modification time.
- Instances are numbered 1, 2, 3, ... in the order they are written, and every reference points to
  an instance written earlier (bottom-up). Part 21 allows forward references, but writing bottom-up
  makes the numbering a plain counter and the file easy to read top to bottom: points before the
  edges that use them, faces before the shell.
- Lines end with "\n" only. One instance per line, no wrapping.

## Text of values
- A real is written with the fewest significant digits (1 to 17) that read back as the same double
  (strtod), so 6.35 is `6.35` and not `6.3499999999999996`, and the file still holds the exact
  geometry. When 1e-4 <= |x| < 1e15 it is written in fixed notation with exactly those digits
  (`109668.881`, `0.1`, `100.`); otherwise in exponent notation (`1.E-06`, `2.5E+15`). A real always
  has a decimal point (Part 21 requires it): `3.`, never `3`. -0.0 is written `0.`.
- A string is in single quotes; a quote inside is doubled (`''`), a backslash is doubled (`\\`).
  Printable ASCII (0x20 to 0x7E) is written as is. Any other character (UTF-8 decoded to code
  points) is written in the Part 21 escape `\X2\<4 hex digits per code point>\X0\` for code points up
  to U+FFFF and `\X4\<8 hex digits>\X0\` beyond, uppercase hex, one escape per run of such
  characters. Invalid UTF-8 bytes are written as U+FFFD.
- A boolean is `.T.` or `.F.`.

## The entity subset
Geometry (each from one geometry record of the body):

| Body record | STEP |
|---|---|
| point | `CARTESIAN_POINT('',(x,y,z))` |
| unit vector | `DIRECTION('',(x,y,z))` |
| frame (Plane: origin, normal, x_dir) | `AXIS2_PLACEMENT_3D('',#origin,#normal,#x_dir)` |
| `Plane` surface | `PLANE('',#axis2)` |
| `Cylinder` surface | `CYLINDRICAL_SURFACE('',#axis2,radius)` (axis = frame.normal, ref = frame.x_dir) |
| `Line` curve | `LINE('',#origin,#v)` with `#v=VECTOR('',#dir,1.)` |
| `Circle` curve | `CIRCLE('',#axis2,radius)` |

A Plane's frame is its origin, its normal as the axis and its x_dir as the reference direction, so
the STEP plane's parametrization is the kernel's. Cylinder and Circle use their `frame` the same
way, so a circle's angle t is the STEP circle's parameter.

Topology:

| Body record | STEP |
|---|---|
| vertex | `VERTEX_POINT('',#point)` |
| edge | `EDGE_CURVE('',#v0,#v1,#curve,.T.)` |
| coedge | `ORIENTED_EDGE('',*,*,#edge_curve,.T.)`, `.F.` when the coedge is reversed |
| loop | `EDGE_LOOP('',(#oriented_edge,...))` in the loop's coedge order |
| a face's first loop | `FACE_OUTER_BOUND('',#loop,.T.)` |
| a face's other loops | `FACE_BOUND('',#loop,.T.)` |
| face | `ADVANCED_FACE('<name>',(#bound,...),#surface,.T.)`, `.F.` when the face is reversed |
| the shell | `CLOSED_SHELL('',(#face,...))` |
| the solid | `MANIFOLD_SOLID_BREP('<part name>',#shell)` |

Why each flag is what it is:
- `EDGE_CURVE` same_sense is always `.T.`: an edge runs along its curve from t0 at v0 to t1 at v1 with
  t0 < t1 (validity rule G1), which is the curve's own direction.
- `ADVANCED_FACE` same_sense is `.F.` exactly for a reversed face: the kernel's outward normal is the
  surface normal negated when the face is reversed, and STEP's face normal is the surface normal
  negated when same_sense is false. A pocket's corner (a reversed cylinder) is `.F.`.
- Every bound's orientation is `.T.`: the kernel runs every loop with the face on its left seen from
  outside along the outward normal (body.hpp), which is STEP's rule for a bound with orientation true
  on a face (the domain is on the left of the loop seen from the side the face normal points to).
- A seam edge (the vertical line of a bore) is used twice in one loop, once each way: two
  ORIENTED_EDGEs with opposite flags on the same EDGE_CURVE, which is how STEP writes a periodic
  surface's seam.
- A closed circle edge (a hole's rim) has v0 == v1: one VERTEX_POINT used as both ends.

Each geometry and vertex record is written once, however many edges or faces use it, so shared
geometry stays shared. Dead records (alive == false) are skipped. A body with a cone, sphere, torus
or ellipse is refused in phase 1 (no op makes one yet); the writer reports the first such face or
edge rather than writing a file another tool would misread.

## Product structure, units and context
A solid alone is not a part another tool opens: AP242 wraps it in the product structure. Phase 1
writes the minimal set the major readers accept:

    APPLICATION_CONTEXT('managed model based 3d engineering')
    APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2011,#ctx)
    PRODUCT_CONTEXT('',#ctx,'mechanical')
    PRODUCT('<part>','<part>','',(#product_context))
    PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#product))
    PRODUCT_DEFINITION_FORMATION('','',#product)
    PRODUCT_DEFINITION_CONTEXT('part definition',#ctx,'design')
    PRODUCT_DEFINITION('design','',#formation,#definition_context)
    PRODUCT_DEFINITION_SHAPE('','',#definition)
    (LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))
    (NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))
    (NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())
    UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(<tol>),#mm,'distance_accuracy_value','confusion accuracy')
    (GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#uncertainty))
     GLOBAL_UNIT_ASSIGNED_CONTEXT((#mm,#rad,#sr)) REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'))
    ADVANCED_BREP_SHAPE_REPRESENTATION('<part>',(#solid,#world_axis),#context)
    SHAPE_DEFINITION_REPRESENTATION(#definition_shape,#representation)

The parenthesized lines are complex instances (one instance built of several entity types, listed in
alphabetical order as Part 21 requires). Lengths are millimetres, the kernel's only unit (D-002), so
no coordinate is converted. The uncertainty is the body tolerance. `#world_axis` is an
AXIS2_PLACEMENT_3D at the origin along +Z with reference +X: readers use the representation's first
placement as the part's coordinate system.

## Determinism
The same body, names and part name give the same bytes: instances in a fixed order (the order of
the tasks' functions, then the body's index order), reals by the fixed rule above, no time stamp, no
pointer or hash anywhere.

## How it is tested
No STEP reader is in the tree (STEP import is M8), so the tests check the text:
- the value rules exactly (reals, strings, escapes);
- a stock block's whole file, exactly, worked out by hand from the rules above: 8 vertices, 12 lines,
  6 planes, 6 faces;
- the bracket's file: instance counts per entity type, every reference defined before it is used,
  each face's name and same_sense, the seam edges used once each way;
- refusal of a body with an unsupported surface or curve.
Opening the bracket in another CAD tool (FreeCAD, Onshape, Fusion) is a manual check recorded in
the task notes; it is not something CI can do without a third-party reader.

## Phase 1 tasks
1. `io/step_text.hpp`: step_real, step_string (the value rules).
2. `io/step_file.hpp`: StepFile, the instance counter and the file text (header, data, trailer).
3. `io/step_geometry.hpp`: points, directions, placements, the two surfaces and two curves.
4. The B-rep of a body with names, in two steps:
   a. `io/step_brep_edges.hpp`: the refusal of the first unsupported face, edge or shell count; the
      vertices, the curves the edges use, and the edges, with the instance numbers written.
   b. `io/step_brep.hpp`: the surfaces, loops, faces, shell and solid on top of those numbers.
5. `io/step_part.hpp`: the product structure, units and context around it: the whole file.
6. `cad export` (SPEC §10): `cad export [-o OUT] FILE`, the format from OUT's extension (.step/.stp,
   .stl, .3mf, .obj), in cli and app/cad.cpp.
