FeatureScript 3095;
import(path : "onshape/std/common.fs", version : "3095.0");
import(path : "onshape/std/geometry.fs", version : "3095.0");

// Cessna 400 Corvalis-style LOW WING for the GreenTech RC plane. Companion to the "Cessna Fuselage" feature.
// Matches the fuselage interface exactly (same global axes: Y aft, Z up, X right, thrust line at Z = 0):
//  - root chord from station 260 to 460; bolts onto the 4 x M4 pads at stations 280 / 430 (Y = -202.5 / -52.5), x = +/-30
//  - centre section is recessed into the fuselage pocket with a FLAT BOTTOM on the belly plane (Z = -58): the fuselage belly
//    is open over the wing, so the belly runs flat from the cowl to the tail cone
//  - carbon-tube spars (2 off, 8 mm default) staggered so they overlap through the center section
//
// Aerodynamics (sized for the 1220 mm span / 200 mm root chord in the Master tab):
//  - NACA 2414 root -> NACA 2411 tip (semi-symmetric, Cessna-style; thick root for the printed structure)
//  - taper ratio 0.6 (120 mm tip), 35%-chord line unswept (Corvalis-like swept LE, nearly straight TE)
//  - 4 deg dihedral from the fuselage side, +2 deg incidence at the root, 2 deg washout to the tip
//  - ailerons on the outer 45% of each panel, 25% chord, 1 mm hinge gap (tape hinge on top)
//
// Structure (single 0.5 mm skin, printed in 7 pieces that fit a ~200 mm bed):
//  - center section (120 wide, flat top) + 3 panels per side (~183 mm each), joints at the ribs
//  - ribs only at the print joints + one at the aileron bay, all open frames; spar tube through every rib; 6 mm wire hole at 55% chord
//  - SG90 aileron servo pocket under panel 2, solid main-gear block at x = +/-140 with a 3.2 mm wire hole
//  - trailing edge solid aft of ~95% chord (and aft of 73% in the aileron bay) so the thin TE prints
//  - weight: 0.5 mm single skin (print in LW-PLA), 0.5 mm ribs with two rectangular lightening holes each, 1 mm joint ribs,
//    cavities to 94..97% chord, thin-tube gear hard points; the carbon spars carry the bending
//  - criss-cross bracing: two X-braces per wing half (root piece, middle piece), 0.4 mm walls skin to skin, vertical when printed
//  - rounded semi-elliptical wingtip, faired to 40% thickness and swept up (default 8 mm) at the extreme tip like the Corvalis;
//    ailerons end inboard of it

const PI_ = 3.14159265358979;

function makeBox(context is Context, id is Id, xa, xb, ya, yb, za, zb) returns Query
{
    fCuboid(context, id, {
                "corner1" : vector(min(xa, xb), min(ya, yb), min(za, zb)) * millimeter,
                "corner2" : vector(max(xa, xb), max(ya, yb), max(za, zb)) * millimeter
            });
    return qCreatedBy(id, EntityType.BODY);
}

// Copy solidQ and keep only the part inside toolQ (toolQ is consumed). Returns the new piece.
function insidePiece(context is Context, id is Id, solidQ is Query, toolQ is Query, allQ is Query) returns Query
{
    const before = evaluateQuery(context, allQ);
    opPattern(context, id + "copy", {
                "entities" : solidQ,
                "transforms" : [identityTransform()],
                "instanceNames" : ["c"]
            });
    const copyQ = qCreatedBy(id + "copy", EntityType.BODY);
    opBoolean(context, id + "int", {
                "tools" : qUnion([copyQ, toolQ]),
                "operationType" : BooleanOperationType.INTERSECTION
            });
    return qUnion(evaluateQuery(context, qSubtraction(allQ, qUnion(before))));
}

// ---------- NACA 4-digit section in the chord frame: vector(s, y) in mm, TE-upper -> LE -> TE-lower (CCW) ----------
function nacaPoints(m, p, t, c, teHalf, n) returns array
{
    var upper = [];
    var lower = [];
    for (var i = 0; i <= n; i += 1)
    {
        const x = 0.5 * (1 - cos((PI_ * i / n) * radian));
        const yt = 5 * t * (0.2969 * sqrt(x) - 0.1260 * x - 0.3516 * x ^ 2 + 0.2843 * x ^ 3 - 0.1015 * x ^ 4) + x * (teHalf / c);
        var yc = 0;
        var dyc = 0;
        if (x < p)
        {
            yc = m / p ^ 2 * (2 * p * x - x ^ 2);
            dyc = 2 * m / p ^ 2 * (p - x);
        }
        else
        {
            yc = m / (1 - p) ^ 2 * ((1 - 2 * p) + 2 * p * x - x ^ 2);
            dyc = 2 * m / (1 - p) ^ 2 * (p - x);
        }
        const th = atan(dyc);
        upper = append(upper, vector((x - yt * sin(th)) * c, (yc + yt * cos(th)) * c));
        lower = append(lower, vector((x + yt * sin(th)) * c, (yc - yt * cos(th)) * c));
    }
    var pts = [];
    for (var i = n; i >= 1; i -= 1)
    {
        pts = append(pts, upper[i]);
    }
    for (var i = 0; i <= n; i += 1)
    {
        pts = append(pts, lower[i]);
    }
    return pts;
}

// camber-line height (mm) at chord fraction f
function camberAt(sec is map, f) returns number
{
    const m = 0.02;
    const p = 0.4;
    var yc = 0;
    if (f < p)
        yc = m / p ^ 2 * (2 * p * f - f ^ 2);
    else
        yc = m / (1 - p) ^ 2 * ((1 - 2 * p) + 2 * p * f - f ^ 2);
    return yc * sec.c;
}

// lower-surface height (mm, negative) at chord fraction f
function lowerAt(sec is map, f) returns number
{
    const yt = 5 * sec.t * (0.2969 * sqrt(f) - 0.1260 * f - 0.3516 * f ^ 2 + 0.2843 * f ^ 3 - 0.1015 * f ^ 4) + f * (0.3 / sec.c);
    return camberAt(sec, f) - yt * sec.c;
}

// upper-surface height (mm) at chord fraction f
function upperAt(sec is map, f) returns number
{
    const yt = 5 * sec.t * (0.2969 * sqrt(f) - 0.1260 * f - 0.3516 * f ^ 2 + 0.2843 * f ^ 3 - 0.1015 * f ^ 4) + f * (0.3 / sec.c);
    return camberAt(sec, f) + yt * sec.c;
}

// Inward offset of a CCW closed polyline by d (mm)
function offsetLoop(pts is array, d) returns array
{
    const n = size(pts);
    var out = [];
    for (var i = 0; i < n; i += 1)
    {
        const a = pts[max(i - 1, 0)];
        const b = pts[min(i + 1, n - 1)];
        var tv = b - a;
        const len = sqrt(tv[0] ^ 2 + tv[1] ^ 2);
        tv = tv / len;
        out = append(out, pts[i] + vector(-tv[1], tv[0]) * d);
    }
    return out;
}

// Point on segment a-b where s equals whichever bound (lo or hi) is crossed
function crossing(a is Vector, b is Vector, lo, hi) returns Vector
{
    const sa = a[0];
    const sb = b[0];
    const outS = (sa >= lo && sa <= hi) ? sb : sa;
    const bound = outS > hi ? hi : lo;
    return a + (b - a) * ((bound - sa) / (sb - sa));
}

// Runs of consecutive points with lo <= s <= hi, with exact end points interpolated on the bounds
function clipRuns(pts is array, lo, hi) returns array
{
    var runs = [];
    var cur = [];
    var inside = false;
    const n = size(pts);
    for (var i = 0; i < n; i += 1)
    {
        const s = pts[i][0];
        const isIn = s >= lo && s <= hi;
        if (isIn && !inside)
        {
            if (i > 0)
                cur = append(cur, crossing(pts[i - 1], pts[i], lo, hi));
            cur = append(cur, pts[i]);
            inside = true;
        }
        else if (isIn)
        {
            cur = append(cur, pts[i]);
        }
        else if (inside)
        {
            cur = append(cur, crossing(pts[i - 1], pts[i], lo, hi));
            runs = append(runs, cur);
            cur = [];
            inside = false;
        }
    }
    if (inside)
        runs = append(runs, cur);
    return runs;
}

// Section description: x (station, mm, unsigned), c (chord), yLE (global Y of the LE), zPiv (global Z of the 30% chord point),
// ang (incidence, angle), t (thickness fraction)
function secLerp(a is map, b is map, x) returns map
{
    const f = (x - a.x) / (b.x - a.x);
    return {
            "x" : x,
            "c" : a.c + (b.c - a.c) * f,
            "yLE" : a.yLE + (b.yLE - a.yLE) * f,
            "zPiv" : a.zPiv + (b.zPiv - a.zPiv) * f,
            "ang" : a.ang + (b.ang - a.ang) * f,
            "t" : a.t + (b.t - a.t) * f
        };
}

// chord-frame point (s, y) in mm -> sketch point (u = global Y, v = global Z) in mm, rotated nose-up by sec.ang about the 30% chord point
function toSketch(sec is map, p is Vector) returns Vector
{
    const dY = p[0] - 0.3 * sec.c;
    const dZ = p[1];
    const cs = cos(sec.ang);
    const sn = sin(sec.ang);
    return vector(sec.yLE + 0.3 * sec.c + dY * cs + dZ * sn, sec.zPiv - dY * sn + dZ * cs);
}

// 3-D point (mm, unitless) at chord fraction f, height dz above the chord line, at signed station xs
function pt3(sec is map, xs, f, dz) returns Vector
{
    const q = toSketch(sec, vector(f * sec.c, dz));
    return vector(xs, q[0], q[1]);
}

function outerPts(sec is map) returns array
{
    return nacaPoints(0.02, 0.4, sec.t, sec.c, 0.3, 36);
}

// Sketch items for the outer airfoil: one spline + the blunt TE line
function outerItems(sec is map) returns array
{
    const raw = outerPts(sec);
    var pts = [];
    for (var p in raw)
    {
        pts = append(pts, toSketch(sec, p));
    }
    return [{ "kind" : "spline", "pts" : pts }, { "kind" : "line", "pts" : [pts[size(pts) - 1], pts[0]] }];
}

// Sketch items for the cavity: skin offset by wall, kept between chord fractions lo..hi
function innerItems(sec is map, wall, lo, hi) returns array
{
    const raw = offsetLoop(outerPts(sec), wall);
    const runs = clipRuns(raw, lo * sec.c, hi * sec.c);
    var items = [];
    var sk = [];
    for (var r in runs)
    {
        var pts = [];
        for (var p in r)
        {
            pts = append(pts, toSketch(sec, p));
        }
        sk = append(sk, pts);
    }
    if (size(sk) == 1)
    {
        items = append(items, { "kind" : "spline", "pts" : sk[0] });
        items = append(items, { "kind" : "line", "pts" : [sk[0][size(sk[0]) - 1], sk[0][0]] });
    }
    else
    {
        items = append(items, { "kind" : "spline", "pts" : sk[0] });
        items = append(items, { "kind" : "line", "pts" : [sk[0][size(sk[0]) - 1], sk[1][0]] });
        items = append(items, { "kind" : "spline", "pts" : sk[1] });
        items = append(items, { "kind" : "line", "pts" : [sk[1][size(sk[1]) - 1], sk[0][0]] });
    }
    return items;
}

// Draw a closed profile on the plane x = xs (sketch u = global Y, v = global Z)
function drawProfile(context is Context, id is Id, xs, items is array) returns Query
{
    const sk = newSketchOnPlane(context, id, {
            "sketchPlane" : plane(vector(xs, 0, 0) * millimeter, vector(1, 0, 0), vector(0, 1, 0))
        });
    var k = 0;
    for (var it in items)
    {
        var pts = [];
        for (var p in it.pts)
        {
            pts = append(pts, vector(p[0], p[1]) * millimeter);
        }
        if (it.kind == "spline")
            skFitSpline(sk, "e" ~ k, { "points" : pts });
        else
            skLineSegment(sk, "e" ~ k, { "start" : pts[0], "end" : pts[1] });
        k += 1;
    }
    skSolve(sk);
    return qSketchRegion(id);
}

function loftTwo(context is Context, id is Id, qa is Query, qb is Query) returns Query
{
    opLoft(context, id, {
                "profileSubqueries" : [qa, qb],
                "bodyType" : ToolBodyType.SOLID
            });
    return qCreatedBy(id, EntityType.BODY);
}

function loftMany(context is Context, id is Id, profiles is array) returns Query
{
    opLoft(context, id, {
                "profileSubqueries" : profiles,
                "bodyType" : ToolBodyType.SOLID
            });
    return qCreatedBy(id, EntityType.BODY);
}

// copy of a section raised by dz (mm)
function raised(sec is map, dz) returns map
{
    return mergeMaps(sec, { "zPiv" : sec.zPiv + dz });
}

function cylinderBetween(context is Context, id is Id, a is Vector, b is Vector, r) returns Query
{
    fCylinder(context, id, {
                "bottomCenter" : a * millimeter,
                "topCenter" : b * millimeter,
                "radius" : r * millimeter
            });
    return qCreatedBy(id, EntityType.BODY);
}

// Nov 21: SHARP RAKED TIP (the user wanted it pointed, not rounded). Everything ahead of a straight line from the leading edge at
// x = halfSpan - tipLen back to a 3 mm-wide point at the trailing edge at halfSpan is cut away, plus everything past halfSpan.
// (d: inset, kept for the old call signature)
function tipCorners(context is Context, id is Id, s, root is map, tip is map, halfSpan, tipLen, d) returns Query
{
    const xt = halfSpan - tipLen;
    const st = secLerp(root, tip, xt);
    const yle = pt3(st, 0, 0, 0)[1] + d;
    const yteT = pt3(tip, 0, 1, 0)[1];
    const yp = yteT - 3 - d; // the point: 3 mm of chord left at the very tip so it prints
    const topPlane = plane(vector(0, 0, -200) * millimeter, vector(0, 0, 1), vector(1, 0, 0));
    const far = yle - 60;
    const xe = halfSpan - 0.5; // stop 0.5 mm short of the loft end face (no coincident faces)
    const pts = [vector(s * (xt - 0.5), far), vector(s * (xt - 0.5), yle - 0.01), vector(s * xe, yp), vector(s * xe, yteT + 60),
            vector(s * (halfSpan + 30), yteT + 60), vector(s * (halfSpan + 30), far)];
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : topPlane });
    for (var i = 0; i < size(pts); i += 1)
        skLineSegment(sk, "l" ~ i, { "start" : pts[i] * millimeter, "end" : pts[(i + 1) % size(pts)] * millimeter });
    skSolve(sk);
    opExtrude(context, id + "ex", {
                "entities" : qSketchRegion(id + "sk"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : 300 * millimeter
            });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

// Thin vertical wall (thickness t) between plan points p1 and p2 (mm, global X/Y), extruded through the wing height
function wallPrism(context is Context, id is Id, p1 is Vector, p2 is Vector, t) returns Query
{
    const d = p2 - p1;
    const len = sqrt(d[0] ^ 2 + d[1] ^ 2);
    const n = vector(-d[1], d[0]) / len * (t / 2);
    const c = [p1 + n, p2 + n, p2 - n, p1 - n];
    const pl = plane(vector(0, 0, -200) * millimeter, vector(0, 0, 1), vector(1, 0, 0));
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : pl });
    for (var i = 0; i < 4; i += 1)
    {
        skLineSegment(sk, "l" ~ i, { "start" : c[i] * millimeter, "end" : c[(i + 1) % 4] * millimeter });
    }
    skSolve(sk);
    opExtrude(context, id + "ex", {
                "entities" : qSketchRegion(id + "sk"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : 300 * millimeter
            });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

// Triangular prism from three plan points (mm, global X/Y) between heights z0 and z1
function triPrismZ(context is Context, id is Id, a is Vector, b is Vector, c is Vector, z0, z1) returns Query
{
    const pl = plane(vector(0, 0, z0) * millimeter, vector(0, 0, 1), vector(1, 0, 0));
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : pl });
    const pts = [a, b, c];
    for (var i = 0; i < 3; i += 1)
    {
        skLineSegment(sk, "l" ~ i, { "start" : pts[i] * millimeter, "end" : pts[(i + 1) % 3] * millimeter });
    }
    skSolve(sk);
    opExtrude(context, id + "ex", {
                "entities" : qSketchRegion(id + "sk"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : (z1 - z0) * millimeter
            });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

// Nov 20: prism from (x, z) points (mm), extruded along +Y from y0 to y1
// Nov 21 v6: closed polygon sketch on the plane y = y0 (u = X, v = Z), returns its region (for lofts)
function polySketchY(context is Context, id is Id, pts is array, y0) returns Query
{
    const sk = newSketchOnPlane(context, id, { "sketchPlane" : plane(vector(0, y0, 0) * millimeter, vector(0, -1, 0), vector(1, 0, 0)) });
    for (var i = 0; i < size(pts); i += 1)
        skLineSegment(sk, "l" ~ i, { "start" : pts[i] * millimeter, "end" : pts[(i + 1) % size(pts)] * millimeter });
    skSolve(sk);
    return qSketchRegion(id);
}

function prismY(context is Context, id is Id, pts is array, y0, y1) returns Query
{
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : plane(vector(0, y0, 0) * millimeter, vector(0, -1, 0), vector(1, 0, 0)) }); // u = X, v = Z
    for (var i = 0; i < size(pts); i += 1)
    {
        skLineSegment(sk, "l" ~ i, { "start" : pts[i] * millimeter, "end" : pts[(i + 1) % size(pts)] * millimeter });
    }
    skSolve(sk);
    opExtrude(context, id + "ex", {
                "entities" : qSketchRegion(id + "sk"),
                "direction" : vector(0, 1, 0),
                "endBound" : BoundingType.BLIND,
                "endDepth" : (y1 - y0) * millimeter
            });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

// Nov 22: prism from (y, z) points (mm), extruded along +X from x0 to x1
function prismX(context is Context, id is Id, pts is array, x0, x1) returns Query
{
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : plane(vector(x0, 0, 0) * millimeter, vector(1, 0, 0), vector(0, 1, 0)) }); // u = Y, v = Z
    for (var i = 0; i < size(pts); i += 1)
        skLineSegment(sk, "l" ~ i, { "start" : pts[i] * millimeter, "end" : pts[(i + 1) % size(pts)] * millimeter });
    skSolve(sk);
    opExtrude(context, id + "ex", { "entities" : qSketchRegion(id + "sk"), "direction" : vector(1, 0, 0), "endBound" : BoundingType.BLIND, "endDepth" : (x1 - x0) * millimeter });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

// Nov 21: prism from plan (x, y) points (mm) between heights z0 and z1
function polyPrismZ(context is Context, id is Id, pts is array, z0, z1) returns Query
{
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : plane(vector(0, 0, z0) * millimeter, vector(0, 0, 1), vector(1, 0, 0)) });
    for (var i = 0; i < size(pts); i += 1)
        skLineSegment(sk, "l" ~ i, { "start" : pts[i] * millimeter, "end" : pts[(i + 1) % size(pts)] * millimeter });
    skSolve(sk);
    opExtrude(context, id + "ex", { "entities" : qSketchRegion(id + "sk"), "direction" : vector(0, 0, 1), "endBound" : BoundingType.BLIND, "endDepth" : (z1 - z0) * millimeter });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

// Nov 20: axis-aligned box rotated by `ang` about the Y-direction line through (px, pz)
function tiltedBox(context is Context, id is Id, xa, xb, ya, yb, za, zb, px, pz, ang) returns Query
{
    const q = makeBox(context, id, xa, xb, ya, yb, za, zb);
    opTransform(context, id + "rot", { "bodies" : q, "transform" : rotationAround(line(vector(px, 0, pz) * millimeter, vector(0, 1, 0)), ang) });
    return q;
}

// ---------- Printed pin hinge ----------
// Polygon prism along the hinge axis: points are (aft, up) offsets (mm) from the axis, lofted between the axis stations
// s0 and s1 (mm from `a`). `aft` / `up` are unit vectors (aft = +Y, up = thickness direction of the surface).
function axisPrism(context is Context, id is Id, a is Vector, n is Vector, aft is Vector, up is Vector, s0, s1, pts is array) returns Query
{
    const aftP = normalize(aft - n * dot(aft, n));
    const sgn = dot(cross(n, aftP), up) > 0 ? 1 : -1;
    var profiles = [];
    const ss = [s0, s1];
    for (var k = 0; k < 2; k += 1)
    {
        const o = a + n * ss[k];
        const sk = newSketchOnPlane(context, id + ("sk" ~ k), { "sketchPlane" : plane(o * millimeter, n, aftP) });
        for (var i = 0; i < size(pts); i += 1)
        {
            const p = pts[i];
            const q = pts[(i + 1) % size(pts)];
            skLineSegment(sk, "l" ~ i, { "start" : vector(p[0], sgn * p[1]) * millimeter, "end" : vector(q[0], sgn * q[1]) * millimeter });
        }
        skSolve(sk);
        profiles = append(profiles, qSketchRegion(id + ("sk" ~ k)));
    }
    opLoft(context, id + "loft", { "profileSubqueries" : profiles, "bodyType" : ToolBodyType.SOLID });
    opDeleteBodies(context, id + "delSk", { "entities" : qUnion([qCreatedBy(id + "sk0", EntityType.BODY), qCreatedBy(id + "sk1", EntityType.BODY)]) });
    return qCreatedBy(id + "loft", EntityType.BODY);
}

// 45-degree teardrop addition for a horizontal round feature of radius r: the two tangent points at 45 degrees and a flat
// truncated at `tr` from the axis (dir = -1 points down, +1 up); as (aft, up) polygon points.
function tearPoly(r, tr, dir) returns array
{
    const t = r * 0.7071;
    const f = (r / 0.7071 - tr); // half width of the flat
    return [[-t, dir * t], [t, dir * t], [f, dir * tr], [-f, dir * tr]];
}

// Pin hinge along the straight axis a -> b (global mm) between fixedQ and movQ (the moving surface lies aft of the axis).
//   starts: axial distances (from a) where each knuckle PAIR starts (fixed knuckle, then moving knuckle), kLen = knuckle length,
//   rK / rCut / rPin = knuckle, clearance-cut and pin-hole radii; 0.4 mm axial gap between neighbouring knuckles.
//   leAft0 / leAft1: aft offset of the moving surface's leading face from the axis at s = 0 and at s = |b - a| (negative =
//   the axis is inside the surface); the leading edge gets a 25-degree bevel above / below |up| = 1 so the surface swings +/-25.
//   neck0 / neck1: if > 0, each fixed knuckle gets a 3 mm tall neck reaching this far forward of the axis (ties it to the fixed part).
//   tear: true = the moving surface prints lying flat: its knuckles get a truncated teardrop underside and its clearance cuts a
//   truncated teardrop roof (both inside the counterpart's clearance).
//   extraPin: further bodies the pin hole goes through (qNothing() if none); the hole runs from a - n*pinBack to b + n*pinFwd.
function pinHinge(context is Context, id is Id, fixedQ is Query, movQ is Query, a is Vector, b is Vector, up is Vector, starts is array, kLen, rK, rCut, rPin,
    leAft0, leAft1, neck0, neck1, tear is boolean, extraPin is Query, pinBack, pinFwd, stage)
{
    const n = normalize(b - a);
    const len = norm(b - a);
    const aft = vector(0, 1, 0);
    const P = kLen + 0.4;
    var fixedAdd = [];
    var movAdd = [];
    var fixedCut = [];
    var movCut = [];
    for (var p = 0; p < size(starts); p += 1)
    {
        for (var i = 0; i < 2; i += 1)
        {
            const d = starts[p] + i * P;
            const s0 = d + 0.2;
            const s1 = d + kLen + 0.2;
            const tag = id + ("k" ~ p ~ "_" ~ i);
            const cyl = cylinderBetween(context, tag + "cyl", a + n * s0, a + n * s1, rK);
            const cutQ = cylinderBetween(context, tag + "cut", a + n * d, a + n * (d + kLen + 0.4), rCut);
            if (i == 0)
            {
                // fixed knuckle (+ neck), clearance cut in the moving surface
                var fq = [cyl];
                const nk = neck0 + (neck1 - neck0) * (s0 + kLen / 2) / len;
                if (nk > 0)
                    fq = append(fq, axisPrism(context, tag + "neck", a, n, aft, up, s0, s1, [[-nk, -1.5], [0.5, -1.5], [0.5, 1.5], [-nk, 1.5]]));
                fixedAdd = concatenateArrays([fixedAdd, fq]);
                var cq = [cutQ];
                if (tear)
                    cq = append(cq, axisPrism(context, tag + "cutTear", a, n, aft, up, d, d + kLen + 0.4, tearPoly(rCut, rCut + 0.35, 1)));
                movCut = concatenateArrays([movCut, cq]);
            }
            else
            {
                var mq = [cyl];
                if (tear)
                    mq = append(mq, axisPrism(context, tag + "tear", a, n, aft, up, s0, s1, tearPoly(rK, rCut - 0.15, -1)));
                movAdd = concatenateArrays([movAdd, mq]);
                fixedCut = append(fixedCut, cutQ);
            }
        }
    }
    // 25-degree bevels on the moving surface's leading edge (above and below |up| = 1)
    const tn = 0.4663; // tan 25
    for (var sg in [-1, 1])
    {
        const w0 = [[leAft0, sg * 1], [leAft0 + 40 * tn, sg * 41], [leAft0 - 30, sg * 41]];
        const w1 = [[leAft1, sg * 1], [leAft1 + 40 * tn, sg * 41], [leAft1 - 30, sg * 41]];
        // two-station loft with different polygons: build as two sketches by hand
        const tag = id + ("bevel" ~ (sg > 0 ? "T" : "B"));
        const aftP = normalize(aft - n * dot(aft, n));
        const sgn = dot(cross(n, aftP), up) > 0 ? 1 : -1;
        var profiles = [];
        const ws = [w0, w1];
        const ss = [-1, len + 1];
        for (var k = 0; k < 2; k += 1)
        {
            const sk = newSketchOnPlane(context, tag + ("sk" ~ k), { "sketchPlane" : plane((a + n * ss[k]) * millimeter, n, aftP) });
            for (var i = 0; i < 3; i += 1)
            {
                const pp = ws[k][i];
                const qq = ws[k][(i + 1) % 3];
                skLineSegment(sk, "l" ~ i, { "start" : vector(pp[0], sgn * pp[1]) * millimeter, "end" : vector(qq[0], sgn * qq[1]) * millimeter });
            }
            skSolve(sk);
            profiles = append(profiles, qSketchRegion(tag + ("sk" ~ k)));
        }
        opLoft(context, tag + "loft", { "profileSubqueries" : profiles, "bodyType" : ToolBodyType.SOLID });
        opDeleteBodies(context, tag + "delSk", { "entities" : qUnion([qCreatedBy(tag + "sk0", EntityType.BODY), qCreatedBy(tag + "sk1", EntityType.BODY)]) });
        movCut = append(movCut, qCreatedBy(tag + "loft", EntityType.BODY));
    }
    if (stage == 1)
        return;
    opBoolean(context, id + "movCut", { "tools" : qUnion(movCut), "targets" : movQ, "operationType" : BooleanOperationType.SUBTRACTION });
    if (stage == 2)
        return;
    opBoolean(context, id + "fixedCut", { "tools" : qUnion(fixedCut), "targets" : fixedQ, "operationType" : BooleanOperationType.SUBTRACTION });
    if (stage == 3)
        return;
    opBoolean(context, id + "movAdd", { "tools" : qUnion(concatenateArrays([[movQ], movAdd])), "operationType" : BooleanOperationType.UNION }); // the surface first: it keeps its identity
    if (stage == 4)
        return;
    opBoolean(context, id + "fixedAdd", { "tools" : qUnion(concatenateArrays([[fixedQ], fixedAdd])), "operationType" : BooleanOperationType.UNION });
    if (stage == 5)
        return;
    opBoolean(context, id + "pin", {
                "tools" : cylinderBetween(context, id + "pinHole", a - n * pinBack, b + n * pinFwd, rPin),
                "targets" : qUnion(concatenateArrays([[fixedQ, movQ, extraPin], fixedAdd, movAdd])),
                "operationType" : BooleanOperationType.SUBTRACTION
            });
    // Nov 9: the bigger pin hole leaves dust-sized slivers (~0.1 mm^3) at the moving surface's leading edge; drop them
    var sv = 0;
    for (var bq in evaluateQuery(context, qBodyType(qEverything(EntityType.BODY), BodyType.SOLID)))
    {
        if (evVolume(context, { "entities" : bq }) < 1 * millimeter ^ 3)
        {
            opDeleteBodies(context, id + ("sliver" ~ sv), { "entities" : bq });
            sv += 1;
        }
    }
}

annotation { "Feature Type Name" : "Cessna Wing" }
export const cessnaWing = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Wing span" }
        isLength(definition.span, { (millimeter) : [600, 1360, 2500] } as LengthBoundSpec);

        annotation { "Name" : "Root chord" }
        isLength(definition.rootChord, { (millimeter) : [120, 200, 400] } as LengthBoundSpec);

        annotation { "Name" : "Tip chord" }
        isLength(definition.tipChord, { (millimeter) : [60, 120, 400] } as LengthBoundSpec);

        annotation { "Name" : "Wall thickness" }
        isLength(definition.wall, { (millimeter) : [0.4, 0.8, 3.0] } as LengthBoundSpec);

        annotation { "Name" : "Dihedral (per side)" }
        isAngle(definition.dihedral, { (degree) : [0, 4, 10] } as AngleBoundSpec);

        annotation { "Name" : "Root incidence" }
        isAngle(definition.incidence, { (degree) : [-2, 2, 6] } as AngleBoundSpec);

        annotation { "Name" : "Washout" }
        isAngle(definition.washout, { (degree) : [0, 2, 5] } as AngleBoundSpec);

        annotation { "Name" : "Spar tube diameter" }
        isLength(definition.sparDia, { (millimeter) : [4, 8, 14] } as LengthBoundSpec);

        annotation { "Name" : "Tip upsweep (rise over the rounded tip)" }
        isLength(definition.tipUpsweep, { (millimeter) : [0, 8, 30] } as LengthBoundSpec);

        annotation { "Name" : "Fuselage width at the wing" }
        isLength(definition.fuselageWidth, { (millimeter) : [60, 130, 300] } as LengthBoundSpec);

        annotation { "Name" : "Leading edge station (from firewall)" }
        isLength(definition.leStation, { (millimeter) : [150, 260, 500] } as LengthBoundSpec);

        annotation { "Name" : "Ailerons", "Default" : true }
        definition.ailerons is boolean;

        annotation { "Name" : "Split into print sections", "Default" : true }
        definition.split is boolean;
    }
    {
        const mm = millimeter;
        const solidQ = qBodyType(qCreatedBy(id, EntityType.BODY), BodyType.SOLID);

        // ---------- Fuselage interface (from the Cessna Fuselage feature) ----------
        const bellyZ = -58; // flat belly plane; the wing is recessed so its lowest point is tangent to it
        const padY = [definition.leStation / mm - 462.5, definition.leStation / mm - 312.5]; // bolts 20 and 170 mm behind the LE (360 / 510 for LE 340)
        const padX = 30;
        const halfW = definition.fuselageWidth / mm / 2; // fuselage half width at the wing = half width of the center section

        // ---------- Planform ----------
        const wall = max(definition.wall / mm, 0.8); // Nov 21: at least 0.8 mm (was 0.6: "make every thin part better")
        const cR = definition.rootChord / mm;
        const cT = definition.tipChord / mm;
        const halfSpan = definition.span / mm / 2;
        const yLE = definition.leStation / mm - 482.5; // root LE: station 260 -> TE at 460 with the 200 mm chord
        const sparHole = definition.sparDia / mm + 0.7; // Nov 10: 8.7 mm (prints ~8.3-8.4): snug slide fit for the 8 mm tube; 8.3 printed too tight, 8.9 felt too loose to the user
        const sparStagger = sparHole / 2 + 2.5; // each tube is shifted this far in Y so they pass each other in the center section
        // Nov 20 (v2 after the first field day: the wing twisted out of the center around its single tube): TWO 8 mm tubes per
        // wing, 500 mm each, uncut: the front one at 30% chord (as before) and a rear one at 44% chord. Both are sleeved through
        // every wing piece with a skin-to-skin web along each tube, and both stop blind at both ends (centre stop + L3/R3 stop).
        // Nov 20 v2b: the user wants the tubes spread far apart with the wire tunnel BETWEEN them: front tube 20%, rear 50%
        const sparF = [0.19, 0.52]; // Nov 21 v4: spread a bit more (33% chord apart). 0.18 hits the front M4 wing bolt; rear >0.52 breaks out of the skin near the tip
        const wireF = 0.35; // servo-wire tunnel between the tubes, plug-size (11 mm), root to the servo
        const gearF = 0.40; // main gear back at 40% chord (axle behind the CG with the 11-degree raked leg), between wire and rear tube
        // wing-to-centre screw straps: [chord, -1 = bottom / +1 = top]; 2 under and 2 on top of each joint, clear of tubes and wire
        const strapL = [[0.10, -1], [0.75, -1], [0.42, 1], [0.65, 1]];
        const cWall = 1.0; // the wing centre skin is 1.0 mm (the panels stay 0.6 mm for weight)
        const pilotR = 1.3; // 2.6 mm pilot for the #4 x 1/2" self-tapping screws (same as the stab screws)
        const clearR = 1.75; // 3.5 mm clearance hole in the straps / clamps (prints ~3.1, #4 thread is 2.84)

        var root = { "x" : halfW, "c" : cR, "yLE" : yLE, "zPiv" : 0, "ang" : definition.incidence, "t" : 0.14 };
        // the wing is recessed into the fuselage: its lowest point is exactly on the belly plane (flush belly)
        var low = 1000000;
        for (var p in outerPts(root))
        {
            const q = toSketch(root, p);
            if (q[1] < low)
                low = q[1];
        }
        root.zPiv = bellyZ - low;
        const tip = {
                "x" : halfSpan,
                "c" : cT,
                "yLE" : yLE + 0.35 * (cR - cT),
                "zPiv" : root.zPiv + (halfSpan - halfW) * tan(definition.dihedral),
                "ang" : definition.incidence - definition.washout,
                "t" : 0.11
            };
        const cen = { "x" : 0, "c" : cR, "yLE" : yLE, "zPiv" : root.zPiv, "ang" : definition.incidence, "t" : 0.14 };

        var planeQs = [];
        // Nov 21 v4: centre-joint key geometry at 65.5% chord (root section)
        const keySpec = function(f) {
            return { "yc" : pt3(root, 0, f, 0)[1], "zU" : pt3(root, halfW, f, upperAt(root, f))[2], "zL" : pt3(root, halfW, f, lowerAt(root, f))[2] };
        };
        // Nov 21 v5: TWO blocks on the top and two on the bottom of every joint (the user). The second pair goes wherever both tubes,
        // the wire tunnel, the bolts and the servo leave room; the tube stagger puts that at 25% chord on the right, 45.5% on the left.
        const keyChords = function(s) { return s > 0 ? [0.25, 0.655] : [0.455, 0.655]; };
        // Nov 21 v6: the wing centre's lower-surface z at a given y (the centre is a straight extrusion of the root section)
        // Nov 21 v6: the wing centre's underside is FLAT at bellyZ (it's the flat-bottomed block under the fuselage), so the pod top and
        // the insert holes use that plane
        const zLowAtY = function(yq) { return bellyZ; };

        // ================= CENTER SECTION (flat-topped block under the fuselage) =================
        const cProfA = drawProfile(context, id + "cenA", -halfW, outerItems(cen));
        const cProfB = drawProfile(context, id + "cenB", halfW, outerItems(cen));
        const cenLoft = loftTwo(context, id + "cenLoft", cProfA, cProfB);
        // flat belly: fill under the airfoil down to the belly plane from 4% to 98% chord (the fuselage belly is open there)
        const qa = toSketch(cen, vector(0.04 * cR, 0));
        const qb = toSketch(cen, vector(0.98 * cR, 0));
        const blockItems = [
                { "kind" : "line", "pts" : [qa, qb] },
                { "kind" : "line", "pts" : [qb, vector(qb[0], bellyZ)] },
                { "kind" : "line", "pts" : [vector(qb[0], bellyZ), vector(qa[0], bellyZ)] },
                { "kind" : "line", "pts" : [vector(qa[0], bellyZ), qa] }
            ];
        const blockProf = drawProfile(context, id + "cenBlockSk", -halfW, blockItems);
        opExtrude(context, id + "cenBlock", {
                    "entities" : blockProf,
                    "direction" : vector(1, 0, 0),
                    "endBound" : BoundingType.BLIND,
                    "endDepth" : 2 * halfW * mm
                });
        const cenQ = qUnion([cenLoft, qCreatedBy(id + "cenBlock", EntityType.BODY)]);
        opBoolean(context, id + "cenUnion", { "tools" : cenQ, "operationType" : BooleanOperationType.UNION });

        // cavity: offset airfoil skin to ~95% chord + a box inside the belly fill (one skin above the flat bottom)
        const cInA = drawProfile(context, id + "cenInA", -(halfW - 1.5 * cWall), innerItems(cen, cWall, 0, 0.93));
        const cInB = drawProfile(context, id + "cenInB", halfW + 1, innerItems(cen, cWall, 0, 0.93)); // open +x end: prints standing on the -x end, no supports
        const cenCavLoft = loftTwo(context, id + "cenCavLoft", cInA, cInB);
        const ia = vector(qa[0] + cWall, qa[1] - 0.5);
        const ib = vector(qb[0] - cWall, qb[1] - 0.5);
        const inBlockItems = [
                { "kind" : "line", "pts" : [ia, ib] },
                { "kind" : "line", "pts" : [ib, vector(ib[0], bellyZ + cWall)] },
                { "kind" : "line", "pts" : [vector(ib[0], bellyZ + cWall), vector(ia[0], bellyZ + cWall)] },
                { "kind" : "line", "pts" : [vector(ia[0], bellyZ + cWall), ia] }
            ];
        const inBlockProf = drawProfile(context, id + "cenInBlockSk", -(halfW - 1.5 * cWall), inBlockItems);
        opExtrude(context, id + "cenInBlock", {
                    "entities" : inBlockProf,
                    "direction" : vector(1, 0, 0),
                    "endBound" : BoundingType.BLIND,
                    "endDepth" : (2 * halfW - 1.5 * cWall + 1) * mm
                });
        const cenCavQ = qUnion([cenCavLoft, qCreatedBy(id + "cenInBlock", EntityType.BODY)]);
        opBoolean(context, id + "cenCavUnion", { "tools" : cenCavQ, "operationType" : BooleanOperationType.UNION });

        // keep solid bosses in the cavity: 4 bolt bosses + the two spar tubes
        var bossTools = [];
        var k = 0;
        for (var sx in [-padX, padX])
        {
            for (var py in padY)
            {
                // teardrop post: round post plus a 45-degree point toward -x, the closed end the centre section prints on,
                // so the post's underside self-supports when it lies sideways in the printer
                const rb = 4.5;
                bossTools = append(bossTools, cylinderBetween(context, id + ("boltBoss" ~ k), vector(sx, py, -120), vector(sx, py, 0), rb));
                bossTools = append(bossTools, triPrismZ(context, id + ("boltTear" ~ k), vector(sx - 1.3 * rb, py),
                        vector(sx - 0.5 * rb, py + 0.8 * rb), vector(sx - 0.5 * rb, py - 0.8 * rb), -120, 0)); // base inside the circle: no tangent edges
                k += 1;
            }
        }
        // Nov 21 v6: 2 bosses for the MISSION POD's M3 heat-set inserts, on the centreline at y -124 and -56 (clear of both tube pairs and
        // the bolts), 10 mm up from the bottom skin, teardrop toward -x like the bolt bosses
        const podPts = [vector(-16, -124), vector(16, -124), vector(0, -55)]; // Nov 22: 2 front screws beside the camera + 1 in the hopper's rear wall (v7: -55)
        const wirePassY = -128.4; // Nov 22 v7: 8 mm wire passage from the pod's camera bay up through the wing centre into the cabin (between the 4% front wall and the front bolt web)
        for (var pb = 0; pb < 3; pb += 1)
        {
            const px = podPts[pb][0];
            const py = podPts[pb][1];
            bossTools = append(bossTools, cylinderBetween(context, id + ("podBoss" ~ pb), vector(px, py, -120), vector(px, py, bellyZ + 10), 4.5));
            bossTools = append(bossTools, triPrismZ(context, id + ("podTear" ~ pb), vector(px - 1.3 * 4.5, py), vector(px - 0.5 * 4.5, py + 0.8 * 4.5), vector(px - 0.5 * 4.5, py - 0.8 * 4.5), -120, bellyZ + 10));
        }
        // spar axes: through the 30% chord camber point at the root and at 80% semi-span, extended 30 mm past the centreline
        var spA = []; // spA[k][si]: k = 0 front tube, 1 rear tube; si = 0 right, 1 left
        var spB = [];
        for (var k = 0; k < 2; k += 1)
        {
            var ak = [];
            var bk = [];
            for (var si = 0; si < 2; si += 1)
            {
                const s = si == 0 ? 1 : -1;
                const shift = vector(0, -s * sparStagger, 0);
                const xb = halfW + 0.78 * (halfSpan - halfW);
                const sb = secLerp(root, tip, xb);
                const A = pt3(root, s * halfW, sparF[k], camberAt(root, sparF[k])) + shift;
                const B = pt3(sb, s * xb, sparF[k], camberAt(sb, sparF[k])) + shift;
                const A2 = A + (A - B) * ((s > 0 ? 2 * halfW - 0.5 : halfW + 46) / (xb - halfW)); // right sleeve runs to the closed -x wall, left one to x = +30
                ak = append(ak, A2);
                bk = append(bk, B);
                bossTools = append(bossTools, cylinderBetween(context, id + ("sparBoss" ~ k ~ "_" ~ si), A2, B, sparHole / 2 + 2.5)); // Nov 10: 2.5 mm sleeve wall in the center: the sleeves merge into one block
            }
            spA = append(spA, ak);
            spB = append(spB, bk);
        }
        const sparA = spA[0];
        const sparB = spB[0];
        // Nov 10: three 1.2 mm spanwise webs, skin to skin: one through the spar-sleeve block, one along each bolt row, so the
        // spar load goes into both skins and the bolts instead of bending the thin shell (they print vertical: no supports)
        // Nov 11: a 4th web (0.8 mm, kept light) through the two servo-wire exits: the 110 mm bay between the spar web and the
        // rear bolt web had no support under the top skin and was caving in around the wire holes (the user's dad spotted it)
        const wireY = pt3(cen, halfW - 15, wireF, 0)[1];
        const webYs = [(sparA[0][1] + sparA[1][1]) / 2, padY[0], padY[1], wireY, (spA[1][0][1] + spA[1][1][1]) / 2]; // Nov 20: + a web through the rear tubes
        const webT = [1.0, 1.6, 1.6, 1.0, 1.0]; // Nov 21 v6 lightening: the 2 bolt-row webs stay 1.6, the others 1.0
        for (var wi = 0; wi < 5; wi += 1)
            bossTools = append(bossTools, makeBox(context, id + ("cenWeb" ~ wi), -halfW - 1, halfW + 1, webYs[wi] - webT[wi] / 2, webYs[wi] + webT[wi] / 2, -200, 200));
        // Nov 11: servo-PLUG-size wire chamber at each end (the JR plug, ~8 x 3.2 x 15 mm, would not pass the old 6 mm L-hole):
        // a 1.2 mm-walled box, skin to skin, from x = +/-(halfW - 23) out to the end wall; inside it a 10 x 21 mm void open
        // through the top skin, so the plug comes in the 11 mm side tunnel and tips up out of the slot. The void's ceiling in
        // the print (its +x end) is a 45-degree gable, so it needs no support.
        const chY = 5.0;
        const chIn = halfW - 23;
        const chOut = halfW - 2.2;
        for (var si = 0; si < 2; si += 1)
        {
            const s = si == 0 ? 1 : -1;
            const xLo = s > 0 ? chIn - 1.2 : -(halfW + 1);
            const xHi = s > 0 ? halfW + 1 : -chIn + chY + 1.2;
            bossTools = append(bossTools, makeBox(context, id + ("wireBox" ~ si), xLo, xHi, wireY - chY - 1.2, wireY + chY + 1.2, -200, 200));
            // the +x box's inboard end faces down in the print: give it a 45-degree point (like the bolt-post teardrops)
            if (s > 0)
                bossTools = append(bossTools, triPrismZ(context, id + ("wireBoxTear" ~ si), vector(xLo + 0.01, wireY - chY - 1.2), vector(xLo + 0.01, wireY + chY + 1.2),
                        vector(xLo - chY - 1.2, wireY), -200, 200));
        }
        // Nov 21 v4: WING-TO-CENTRE KEYS (replace the 8 straps / 16 screws). At each centre joint two loose printed keys (24 x 8 x 3 mm), one
        // under the top skin and one over the bottom skin at 65.5% chord, sit half in a socket in the centre and half in a socket in the
        // root piece; one #4 screw through each side into each key (4 screws per joint). Here: the solid socket blocks in the centre
        // (45-degree chamfer on the -x side of the right-hand block: it faces the bed when the centre prints on its -x end).
        for (var si = 0; si < 2; si += 1)
        {
            const s = si == 0 ? 1 : -1;
            for (var ci = 0; ci < 2; ci += 1)
            {
            const ks = keySpec(keyChords(s)[ci]);
            const xo = s * (halfW + 1);
            const xi = s * (halfW - 16);
            for (var t = 0; t < 2; t += 1)
            {
                const za = t == 0 ? ks.zU - 7.5 : bellyZ - 2;
                const zb = t == 0 ? 0 : ks.zL + 7.5;
                // the 45-degree slope is anchored at the skin the block hangs from (top block: the top skin; bottom block: the bottom skin);
                // the far z end of each block is beyond the skin and gets clipped to the wing shape
                const pts = s < 0 ? [vector(xo, za), vector(xi, za), vector(xi, zb), vector(xo, zb)] :
                    (t == 0 ? [vector(xi, za), vector(xo, za), vector(xo, zb), vector(xi - (zb - za), zb)] :
                            [vector(xi - (zb - za), za), vector(xo, za), vector(xo, zb), vector(xi, zb)]);
                bossTools = append(bossTools, prismY(context, id + ("keyBlkC" ~ si ~ "_" ~ ci ~ "_" ~ t), pts, ks.yc - 6, ks.yc + 6));
            }
            }
        }
        // Nov 10: closed +x end (the user's dad asked for it): a 0.8 mm zigzag lid across the cavity. Its faces are 50 degrees from
        // horizontal while the center prints standing on its -x end, so it needs no supports, and it is only 4.8 mm deep, so it
        // stays clear of the servo-wire exits at x = halfW - 15. The tube and wire holes are cut through it below.
        {
            const kLid = 1.19;
            const tLid = 1.05;
            const pz = 4.0;
            const nT = 20;
            const zm = pt3(root, halfW, 0.30, camberAt(root, 0.30))[2];
            const lidSk = newSketchOnPlane(context, id + "lidSk", { "sketchPlane" : plane(vector(0, yLE - 10, 0) * mm, vector(0, 1, 0), vector(1, 0, 0)) });
            var lp = [];
            for (var j = 0; j <= nT; j += 1)
                lp = append(lp, vector(j % 2 == 0 ? halfW + 0.01 : halfW - kLid * pz, zm - 40 + j * pz));
            for (var j = nT; j >= 0; j -= 1)
                lp = append(lp, vector((j % 2 == 0 ? halfW + 0.01 : halfW - kLid * pz) - tLid, zm - 40 + j * pz));
            for (var j = 0; j < size(lp); j += 1)
            {
                const p0 = lp[j];
                const p1 = lp[(j + 1) % size(lp)];
                skLineSegment(lidSk, "l" ~ j, { "start" : vector(p0[0], -p0[1]) * mm, "end" : vector(p1[0], -p1[1]) * mm }); // sketch y = -world z
            }
            skSolve(lidSk);
            opExtrude(context, id + "lidExt", {
                        "entities" : qSketchRegion(id + "lidSk"),
                        "direction" : vector(0, 1, 0),
                        "endBound" : BoundingType.BLIND,
                        "endDepth" : (cR + 20) * mm
                    });
            bossTools = append(bossTools, qCreatedBy(id + "lidExt", EntityType.BODY));
        }
        opBoolean(context, id + "cenBosses", {
                    "tools" : qUnion(bossTools),
                    "targets" : cenCavQ,
                    "operationType" : BooleanOperationType.SUBTRACTION
                });
        opBoolean(context, id + "cenHollow", {
                    "tools" : cenCavQ,
                    "targets" : cenQ,
                    "operationType" : BooleanOperationType.SUBTRACTION
                });
        // holes: bolts, spar tubes, servo-wire exits (6 mm, up into the cabin at 55% chord)
        var cenCuts = [];
        // Nov 21 v6: mission-pod heat-set insert holes (M3 inserts: 4.4 mm drawn, prints ~4.0-4.1), 6.5 mm deep from the bottom surface
        for (var pb = 0; pb < 3; pb += 1)
            cenCuts = append(cenCuts, cylinderBetween(context, id + ("podInsert" ~ pb), vector(podPts[pb][0], podPts[pb][1], -120), vector(podPts[pb][0], podPts[pb][1], bellyZ + 6.5), 2.2));
        // Nov 22 v7: pod wire passage, 8 mm, straight up through the bottom skin, the cavity and the top skin at (0, wirePassY); its +x side
        // (the top when the centre prints standing on its -x end) is a 45-degree gable
        // (a 12 x 7 mm stadium slot, long side along x, so the 8 x 3.3 mm servo plug passes and 1.5 mm of wall stays to the 4% front wall and the bolt web)
        for (var wx in [-2.5, 2.5])
            cenCuts = append(cenCuts, cylinderBetween(context, id + ("wirePass" ~ (wx > 0 ? "A" : "B")), vector(wx, wirePassY, -120), vector(wx, wirePassY, 10), 3.5));
        cenCuts = append(cenCuts, makeBox(context, id + "wirePassM", -2.5, 2.5, wirePassY - 3.5, wirePassY + 3.5, -120, 10));
        cenCuts = append(cenCuts, triPrismZ(context, id + "wirePassGable", vector(2.5 + 2.47, wirePassY - 2.47), vector(2.5 + 2.47, wirePassY + 2.47), vector(2.5 + 4.95, wirePassY), -120, 10));
        k = 0;
        for (var sx in [-padX, padX])
        {
            for (var py in padY)
            {
                cenCuts = append(cenCuts, cylinderBetween(context, id + ("boltHole" ~ k), vector(sx, py, -120), vector(sx, py, 0), 2.4)); // 4.8 mm for the M4 bolts (prints ~4.4)
                k += 1;
            }
        }
        for (var si = 0; si < 2; si += 1)
        {
            const s = si == 0 ? 1 : -1;
            // Nov 10: each tube's inner end sits on a stop at x = -s * 35 (cone-tipped so it prints without support); the outer end
            // stops in L3 at 463.3: the tube rim seats ~0.6 mm up each 60-degree cone, so the uncut 500 mm tube gets ~0.9 mm of play
            for (var k = 0; k < 2; k += 1) // Nov 20: front and rear tube, same blind stops
            {
                const a0 = spA[k][si];
                const b0 = spB[k][si];
                const stopAt = function(xe) { return a0 + (b0 - a0) * ((xe - a0[0]) / (b0[0] - a0[0])); };
                const sI = stopAt(-s * 35);
                cenCuts = append(cenCuts, cylinderBetween(context, id + ("cenSparHole" ~ k ~ "_" ~ si), sI, b0, sparHole / 2));
                fCone(context, id + ("cenSparStop" ~ k ~ "_" ~ si), { "bottomCenter" : sI * mm, "topCenter" : stopAt(-s * (35 + sparHole * 0.87)) * mm, "bottomRadius" : sparHole / 2 * mm, "topRadius" : 0.2 * mm });
                cenCuts = append(cenCuts, qCreatedBy(id + ("cenSparStop" ~ k ~ "_" ~ si), EntityType.BODY));
            }
            // Nov 11: plug chamber void (see the wireBox comment): straight part + 45-degree gable on its +x end
            const vLo = s > 0 ? chIn : -chOut;
            const vHi = s > 0 ? chOut - chY : -chIn;
            cenCuts = append(cenCuts, makeBox(context, id + ("wireVoid" ~ si), vLo, vHi, wireY - chY, wireY + chY, bellyZ + 1.4, 20));
            cenCuts = append(cenCuts, triPrismZ(context, id + ("wireGable" ~ si), vector(vHi - 0.01, wireY - chY), vector(vHi - 0.01, wireY + chY), vector(vHi + chY, wireY), bellyZ + 1.4, 20));
            // spanwise wire hole through the center end wall (meets the panel wire hole)
            const wA = pt3(root, s * halfW, wireF, camberAt(root, wireF));
            const sw = secLerp(root, tip, halfSpan - 2);
            const wB = pt3(sw, s * (halfSpan - 2), wireF, camberAt(sw, wireF));
            const wIn = wA + (wA - wB) * (15 / (halfSpan - 2 - halfW)); // Nov 11: ends at the exit hole centre
            const wOut = wA + (wB - wA) * (4 / (halfSpan - 2 - halfW));
            cenCuts = append(cenCuts, cylinderBetween(context, id + ("cenWire" ~ si), wIn, wOut, 5.5)); // Nov 11: 11 mm so the servo plug fits (L1/L2 holes get melted out to match)
        }
        opBoolean(context, id + "cenCuts", {
                    "tools" : qUnion(cenCuts),
                    "targets" : cenQ,
                    "operationType" : BooleanOperationType.SUBTRACTION
                });

        // ================= OUTER PANELS (one per side, then split into 3 print sections) =================
        // ribs only at the print joints (1/3, 2/3 of the panel) plus one where the aileron bay starts (4/9):
        // when a piece prints standing on its joint face, every rib is a horizontal bridge, so keep them few and open
        const nCells = 4;
        const panelLen = halfSpan - halfW;
        const tipLen = 0.55 * cT; // Nov 21: sharp raked tip (was a 0.38 c rounded tip)
        const ailX2 = halfSpan - tipLen - 5;
        // Nov 22 v7 (span 1360): the aileron is at most 215 mm long so it still prints lying flat on the 220 mm bed; the pieces are
        // thirds of the panel (205 mm each at 1360 span, standing on their inner end). The tubes end at 463.3 inside piece 2; the joint at
        // 475 puts their blind stops behind solid blocks and the tip piece is held by the pegs alone.
        const ailX1 = max(halfW + panelLen * 4 / 9 + 6, ailX2 - 215);
        const ribs = [halfW, halfW + panelLen / 3, ailX1 - 6, halfW + panelLen * 2 / 3, halfSpan];
        const ribHalf = [0.5, 0.5, 0.25, 0.5, 0.5];
        const jointRibs = [1, 3];
        const gearX = 140;
        const servoX = ailX1 - 34; // 34 mm inboard of the aileron
        var clampQs = [];
        var strapQs = [];
        // Nov 21: joint tab geometry for joint j (0: L1/L2, 1: L2/L3) at 65.5% chord, sampled 5 mm outboard of the joint
        const tenonSpec = function(j, f) {
            const xj = ribs[jointRibs[j]];
            const sm2 = secLerp(root, tip, xj + 5);
            return { "xj" : xj, "yc" : pt3(sm2, 0, f, 0)[1], "zU" : pt3(sm2, xj + 5, f, upperAt(sm2, f))[2], "zL" : pt3(sm2, xj + 5, f, lowerAt(sm2, f))[2] };
        };
        // Nov 22 v7: tab length / half width per joint. Joint 2 (L2-L3 / R2-R3) holds the tube-less tip piece: 12 x 10 mm tabs (were 10 x 8)
        const tabLen = [10, 12];
        const tabHW = [4, 5];

        for (var si = 0; si < 2; si += 1)
        {
            const s = si == 0 ? 1 : -1;
            const sid = si == 0 ? "R" : "L";
            const pid = id + ("panel" ~ sid);

            // outer skin: ruled loft root -> start of the tip cap, then a second ruled loft whose end section keeps the chord
            // but has 40% of the thickness, so the elliptical tip is faired in section as well as in plan
            const xTip = halfSpan - tipLen;
            const secXt = secLerp(root, tip, xTip);
            const tipThin = { "x" : tip.x, "c" : tip.c, "yLE" : tip.yLE, "zPiv" : tip.zPiv, "ang" : tip.ang, "t" : tip.t * 0.4 };
            const pRoot = drawProfile(context, pid + "root", s * halfW, outerItems(root));
            const pXt = drawProfile(context, pid + "xt", s * xTip, outerItems(secXt));
            const loftA = loftTwo(context, pid + "loft", pRoot, pXt);
            // upswept tip (Corvalis-style): the cap is a smooth loft through three sections rising quadratically
            const rise = definition.tipUpsweep / mm;
            const xMid = xTip + tipLen / 2;
            const secMid = raised(secLerp(secXt, tipThin, xMid), rise * 0.25);
            const pXt2 = drawProfile(context, pid + "xt2", s * xTip, outerItems(secXt));
            const pMid = drawProfile(context, pid + "mid", s * xMid, outerItems(secMid));
            const pTip = drawProfile(context, pid + "tip", s * halfSpan, outerItems(raised(tipThin, rise)));
            const loftB = loftMany(context, pid + "loftCap", [pXt2, pMid, pTip]);
            const panelQ = qUnion([loftA, loftB]);
            opBoolean(context, pid + "loftUnion", { "tools" : panelQ, "operationType" : BooleanOperationType.UNION });
            opBoolean(context, pid + "tipTrim", {
                        "tools" : tipCorners(context, pid + "tipOuter", s, root, tip, halfSpan, tipLen, 0),
                        "targets" : panelQ,
                        "operationType" : BooleanOperationType.SUBTRACTION
                    });

            // Cavity cells. Every print section stands on its INBOARD end: 1.5 mm floor there, open outboard end with a 2.5 mm
            // inward flange (a wide glue lip), so the inside has no ceilings and needs no supports. Two spanwise webs (17% and 47%
            // chord, as thick as the skin) tie the skins together. There is no tip cap cavity: the swept tip zone stays solid
            // and the slicer fills it lightly.
            var cells = [];
            const floorT = 1.5;
            const flangeW = 2.5;
            const flangeT = 2.0;
            for (var c = 0; c < nCells; c += 1)
            {
                const xa = (c == 2) ? ribs[2] - 0.1 : ribs[c] + floorT;
                const xb = (c == 0) ? ribs[1] - flangeT - flangeW + 0.6 : ((c == 1) ? ribs[2] + 0.1 : ((c == 2) ? ribs[3] - flangeT - flangeW + 0.6 : xTip - 0.6)); // bays stop where the 45-degree chamfer into the mouth begins (0.6 mm overlap); stop 0.6 mm short of the tip-cap seam
                const sa = secLerp(root, tip, xa);
                const sb = secLerp(root, tip, xb);
                // cavity runs to ~93% chord at the root, ~90% at the tip (>= 1.6 mm of solid trailing edge behind the 0.8 mm skins)
                const hia = (c >= 2 && definition.ailerons) ? 0.71 : 0.93 - 0.03 * (cR - sa.c) / (cR - cT);
                const hib = (c >= 2 && definition.ailerons) ? 0.71 : 0.93 - 0.03 * (cR - sb.c) / (cR - cT);
                var bays = [];
                for (var k = 0; k < 3; k += 1)
                {
                    const loA = k == 0 ? 0 : ((k == 1 ? 0.17 : 0.47) + 0.5 * wall / sa.c);
                    const loB = k == 0 ? 0 : ((k == 1 ? 0.17 : 0.47) + 0.5 * wall / sb.c);
                    const hiA = k == 2 ? hia : ((k == 0 ? 0.17 : 0.47) - 0.5 * wall / sa.c);
                    const hiB = k == 2 ? hib : ((k == 0 ? 0.17 : 0.47) - 0.5 * wall / sb.c);
                    const ca = drawProfile(context, pid + ("cellA" ~ c ~ "_" ~ k), s * xa, innerItems(sa, wall, loA, hiA));
                    const cb = drawProfile(context, pid + ("cellB" ~ c ~ "_" ~ k), s * xb, innerItems(sb, wall, loB, hiB));
                    bays = append(bays, loftTwo(context, pid + ("cell" ~ c ~ "_" ~ k), ca, cb));
                }
                cells = append(cells, qUnion(bays));
            }
            // the open joint ends: a narrower mouth over the last 2 mm leaves the inward flange
            for (var j = 0; j < 2; j += 1)
            {
                const xj = ribs[jointRibs[j]];
                const sj2 = secLerp(root, tip, xj);
                // the flange profile is the skin offset 3.3 mm, so it must stop where the section is thick enough (>= ~8 mm)
                const hiM = (jointRibs[j] >= 2 && definition.ailerons) ? 0.70 : 0.76;
                // 45-degree chamfer under the lip: the cavity tapers from the skin offset to the mouth offset over 2.8 mm,
                // so the lip's underside is a cone the printer can build without supports (was a flat ledge)
                const xA = xj - flangeT - flangeW;
                const xB = xj - flangeT + 0.3;
                const chA = drawProfile(context, pid + ("chamfA" ~ j), s * xA, innerItems(secLerp(root, tip, xA), wall + 0.15, 0.08, hiM)); // 0.15 inside the bay surface: no tangency
                const chB = drawProfile(context, pid + ("chamfB" ~ j), s * xB, innerItems(secLerp(root, tip, xB), wall + flangeW, 0.08, hiM));
                cells = append(cells, loftTwo(context, pid + ("chamf" ~ j), chA, chB));
                // one profile (the section at the joint) extruded 2 mm inboard: stable at any taper, unlike a 2 mm loft
                const m1 = drawProfile(context, pid + ("mouthA" ~ j), s * xj, innerItems(sj2, wall + flangeW, 0.08, hiM));
                opExtrude(context, pid + ("mouth" ~ j), {
                            "entities" : m1,
                            "direction" : vector(-s, 0, 0),
                            "endBound" : BoundingType.BLIND,
                            "endDepth" : (flangeT + 0.6) * mm // 0.6 mm overlap with the cavity ends: no sliver of web is left
                        });
                cells = append(cells, qCreatedBy(pid + ("mouth" ~ j), EntityType.BODY));
            }
            // spar boss through the root cell, solid main-gear block in cell 1
            // Nov 20: both tubes sleeved (1.3 mm wall) through EVERY piece (L1, L2, L3), each with a 1.2 mm skin-to-skin web
            // along the tube, so the tube load goes into both skins everywhere (L2 used to have floor holes only)
            var sleeveTools = [];
            for (var k = 0; k < 2; k += 1)
            {
                const a0 = spA[k][si];
                const b0 = spB[k][si];
                const tAt = function(xe) { return a0 + (b0 - a0) * ((s * xe - a0[0]) / (b0[0] - a0[0])); };
                sleeveTools = append(sleeveTools, cylinderBetween(context, pid + ("sleeve" ~ k), tAt(halfW - 1), tAt(475), sparHole / 2 + 1.3));
                const wa = tAt(halfW - 1);
                const wb = tAt(475);
                sleeveTools = append(sleeveTools, wallPrism(context, pid + ("sparWeb" ~ k), vector(wa[0], wa[1]), vector(wb[0], wb[1]), 1.2));
            }
            // Nov 10: the spar continues through L2 (floor holes only) and 35 mm into L3 (the 500 mm tube from x = -/+35 to +/-463.3),
            // sleeved inside L3; the hole stops at 463.3 so the tube bottoms out there
            const sparT = function(xe) { return sparA[si] + (sparB[si] - sparA[si]) * ((s * xe - sparA[si][0]) / (sparB[si][0] - sparA[si][0])); };
            const sparEnd = sparT(463.3);
            const sg = secLerp(root, tip, gearX);
            const gh = pt3(sg, s * gearX, gearF, 0);
            const gc = pt3(sg, s * gearX, gearF, camberAt(sg, gearF));
            const gl = pt3(sg, s * gearX, gearF, lowerAt(sg, gearF));
            var gearCell = 0;
            for (var c = 0; c < nCells; c += 1)
            {
                if (ribs[c] < gearX && gearX < ribs[c + 1])
                    gearCell = c;
            }
            // main gear hard point: a 2.4 mm-walled TEARDROP tube around the wire hole (45-degree point toward the root, so the
            // tube's underside self-supports when the piece prints standing on its root) + a 6 mm strip on the lower skin
            // Nov 20: main gear hard point v2 (the glued-on blocks fell off): a SOLID block, skin to skin up to the camber line,
            // 26 mm spanwise, from 13 mm ahead of the rear tube to 9 mm behind the wire, so it merges with the rear tube sleeve
            // (the landing load goes into the carbon tube). The leg is held by a screwed clamp plate (no glue): see gearClamp below.
            // Its root-facing side is a 45-degree slope down to the lower skin, so it self-supports when the piece prints root-down.
            const gzT = pt3(sg, s * gearX, gearF, upperAt(sg, gearF))[2] - 0.4; // Nov 21: solid all the way up to the top skin
            const gzL = gl[2] - 3;
            const gH = gzT - gzL;
            const gxa = gearX - 22;
            const gxb = gearX + 16;
            const gPts = s > 0 ? [vector(gxa - gH, gzL), vector(gxb, gzL), vector(gxb, gzT), vector(gxa, gzT)] :
                [vector(-gxb, gzL), vector(-(gxa - gH), gzL), vector(-gxa, gzT), vector(-gxb, gzT)];
            // v2b: block from just behind the wire tunnel back to (and around) this wing's rear tube
            const rA = spA[1][si];
            const rB = spB[1][si];
            const yRear = (rA + (rB - rA) * ((s * gearX - rA[0]) / (rB[0] - rA[0])))[1];
            // Nov 23 (Claude): the two wings' rear tubes are staggered 13.7 mm, so the left block used to be 13.7 mm longer than
            // the right (L1 about 13 cm3 heavier). Both blocks now run back to the FARTHER of the two rear tubes, so L1 and R1
            // match (the plane is not lopsided) and each block still wraps its own rear tube.
            const oA = spA[1][1 - si];
            const oB = spB[1][1 - si];
            const yRearO = (oA + (oB - oA) * ((-s * gearX - oA[0]) / (oB[0] - oA[0])))[1];
            sleeveTools = append(sleeveTools, prismY(context, pid + "gearBlock", gPts, gh[1] - 7, max(gh[1] + 8, max(yRear, yRearO) + 4)));
            // Nov 21: no zigzag (the user didn't trust it). Instead: 5 more straight spanwise webs (0.6 mm, skin to skin) at 8 / 30 / 40 /
            // 62 / 78 % chord, plus a full rib across the cavity every 60 mm (0.8 mm). With the webs every ~10% chord, each rib bay is a
            // short bridge (<= ~25 mm) when the piece prints root-down.
            {
                const xw0 = halfW + 2;
                const xw1 = halfSpan - tipLen - 1;
                for (var wi = 0; wi < 4; wi += 1) // Nov 21 v6 lightening: 4 webs (was 5; dropped the 8% one). Keeps every rib bridge <= ~26 mm
                {
                    const f = [0.30, 0.40, 0.62, 0.78][wi];
                    const pa = pt3(secLerp(root, tip, xw0), s * xw0, f, 0);
                    const pb = pt3(secLerp(root, tip, xw1), s * xw1, f, 0);
                    sleeveTools = append(sleeveTools, wallPrism(context, pid + ("web" ~ wi), vector(pa[0], pa[1]), vector(pb[0], pb[1]), 0.6));
                }
                // Nov 22 v7: the tip piece beyond the tube ends has no carbon: a 1.2 mm main spar web at 28% chord and a second at 58%, skin to
                // skin, from inside the joint-2 socket blocks (xj + 6) to the solid tip zone
                for (var wi = 0; wi < 2; wi += 1)
                {
                    const f = [0.28, 0.58][wi];
                    const xa = ribs[3] + 6;
                    const pa = pt3(secLerp(root, tip, xa), s * xa, f, 0);
                    const pb = pt3(secLerp(root, tip, xw1), s * xw1, f, 0);
                    sleeveTools = append(sleeveTools, wallPrism(context, pid + ("tipWeb" ~ wi), vector(pa[0], pa[1]), vector(pb[0], pb[1]), 1.2));
                }
                var xr = halfW + 32;
                var kr = 0;
                while (xr < halfSpan - tipLen - 4)
                {
                    var nearJoint = false;
                    for (var jr in [ribs[1], ribs[3]])
                    {
                        if (abs(xr - jr) < 8)
                            nearJoint = true;
                    }
                    if (!nearJoint)
                    {
                        // Nov 23 (Claude): POINTED rib instead of a flat one. Each piece prints standing on its inboard end, so a flat
                        // rib was a 12-24 mm bridge in every bay. Now, between each pair of chordwise walls (skin, webs), the rib is a
                        // 45-degree roof: low where it meets the walls, peak in the middle of the bay. Every layer sits on the one
                        // below, so there are no bridges. 0.8 mm thick (same as the old rib).
                        var xq = xr;
                        const anc = (xr > ribs[3]) ? [0, 0.28, 0.30, 0.40, 0.58, 0.62, 0.78, 1] : [0, 0.30, 0.40, 0.62, 0.78, 1];
                        var rise = 0;
                        const sr0 = secLerp(root, tip, xq);
                        for (var ai = 0; ai < size(anc) - 1; ai += 1)
                            rise = max(rise, abs(pt3(sr0, s * xq, anc[ai + 1], 0)[1] - pt3(sr0, s * xq, anc[ai], 0)[1]) / 2);
                        // keep the peak at least 6 mm below the next print joint
                        for (var jr in [ribs[1], ribs[3]])
                        {
                            if (xq < jr && xq + rise + 6 > jr)
                                xq = jr - rise - 6;
                        }
                        const sr = secLerp(root, tip, xq);
                        for (var ai = 0; ai < size(anc) - 1; ai += 1)
                        {
                            const y0 = pt3(sr, s * xq, anc[ai], 0)[1];
                            const y1 = pt3(sr, s * xq, anc[ai + 1], 0)[1];
                            const h = abs(y1 - y0) / 2;
                            const pk = vector(s * (xq + h), (y0 + y1) / 2);
                            for (var e = 0; e < 2; e += 1)
                            {
                                const pl = vector(s * xq, e == 0 ? y0 : y1);
                                const dd = pk - pl;
                                const pk2 = pk + dd / sqrt(dd[0] ^ 2 + dd[1] ^ 2) * 0.4; // run 0.4 mm past the peak so the two sides overlap
                                sleeveTools = append(sleeveTools, wallPrism(context, pid + ("rib" ~ kr ~ "_" ~ ai ~ "_" ~ e), pl, pk2, 0.8));
                            }
                        }
                    }
                    xr += (xr > ribs[3] ? 45 : 90); // Nov 21 v6 lightening: a rib every 90 mm (was 60); Nov 22 v7: every 45 mm in the tube-less tip piece
                    kr += 1;
                }
            }
            // Nov 21: solid blocks around each tab joint (12 mm inboard + 14 mm outboard of the joint, 12 mm wide), skin to 7 mm in
            for (var j = 0; j < 2; j += 1)
            {
                for (var ci = 0; ci < 2; ci += 1)
                {
                    const tj = tenonSpec(j, keyChords(s)[ci]);
                    const bw = tabHW[j] + 2;
                    sleeveTools = append(sleeveTools, makeBox(context, pid + ("tblkT" ~ j ~ "_" ~ ci), s * (tj.xj - 12), s * (tj.xj + tabLen[j] + 4), tj.yc - bw, tj.yc + bw, tj.zU - 7.5, 400));
                    sleeveTools = append(sleeveTools, makeBox(context, pid + ("tblkB" ~ j ~ "_" ~ ci), s * (tj.xj - 12), s * (tj.xj + tabLen[j] + 4), tj.yc - bw, tj.yc + bw, -400, tj.zL + 7.5));
                    // Nov 24 (Claude): 45-degree wedges under the blocks' inboard ends (they were 7.5 mm flat overhangs when the piece prints root-down)
                    const wx0 = tj.xj - 12;
                    sleeveTools = append(sleeveTools, prismY(context, pid + ("tblkTW" ~ j ~ "_" ~ ci), [vector(s * wx0, tj.zU - 7.5), vector(s * wx0, tj.zU + 6), vector(s * (wx0 - 13.5), tj.zU + 6)], tj.yc - bw, tj.yc + bw));
                    sleeveTools = append(sleeveTools, prismY(context, pid + ("tblkBW" ~ j ~ "_" ~ ci), [vector(s * wx0, tj.zL + 7.5), vector(s * wx0, tj.zL - 6), vector(s * (wx0 - 13.5), tj.zL - 6)], tj.yc - bw, tj.yc + bw));
                }
            }
            // Nov 21 v4: key socket blocks in the root piece (stand on the root floor, so no chamfer)
            for (var ci = 0; ci < 2; ci += 1)
            {
                const ks = keySpec(keyChords(s)[ci]);
                sleeveTools = append(sleeveTools, makeBox(context, pid + ("keyBlkT" ~ ci), s * halfW, s * (halfW + 16), ks.yc - 6, ks.yc + 6, ks.zU - 7.5, 400));
                sleeveTools = append(sleeveTools, makeBox(context, pid + ("keyBlkB" ~ ci), s * halfW, s * (halfW + 16), ks.yc - 6, ks.yc + 6, -400, ks.zL + 7.5));
            }
            // Nov 21 v4: solid pad round the aileron servo pocket (holds the flush servo cover and the servo screws)
            if (definition.ailerons)
            {
                const ssp = secLerp(root, tip, servoX);
                const pcp = pt3(ssp, 0, wireF, 0)[1] - s * 4; // shifted 4 mm with the tube stagger: 3.3 mm+ from the servo screws to the tubes
                const zlp = pt3(ssp, s * servoX, wireF, lowerAt(ssp, wireF))[2];
                sleeveTools = append(sleeveTools, makeBox(context, pid + "servoPad", s * (servoX - 10), s * (servoX + 10), pcp - 18, pcp + 18, -400, zlp + 9));
                // Nov 24 (Claude): 45-degree wedge under the pad's inboard end (was a 36 x 9 mm flat overhang)
                sleeveTools = append(sleeveTools, prismY(context, pid + "servoPadW", [vector(s * (servoX - 10), zlp + 9), vector(s * (servoX - 10), zlp - 6), vector(s * (servoX - 25), zlp - 6)], pcp - 18, pcp + 18));
            }
            opBoolean(context, pid + "sleeveCut", {
                        "tools" : qUnion(sleeveTools),
                        "targets" : qUnion(cells),
                        "operationType" : BooleanOperationType.SUBTRACTION
                    });
            // tip pieces: the cavity ends against the solid tip zone with a flat ceiling; cut the end of the tip cell's bays
            // into a 45-degree gable (ridge along the chord at mid-thickness) so the ceiling self-supports
            const xEnd = xTip - 0.6;
            const sEnd = secLerp(root, tip, xEnd);
            const zRidge = pt3(sEnd, s * xEnd, 0.35, camberAt(sEnd, 0.35))[2];
            const yR0 = pt3(sEnd, s * xEnd, 0, 0)[1] - 20;
            const yR1 = pt3(sEnd, s * xEnd, 1, 0)[1] + 20;
            const rpl = plane(vector(0, yR0, 0) * mm, vector(0, -1, 0), vector(1, 0, 0)); // sketch u = X, v = Z
            var roofTools = [];
            for (var r = 0; r < 2; r += 1)
            {
                const sg2 = r == 0 ? 1 : -1; // +1: material above the upper roof plane, -1: below the lower roof plane
                const rsk = newSketchOnPlane(context, pid + ("roofSk" ~ r), { "sketchPlane" : rpl });
                // apex 0.3 mm past the cavity end so the end face keeps a 0.6 mm strip instead of degenerating to a line
                const rp = [vector(s * (xEnd + 0.3), zRidge), vector(s * (xEnd - 150), zRidge + sg2 * 150.3), vector(s * (xEnd + 150), zRidge + sg2 * 149.7)];
                for (var i = 0; i < 3; i += 1)
                {
                    skLineSegment(rsk, "l" ~ i, { "start" : rp[i] * mm, "end" : rp[(i + 1) % 3] * mm });
                }
                skSolve(rsk);
                opExtrude(context, pid + ("roof" ~ r), {
                            "entities" : qSketchRegion(pid + ("roofSk" ~ r)),
                            "direction" : vector(0, 1, 0),
                            "endBound" : BoundingType.BLIND,
                            "endDepth" : (yR1 - yR0) * mm
                        });
                roofTools = append(roofTools, qCreatedBy(pid + ("roof" ~ r), EntityType.BODY));
            }
            opBoolean(context, pid + "tipRoof", {
                        "tools" : qUnion(roofTools),
                        "targets" : cells[nCells - 1],
                        "operationType" : BooleanOperationType.SUBTRACTION
                    });
            opBoolean(context, pid + "hollow", {
                        "tools" : qUnion(cells),
                        "targets" : panelQ,
                        "operationType" : BooleanOperationType.SUBTRACTION
                    });

            // aileron: cut out of the solid TE wedge, 1 mm gap at the hinge and both ends
            var ailQ = qNothing();
            if (definition.ailerons)
            {
                const s1 = secLerp(root, tip, ailX1);
                const s2 = secLerp(root, tip, ailX2);
                const h1 = pt3(s1, 0, 0.75, 0)[1];
                const h2 = pt3(s2, 0, 0.75, 0)[1];
                const e1 = pt3(s1, 0, 1.0, 0)[1] + 5;
                const e2 = pt3(s2, 0, 1.0, 0)[1] + 5;
                const gap = 1.0;
                const topPlane = plane(vector(0, 0, -200) * mm, vector(0, 0, 1), vector(1, 0, 0));
                // exact prism (removed from the wing)
                const skA = newSketchOnPlane(context, pid + "ailCutSk", { "sketchPlane" : topPlane });
                const ca = [vector(s * ailX1, h1), vector(s * ailX2, h2), vector(s * ailX2, e2), vector(s * ailX1, e1)]; // Nov 25: straight ends again (user); the tip piece gets a PAINTED support over the aileron gap
                for (var i = 0; i < 4; i += 1)
                {
                    skLineSegment(skA, "l" ~ i, { "start" : ca[i] * mm, "end" : ca[(i + 1) % 4] * mm });
                }
                skSolve(skA);
                opExtrude(context, pid + "ailCut", {
                            "entities" : qSketchRegion(pid + "ailCutSk"),
                            "direction" : vector(0, 0, 1),
                            "endBound" : BoundingType.BLIND,
                            "endDepth" : 300 * mm
                        });
                // inset prism (the aileron itself)
                const skB = newSketchOnPlane(context, pid + "ailKeepSk", { "sketchPlane" : topPlane });
                const cb = [vector(s * (ailX1 + gap), h1 + gap), vector(s * (ailX2 - gap), h2 + gap), vector(s * (ailX2 - gap), e2), vector(s * (ailX1 + gap), e1)];
                for (var i = 0; i < 4; i += 1)
                {
                    skLineSegment(skB, "l" ~ i, { "start" : cb[i] * mm, "end" : cb[(i + 1) % 4] * mm });
                }
                skSolve(skB);
                opExtrude(context, pid + "ailKeep", {
                            "entities" : qSketchRegion(pid + "ailKeepSk"),
                            "direction" : vector(0, 0, 1),
                            "endBound" : BoundingType.BLIND,
                            "endDepth" : 300 * mm
                        });
                ailQ = insidePiece(context, pid + "ail", panelQ, qCreatedBy(pid + "ailKeep", EntityType.BODY), solidQ);
                opBoolean(context, pid + "ailRemove", {
                            "tools" : qCreatedBy(pid + "ailCut", EntityType.BODY),
                            "targets" : panelQ,
                            "operationType" : BooleanOperationType.SUBTRACTION
                        });
                // hollow the aileron between 77% and 90% chord, 1.2 mm end walls
                const sa = secLerp(root, tip, ailX1 + gap + 1.2);
                const sb = secLerp(root, tip, ailX2 - gap - 1.2);
                const aa = drawProfile(context, pid + "ailInA", s * (ailX1 + gap + 1.2), innerItems(sa, wall, 0.80, 0.88));
                const ab = drawProfile(context, pid + "ailInB", s * (ailX2 - gap - 1.2), innerItems(sb, wall, 0.80, 0.88));
                const ailCav = loftTwo(context, pid + "ailCav", aa, ab);
                // Nov 20: the horns snapped off at their root: keep the aileron SOLID for 12 mm around the horn
                {
                    const xh0 = ailX1 + 14;
                    opBoolean(context, pid + "ailHornSolid", {
                                "tools" : makeBox(context, pid + "ailHornSolidBox", s * (xh0 - 6), s * (xh0 + 6), -400, 400, -400, 400),
                                "targets" : ailCav,
                                "operationType" : BooleanOperationType.SUBTRACTION
                            });
                }
                // Nov 21: ailerons stay SOLID (no hollow)
                opDeleteBodies(context, pid + "ailCavDel", { "entities" : ailCav });
                // control horn: plate under the aileron near its inboard end, 1.6 mm hole for the Z-wire
                // Nov 20: 5 mm thick (was 3) and it runs up into the solid part of the aileron, plus 45-degree gussets both sides
                const xh = ailX1 + 14;
                const sh = secLerp(root, tip, xh);
                const hA = pt3(sh, 0, 0.80, lowerAt(sh, 0.80));
                const hB = pt3(sh, 0, 0.88, lowerAt(sh, 0.88));
                const hzLow = min(hA[2], hB[2]);
                const hzTop = max(hA[2], hB[2]) + 1.5;
                const hornQ = makeBox(context, pid + "hornBox", s * (xh - 2.5), s * (xh + 2.5), hA[1], hB[1], hzLow - 10, hzTop);
                var gusQs = [];
                for (var g = 0; g < 2; g += 1)
                {
                    const gs = g == 0 ? 1 : -1;
                    const gx0 = s * xh + gs * 2.4;
                    gusQs = append(gusQs, prismY(context, pid + ("hornGus" ~ g), [vector(gx0, hzLow - 4), vector(gx0, hzLow + 1), vector(gx0 + gs * 5, hzLow + 1)], hA[1] + 1, hB[1] - 1));
                }
                opBoolean(context, pid + "hornHoleCut", {
                            "tools" : cylinderBetween(context, pid + "hornHole", vector(s * (xh - 3), (hA[1] + hB[1]) / 2, hzLow - 6), vector(s * (xh + 3), (hA[1] + hB[1]) / 2, hzLow - 6), 0.9), // Nov 23 late: 1.8 for the Bambu P1S (prints truer than the Ender). Was 2.0 mm (prints ~1.6) for the 1.2 mm Z-wire
                            "targets" : hornQ,
                            "operationType" : BooleanOperationType.SUBTRACTION
                        });
                opBoolean(context, pid + "hornAdd", {
                            "tools" : qUnion(concatenateArrays([[ailQ, hornQ], gusQs])),
                            "operationType" : BooleanOperationType.UNION
                        });
                // ---- printed pin hinge: axis in the middle of the 1 mm gap on the camber line, 4 pairs of 8 mm knuckles (Nov 10: a 2nd pair in L2/R2)
                // (OD 4.5 because the airfoil is only 8-11 mm thick here), 1.9 mm hole for a 1.75 mm filament pin pushed in from
                // the wing tip. The aileron prints lying flat, so its knuckles and clearance cuts get truncated 45-degree teardrops.
                const hs1 = secLerp(root, tip, ailX1 + gap);
                const hs2 = secLerp(root, tip, ailX2 - gap);
                const hp1 = pt3(hs1, s * (ailX1 + gap), 0.75, camberAt(hs1, 0.75)) + vector(0, 0.5, 0);
                const hp2 = pt3(hs2, s * (ailX2 - gap), 0.75, camberAt(hs2, 0.75)) + vector(0, 0.5, 0);
                // Nov 22 v7: 4 knuckle pairs spread over the aileron's length (it was [2, 58, 116, 186] for a 235 mm aileron)
                const ailLen = ailX2 - ailX1 - 2 * gap;
                const hStep = (ailLen - 4 - 16.8) / 3;
                pinHinge(context, pid + "hinge", panelQ, qUnion([ailQ, hornQ]), hp1, hp2, vector(0, 0, 1), [2, 2 + hStep, 2 + 2 * hStep, 2 + 3 * hStep], 8, 2.25, 2.75, 0.9, /* Nov 23 late: 1.8 pin hole, wing + aileron both print on Bambus; tight = push a hot 1.2 wire through */ // Nov 10: 2.0 mm pin hole for the 1.2 mm steel wire pin (the original 1.9 worked on the old print; user asked +0.1)
                    0.5, 0.5, 0, 0, true, qNothing(), 6, halfSpan + 10 - (ailX2 - gap), 0);
            }

            // Nov 21 v4: MAIN GEAR POD (replaces the clamp plate + 2 screws). A streamlined pod printed WITH the root piece, 14 mm under the
            // wing, pointed front and back, its inboard side a 45-degree slope (it prints sideways). The 2.1 mm wire goes straight up a 2.6 mm
            // hole through the pod and the solid gear block to the top skin (~35 mm), and ONE #4 screw from the pod's outboard side clamps it.
            {
                const gy = gh[1];
                const zl = gl[2];
                const g = gearX;
                const ppts = [vector(s * g, gy - 24), vector(s * (g + 9), gy - 10), vector(s * (g + 9), gy + 14), vector(s * g, gy + 32), vector(s * (g - 24), gy + 14), vector(s * (g - 24), gy - 10)];
                const podB = polyPrismZ(context, pid + "podP", ppts, zl - 14, zl + 5);
                // 45-degree inboard underside (the pod prints sideways when the piece stands on its root)
                const tri = [vector(s * (g - 6), zl - 15), vector(s * (g - 50), zl - 15), vector(s * (g - 50), zl + 29)];
                opBoolean(context, pid + "podCham", { "tools" : prismY(context, pid + "podTri", tri, gy - 30, gy + 40), "targets" : podB, "operationType" : BooleanOperationType.SUBTRACTION });
                opBoolean(context, pid + "podJoin", { "tools" : qUnion([panelQ, podB]), "operationType" : BooleanOperationType.UNION });
            }

            // holes and pockets in the panel
            var cuts = [];
            // Nov 21 v4: gear wire hole (pod bottom up to the top skin) + the pod's single clamp screw pilot (from the back, 2 mm outboard of the wire)
            cuts = append(cuts, cylinderBetween(context, pid + "gearHoleV4", vector(s * gearX, gh[1], gl[2] - 15), vector(s * gearX, gh[1], gzT - 1), 1.7)); // Nov 23 late: 3.4 mm. The real gear wire is NOT 2.1 mm: on the fit test it only fits the 3.2-3.8 row, best in the 3.4 hole (~3 mm wire, likely 1/8")
            // (the screw goes in from the pod's flat OUTBOARD side, 9 mm from the wire, so a 1/2" screw reaches past it; the pilot is 2 mm behind
            // the wire so the thread bites 0.6 mm into it; this hole is vertical when the piece prints root-down)
            cuts = append(cuts, cylinderBetween(context, pid + "podClamp", vector(s * (gearX + 10), gh[1] + 2.5, gl[2] - 7), vector(s * (gearX - 6), gh[1] + 2.5, gl[2] - 7), pilotR)); // Nov 23 late: 2.5 mm off the wire axis (was 2.0) so the #4 thread bites ~0.4-0.5 mm into a ~3 mm wire
            for (var k = 0; k < 2; k += 1) // Nov 20: both tubes, blind 60-degree stop at 463.3 in L3/R3
            {
                const a0 = spA[k][si];
                const b0 = spB[k][si];
                const tAt = function(xe) { return a0 + (b0 - a0) * ((s * xe - a0[0]) / (b0[0] - a0[0])); };
                cuts = append(cuts, cylinderBetween(context, pid + ("sparHole" ~ k), a0, tAt(463.3), sparHole / 2));
                fCone(context, pid + ("sparHoleTip" ~ k), { "bottomCenter" : tAt(463.3) * mm, "topCenter" : tAt(463.3 + sparHole * 0.87) * mm, "bottomRadius" : sparHole / 2 * mm, "topRadius" : 0.2 * mm });
                cuts = append(cuts, qCreatedBy(pid + ("sparHoleTip" ~ k), EntityType.BODY));
            }
            // Nov 20: servo-wire tunnel at 62% chord, 11 mm (servo PLUG size), from the root to the servo pocket only
            const wA = pt3(root, s * halfW, wireF, camberAt(root, wireF));
            const sw = secLerp(root, tip, servoX + 6);
            const wB = pt3(sw, s * (servoX + 6), wireF, camberAt(sw, wireF));
            const wA2 = wA + (wA - wB) * (12 / (servoX + 6 - halfW));
            cuts = append(cuts, cylinderBetween(context, pid + "wireHole", wA2, wB, 5.5));
            // SG90 aileron servo pocket (23.4 x 12.8, long axis chordwise) through the bottom skin, just inboard of the
            // aileron, plus two 2 mm tab-screw holes 28 mm apart
            if (definition.ailerons)
            {
                const ss = secLerp(root, tip, servoX);
                // v2b: the servo now lies SPANWISE between the two tubes, centred on the wire tunnel (the tunnel ends in it)
                const pc = pt3(ss, 0, wireF, 0)[1] - s * 4; // Nov 21 v4: 4 mm with the tube stagger (see the pad)
                const pm = pt3(ss, 0, wireF, camberAt(ss, wireF));
                // Nov 21 v4: the SG90 sits with its tabs 3.7 mm above the lowest skin point (2.5 mm tab + 1.2 mm cover plate) and its body
                // goes 15.9 mm further up, so the pocket now runs (with 0.5 mm spare) to 20.1 mm above the skin; it used to stop at the camber
                // line and a rib crossed it, so the servo could not go in all the way
                const zlc = min(pt3(ss, s * servoX, wireF - 0.06, lowerAt(ss, wireF - 0.06))[2], pt3(ss, s * servoX, wireF + 0.06, lowerAt(ss, wireF + 0.06))[2]);
                // Nov 21 v5: the wing is only ~20.6 mm thick here and the SG90 is 22.7 mm tall, so the servo sits 1.5 mm LOWER: its tabs
                // are 0.3 mm below the lowest skin point and the cover is a low fairing (1.5 mm proud + the hump). With the servo flush the
                // corner of the case broke through the TOP skin on the left wing (the user spotted it). Now 0.86 mm+ of top skin is left.
                const zTab = zlc - 1.1; // underside of the servo tabs = top of the cover plate. Nov 22 v7: 1.1 below the skin (was 0.3): at x 371 the wing is only 18.8 mm thick, so the servo sits 0.8 deeper and the cover is 0.8 taller
                const pTop = zTab + 2.5 + 15.9 + 0.3;
                // Nov 21 v4: the servo lies CHORDWISE again, so its two tab screws (14 mm in front of / behind the centre) go into the solid pad,
                // clear of the wire tunnel that comes in from the root at the centre of the pocket's inboard side
                cuts = append(cuts, makeBox(context, pid + "servoPocket", s * (servoX - 6.4), s * (servoX + 6.4), pc - 11.7, pc + 11.7, -300, pTop));
                // 45-degree gable on the outboard end of the pocket: that end is the bridge when the piece prints root-down
                cuts = append(cuts, triPrismZ(context, pid + "servoGable", vector(s * (servoX + 5.9), pc - 11.7), vector(s * (servoX + 5.9), pc + 11.7),
                        vector(s * (servoX + 5.9 + 11.7), pc), zTab + 2.5, pTop)); // Nov 21: starts at the recess ceiling (from -200 it cut a hole in the bottom skin)
                for (var j = 0; j < 2; j += 1)
                {
                    const sys = pc + (j == 0 ? -14 : 14);
                    cuts = append(cuts, cylinderBetween(context, pid + ("servoScrew" ~ j), vector(s * servoX, sys, -300), vector(s * servoX, sys, zlc + 12), 1.0));
                }
                // Nov 21 v4: SERVO COVER (the user: "shouldn't it be covered up?"). A 1.2 mm plate cut out of the skin (so it is exactly flush)
                // with a small hollow hump that covers the part of the servo below its tabs; the servo's output boss comes out of a 13 mm hole in
                // the hump and the arm + pushrod stay outside it. The recess is 3.7 mm deep: the servo tabs sit in the top 2.5 mm and the plate
                // under them. The servo's own 2 tab screws go through the plate and the tabs into the solid pad: no new screws.
                const coverQ = makeBox(context, pid + "covT1", s * (servoX - 8.5), s * (servoX + 8.5), pc - 16.5, pc + 16.5, zTab - 1.2, zTab);
                cuts = append(cuts, makeBox(context, pid + "covT2", s * (servoX - 8.5), s * (servoX + 8.5), pc - 16.5, pc + 16.5, zlc - 6, zTab + 2.5));
                const hump = makeBox(context, pid + "covHump", s * (servoX - 7.9), s * (servoX + 7.9), pc - 13.2, pc + 13.2, zTab - 6.0, zTab - 0.6);
                opBoolean(context, pid + "covJoin", { "tools" : qUnion([coverQ, hump]), "operationType" : BooleanOperationType.UNION });
                var covHoles = [makeBox(context, pid + "covIn", s * (servoX - 6.7), s * (servoX + 6.7), pc - 12.0, pc + 12.0, zTab - 5.0, zTab + 1),
                    cylinderBetween(context, pid + "covShaft", vector(s * servoX, pc + 5.8, zTab - 10), vector(s * servoX, pc + 5.8, zTab - 3), 6.5)]; // output shaft at the rear end
                for (var j = 0; j < 2; j += 1)
                    covHoles = append(covHoles, cylinderBetween(context, pid + ("covScr" ~ j), vector(s * servoX, pc + (j == 0 ? -14 : 14), zlc - 10), vector(s * servoX, pc + (j == 0 ? -14 : 14), zlc + 3), 1.3)); // Nov 23: 2.6 clearance (was 2.4) for the servo screws
                opBoolean(context, pid + "covHoles", { "tools" : qUnion(covHoles), "targets" : coverQ, "operationType" : BooleanOperationType.SUBTRACTION });
                setProperty(context, { "entities" : coverQ, "propertyType" : PropertyType.NAME, "value" : "Servo cover " ~ (s > 0 ? "R" : "L") });
                clampQs = append(clampQs, coverQ);
            }
            opBoolean(context, pid + "cuts", {
                        "tools" : qUnion(cuts),
                        "targets" : panelQ,
                        "operationType" : BooleanOperationType.SUBTRACTION
                    });

            // Nov 21 v4: centre-joint KEYS: sockets 0.3 mm bigger than the key, 10.5 mm deep each side; the key is a separate part with two
            // pre-drilled 2.6 mm holes; a 3.5 mm clearance hole through the skin and socket wall on each side lines up with them
            for (var ci = 0; ci < 2; ci += 1)
            {
                const ks = keySpec(keyChords(s)[ci]);
                for (var t = 0; t < 2; t += 1)
                {
                    const top = t == 0;
                    const tz0 = top ? ks.zU - 5 : ks.zL + 2;
                    const tz1 = tz0 + 3;
                    const tag = pid + ("key" ~ ci ~ "_" ~ t);
                    const pocket = makeBox(context, tag + "P", s * (halfW - 12.5), s * (halfW + 12.5), ks.yc - 4.3, ks.yc + 4.3, tz0 - 0.3, tz1 + 0.3);
                    const key = makeBox(context, tag + "K", s * (halfW - 12), s * (halfW + 12), ks.yc - 4, ks.yc + 4, tz0, tz1);
                    var keyHoles = [];
                    var clr = [];
                    for (var e = 0; e < 2; e += 1)
                    {
                        // top screws 4.5 mm from the joint, bottom ones 8.5 mm: a 1/2" screw pokes out past the key into the hollow, and the top and
                        // bottom screws would meet there if they were in line
                        const xo = top ? 4.5 : 8.5;
                        const xs = s * (halfW + (e == 0 ? -xo : xo));
                        keyHoles = append(keyHoles, cylinderBetween(context, tag + ("kh" ~ e), vector(xs, ks.yc, tz0 - 1), vector(xs, ks.yc, tz1 + 1), pilotR));
                        clr = append(clr, cylinderBetween(context, tag + ("clr" ~ e), vector(xs, ks.yc, top ? 30 : bellyZ - 10), vector(xs, ks.yc, top ? tz1 + 0.15 : tz0 - 0.15), clearR));
                        clr = append(clr, cylinderBetween(context, tag + ("pb" ~ e), vector(xs, ks.yc, top ? tz0 - 0.15 : tz1 + 0.15), vector(xs, ks.yc, top ? tz0 - 4 : tz1 + 4), pilotR));
                    }
                    opBoolean(context, tag + "keyHoles", { "tools" : qUnion(keyHoles), "targets" : key, "operationType" : BooleanOperationType.SUBTRACTION });
                    opBoolean(context, tag + "sock", { "tools" : qUnion(concatenateArrays([[pocket], clr])), "targets" : qUnion([panelQ, cenQ]), "operationType" : BooleanOperationType.SUBTRACTION });
                    setProperty(context, { "entities" : key, "propertyType" : PropertyType.NAME, "value" : "Wing key " ~ (s > 0 ? "R" : "L") ~ (top ? " top" : " bottom") ~ (ci == 0 ? " front" : " rear") });
                    clampQs = append(clampQs, key);
                }
            }

            // split into 3 print sections at the joint ribs
            if (definition.split)
            {
                for (var j = 1; j <= 2; j += 1)
                {
                    const plid = pid + ("splitPlane" ~ j);
                    opPlane(context, plid, { "plane" : plane(vector(s * ribs[jointRibs[j - 1]], 0, 0) * mm, vector(1, 0, 0)) });
                    planeQs = append(planeQs, qCreatedBy(plid, EntityType.BODY));
                    opSplitPart(context, pid + ("split" ~ j), {
                                "targets" : panelQ,
                                "tool" : qCreatedBy(plid, EntityType.FACE)
                            });
                }
                // Nov 21 (the user's dad): SCREWED TAB-AND-SOCKET JOINTS between the wing pieces (L1-L2, L2-L3), on top of the tubes.
                // The inboard piece gets two 8 x 3 mm tabs (one under the top skin, one over the bottom skin) sticking 10 mm out of the
                // joint face at 65.5% chord (behind the rear tube); the outboard piece has sockets 0.3 mm bigger and 10.5 mm deep (with a
                // stop) in solid blocks (added to the cavity above, so they follow the skins). A #4 x 1/2" screw goes in from the top and
                // one from the bottom, through the socket wall and the tab, into the block on the far side of the tab.
                for (var jc = 0; jc < 4; jc += 1)
                {
                    const j = floor(jc / 2);
                    const ci = jc % 2;
                    const tj = tenonSpec(j, keyChords(s)[ci]);
                    const xj = tj.xj;
                    const yc = tj.yc;
                    for (var t = 0; t < 2; t += 1)
                    {
                        const top = t == 0;
                        const tz0 = top ? tj.zU - 5 : tj.zL + 2;
                        const tz1 = tz0 + 3;
                        const tag = pid + ("tenon" ~ j ~ "_" ~ ci ~ "_" ~ t);
                        const zMidB = top ? tj.zU - 3 : tj.zL + 3; // inside the blocks, away from the tab
                        const tL = tabLen[j];
                        const tW = tabHW[j];
                        const outP = qContainsPoint(solidQ, vector(s * (xj + tL + 2.5), yc, (tz0 + tz1) / 2) * mm);
                        const inP = qContainsPoint(solidQ, vector(s * (xj - 6), yc, (tz0 + tz1) / 2) * mm);
                        opBoolean(context, tag + "pocketCut", { "tools" : makeBox(context, tag + "P", s * (xj - 0.01), s * (xj + tL + 0.5), yc - tW - 0.3, yc + tW + 0.3, tz0 - 0.3, tz1 + 0.3), "targets" : outP, "operationType" : BooleanOperationType.SUBTRACTION });
                        // Nov 21 v5: top screw 3.5 mm, bottom screw 7 mm from the joint (scaled with the tab length), so in a thin section the
                        // two 1/2" screws can't meet (they used to be in line at 5 mm)
                        const xs = s * (xj + (top ? 3.5 : 7.0) * tL / 10);
                        // the tab gets its 2.6 mm pilot while it is still a plain box (cutting it after the union failed), then joins the piece
                        const tabB = makeBox(context, tag + "T", s * (xj - 0.5), s * (xj + tL), yc - tW, yc + tW, tz0, tz1);
                        opBoolean(context, tag + "tabPilot", { "tools" : cylinderBetween(context, tag + "pil", vector(xs, yc, tz0 - 1), vector(xs, yc, tz1 + 1), pilotR), "targets" : tabB, "operationType" : BooleanOperationType.SUBTRACTION });
                        opBoolean(context, tag + "tabJoin", { "tools" : qUnion([inP, tabB]), "operationType" : BooleanOperationType.UNION });
                        const zEnt = top ? tj.zU + 2 : tj.zL - 2;
                        const tabP = qContainsPoint(solidQ, vector(s * (xj + 5), yc, (tz0 + tz1) / 2) * mm);
                        // clearance (3.5) from outside through the skin and socket wall into the socket gap; then the pilot (2.6) through the
                        // tab and 1.5 mm on into the block on the far side. Each is a separate cut so each has only the bodies it touches.
                        opBoolean(context, tag + "clrCut", { "tools" : cylinderBetween(context, tag + "clr", vector(xs, yc, zEnt), vector(xs, yc, top ? tz1 + 0.15 : tz0 - 0.15), clearR),
                                    "targets" : outP, "operationType" : BooleanOperationType.SUBTRACTION });
                        opBoolean(context, tag + "pilBlk", { "tools" : cylinderBetween(context, tag + "pil2", vector(xs, yc, top ? tz0 - 0.15 : tz1 + 0.15), vector(xs, yc, top ? tz0 - 1.5 : tz1 + 1.5), pilotR),
                                    "targets" : outP, "operationType" : BooleanOperationType.SUBTRACTION });
                    }
                }
            }
        }

        // ================= Nov 22 v7: GREENTECH MISSION POD with SEED-DROP BAY =================
        // Streamlined pod under the wing centre. Three bays, front to back: CAMERA bay (y -140..-118, the camera looks forward through the
        // front window), SEED HOPPER (y -114..-56, centred on the balance point y -85 / 56 mm behind the LE) with two bomb-bay DOORS in its
        // floor, and the REAR bay (y -56..-26) with the door servo (upright, shaft down through the floor) and the downward IR sensor
        // window. Section: flat top against the belly, vertical sides, 45-degree chamfers; the hopper/rear bays are 32 mm deep with a
        // 37 mm flat floor (46 wide). A 9 x 5 mm wire CONDUIT runs along the top right corner of the hopper from the rear bay to the camera
        // bay; all pod wires leave the camera bay through an 8 mm passage up through the wing centre into the cabin (y -129).
        // Prints upside down (open top on the bed). Doors print flat (inner face down). 3 x M3 x 14 screws from below into M3 heat-set
        // inserts in the wing centre (2 beside the camera, 1 in the hopper's rear wall).
        {
            const ys = [-140, -130, -118, -114, -56, -26, -18, -12];
            const hws = [15, 19.5, 23, 23, 23, 23, 10, 6];
            const Ds = [26, 26, 26, 32, 32, 32, 10, 4];
            const secPts = function(hw, D, zt) {
                const cc = D >= 32 ? 4.5 : min(12, 0.46 * D); // hopper / rear bay: 4.5 mm chamfer -> 37 mm flat floor for the doors
                return [vector(-hw, zt), vector(hw, zt), vector(hw, zt - (D - cc)), vector(hw - cc, zt - D), vector(-(hw - cc), zt - D), vector(-hw, zt - (D - cc))];
            };
            const lidT = 2.0;
            const zt = bellyZ - 0.25 - lidT; // the pod's rim; the removable 2 mm LID sits on it, clamped against the wing centre
            const zb = zt - 32; // outer face of the hopper / rear-bay floor
            const za = zb - 4.5; // door hinge axis height: the knuckle (OD 4.5) top sits 2.25 below the floor, under the 45-degree chamfer of the door arm (prints flat)
            const hx = 16.8; // hinge axis x (+/-)
            const yd0 = -109; // door opening (and doors) fore / aft
            const yd1 = -61;
            var skQ = [];
            var hullQ = {};
            for (var L3 in ["A", "B0", "B1", "B2", "C0", "C1", "D0", "D1"]) // A = the pod; B0..B2 clip the screw bosses, C0/C1 the camera rails, D0/D1 the bulkheads
            {
                var segs = [];
                for (var i = 0; i < size(ys) - 1; i += 1)
                {
                    const pa = polySketchY(context, id + ("podSk" ~ L3 ~ "_" ~ i ~ "a"), secPts(hws[i], Ds[i], zt), ys[i]);
                    const pz = polySketchY(context, id + ("podSk" ~ L3 ~ "_" ~ i ~ "b"), secPts(hws[i + 1], Ds[i + 1], zt), ys[i + 1]);
                    skQ = concatenateArrays([skQ, [qCreatedBy(id + ("podSk" ~ L3 ~ "_" ~ i ~ "a"), EntityType.BODY), qCreatedBy(id + ("podSk" ~ L3 ~ "_" ~ i ~ "b"), EntityType.BODY)]]);
                    opLoft(context, id + ("podLoft" ~ L3 ~ "_" ~ i), { "profileSubqueries" : [pa, pz], "bodyType" : ToolBodyType.SOLID });
                    segs = append(segs, qCreatedBy(id + ("podLoft" ~ L3 ~ "_" ~ i), EntityType.BODY));
                }
                opBoolean(context, id + ("podLoft" ~ L3), { "tools" : qUnion(segs), "operationType" : BooleanOperationType.UNION });
                hullQ[L3] = qUnion(segs);
            }
            opDeleteBodies(context, id + "podSkDel", { "entities" : qUnion(skQ) });
            const podQ = hullQ["A"];
            opShell(context, id + "podShell", {
                        "entities" : qCoincidesWithPlane(qOwnedByBody(podQ, EntityType.FACE), plane(vector(0, 0, zt) * mm, vector(0, 0, 1))),
                        "thickness" : -1.2 * mm
                    });
            var bossKeep = [];
            for (var pb = 0; pb < 3; pb += 1)
            {
                const px = podPts[pb][0];
                const py = podPts[pb][1];
                const bc = cylinderBetween(context, id + ("podScrBoss" ~ pb), vector(px, py, zt - 40), vector(px, py, zt + 1), 5.0);
                const lq = hullQ["B" ~ pb];
                opBoolean(context, id + ("podBossClip" ~ pb), { "tools" : qUnion([lq, bc]), "operationType" : BooleanOperationType.INTERSECTION });
                bossKeep = append(bossKeep, qUnion([lq, bc, qCreatedBy(id + ("podBossClip" ~ pb), EntityType.BODY)]));
            }
            // CAMERA RAILS: two 2 mm walls from the rim down to the floor either side of the camera (x +/-10.9..12.9, y -137..-119),
            // clipped to the hull; each with a zip-tie slot
            for (var e = 0; e < 2; e += 1)
            {
                const sx = e == 0 ? -1 : 1;
                const rail = makeBox(context, id + ("podRail" ~ e), sx * 10.9, sx * 12.9, -137, -119, zt - 30, zt);
                const lq = hullQ["C" ~ e];
                opBoolean(context, id + ("podRailClip" ~ e), { "tools" : qUnion([lq, rail]), "operationType" : BooleanOperationType.INTERSECTION });
                bossKeep = append(bossKeep, qUnion([lq, rail, qCreatedBy(id + ("podRailClip" ~ e), EntityType.BODY)]));
            }
            // BULKHEADS (1.2 mm) between the camera bay and the hopper (y -114) and between the hopper and the rear bay (y -56), clipped to the hull
            for (var e = 0; e < 2; e += 1)
            {
                const bk = makeBox(context, id + ("podBulk" ~ e), -30, 30, e == 0 ? -114 : -56, e == 0 ? -112.8 : -54.8, zt - 40, zt);
                const lq = hullQ["D" ~ e];
                opBoolean(context, id + ("podBulkClip" ~ e), { "tools" : qUnion([lq, bk]), "operationType" : BooleanOperationType.INTERSECTION });
                bossKeep = append(bossKeep, qUnion([lq, bk, qCreatedBy(id + ("podBulkClip" ~ e), EntityType.BODY)]));
            }
            // REAR BAY WEBS: two 1 mm walls at x +/-13 from the rim to the floor (they stand on the bed in the rim-down print and split the
            // 37 mm floor bridge into 24 mm), 1.5 mm each side of the 23 mm servo body; the servo zip tie passes through a slot in each web
            // Nov 23: SG90 (9 g, tabs cut off) lies along y with its shaft down at (0, -46): ONE web at x -9.5..-8.5 (left of the servo);
            // the floor bridge from it to the right wall is ~26 mm. The IR sensor sits right of the servo at (12.5, -35.5).
            bossKeep = append(bossKeep, makeBox(context, id + "podRearWeb0", -9.5, -8.5, -55, -27, zb + 1.1, zt));
            // WIRE CONDUIT along the hopper's top right corner: floor plate + inner wall, open at both ends (cut below), closed by the lid
            bossKeep = append(bossKeep, makeBox(context, id + "podCondFloor", 11.4, 22.5, -113.5, -56.5, zt - 6.2, zt - 5.0));
            bossKeep = append(bossKeep, makeBox(context, id + "podCondWall", 11.4, 12.6, -113.5, -56.5, zt - 6.2, zt));
            // FUNNEL wedges (45 degrees) along the door opening's edges inside the hopper, so no seed ball rests on the floor strips
            bossKeep = append(bossKeep, prismY(context, id + "podWedgeR", [vector(15, zb + 1.1), vector(21.9, zb + 1.1), vector(21.9, zb + 8.0)], yd0, yd1));
            bossKeep = append(bossKeep, prismY(context, id + "podWedgeL", [vector(-15, zb + 1.1), vector(-21.9, zb + 8.0), vector(-21.9, zb + 1.1)], yd0, yd1));
            bossKeep = append(bossKeep, prismX(context, id + "podWedgeF", [vector(yd0, zb + 1.1), vector(-112.9, zb + 1.1), vector(-112.9, zb + 5.0)], -17, 17)); // leans on the front bulkhead
            bossKeep = append(bossKeep, prismX(context, id + "podWedgeA", [vector(yd1, zb + 1.1), vector(-55.9, zb + 1.1), vector(-55.9, zb + 6.0)], -17, 17)); // leans on the rear bulkhead
            // DOOR HINGES, fixed side: knuckles (OD 4.5) under the floor at x +/-16.8, each on a neck that widens at 45 degrees
            // (the pod prints rim-down, so the knuckles grow upward from the floor). Pattern along y: fixed / door / fixed / door / fixed / door
            // ... the rear door knuckle continues as a shaft that carries the crank, then a last fixed knuckle behind the crank.
            const fixedSpans = [[-113, -105], [-96.2, -88.2], [-79.4, -71.4], [-40.6, -35.6]];
            const doorSpans = [[-104.6, -96.6], [-87.8, -79.8], [-71, -41]];
            for (var si = 0; si < 2; si += 1)
            {
                const sx = si == 0 ? 1 : -1;
                for (var fk = 0; fk < size(fixedSpans); fk += 1)
                {
                    const sp = fixedSpans[fk];
                    bossKeep = append(bossKeep, cylinderBetween(context, id + ("podFixK" ~ si ~ "_" ~ fk), vector(sx * hx, sp[0], za), vector(sx * hx, sp[1], za), 2.25));
                    const nk = [vector(sx * (hx - 1.4), zb + 0.6), vector(sx * (hx + 1.4), zb + 0.6), vector(sx * (hx + 2.25), zb - 0.85), vector(sx * (hx + 2.25), za),
                        vector(sx * (hx - 2.25), za), vector(sx * (hx - 2.25), zb - 0.85)];
                    bossKeep = append(bossKeep, prismY(context, id + ("podFixN" ~ si ~ "_" ~ fk), sx > 0 ? nk : reverse(nk), sp[0], sp[1]));
                }
            }
            opBoolean(context, id + "podBossJoin", { "tools" : qUnion(concatenateArrays([[podQ], bossKeep])), "operationType" : BooleanOperationType.UNION });
            var podCuts = [];
            for (var pb = 0; pb < 3; pb += 1)
            {
                const px = podPts[pb][0];
                const py = podPts[pb][1];
                podCuts = append(podCuts, cylinderBetween(context, id + ("podScrClr" ~ pb), vector(px, py, zt - 40), vector(px, py, zt + 1), 1.75));
                podCuts = append(podCuts, cylinderBetween(context, id + ("podScrHead" ~ pb), vector(px, py, zt - 40), vector(px, py, zt - 6), 3.2)); // head seat 6 mm below the rim: M3 x 14 (through the 2 mm lid)
            }
            // camera window in the flat front face (21 x 15 mm opening, centred 13 mm down), 2 air inlets beside its top corners
            podCuts = append(podCuts, makeBox(context, id + "podCamWin", -10.5, 10.5, -146, -134, zt - 21, zt - 6));
            for (var e = 0; e < 2; e += 1)
                podCuts = append(podCuts, cylinderBetween(context, id + ("podAirIn" ~ e), vector(e == 0 ? -12 : 12, -146, zt - 5), vector(e == 0 ? -12 : 12, -134, zt - 5), 1.8));
            // zip-tie slots: 1 in each camera rail (y -128)
            for (var e = 0; e < 2; e += 1)
            {
                const sx = e == 0 ? -1 : 1;
                podCuts = append(podCuts, makeBox(context, id + ("podRailSlot" ~ e), sx * 10, sx * 14, -130.5, -125.5, zt - 15, zt - 12));
            }
            // SEED DOOR OPENING in the hopper floor (30 x 48 mm)
            podCuts = append(podCuts, makeBox(context, id + "podDoorOpen", -15, 15, yd0, yd1, zb - 8, zb + 5.5));
            // conduit openings through the hopper's front and rear walls
            podCuts = append(podCuts, makeBox(context, id + "podCondF", 12.6, 21.8, -115, -112, zt - 5.0, zt + 0.5));
            podCuts = append(podCuts, makeBox(context, id + "podCondA", 12.6, 21.8, -57, -54, zt - 5.0, zt + 0.5));
            // REAR BAY: door-servo shaft hole (9 mm) through the floor at y -46, 2 zip-tie slots beside the servo body, IR sensor window
            // (10 mm) at y -32 with 2 zip-tie slots, small air outlet at the tail tip; the servo zip tie goes through the two web slots (y -46, 6-10 mm above the floor)
            podCuts = append(podCuts, cylinderBetween(context, id + "podSrvShaft", vector(0, -44, zb - 8), vector(0, -44, zb + 5), 6.3)); // Nov 23: 12.6 mm for the SG90 gear boss (11.8); shaft at y -44 so the body clears the (0,-55) screw boss
            for (var e = 0; e < 2; e += 1)
            {
                const sx = e == 0 ? -1 : 1;
                podCuts = append(podCuts, makeBox(context, id + ("podSrvSlot" ~ e), sx * 6.4, sx * 8.4, -45.5, -42.5, zb - 8, zb + 5)); // Nov 23: zip-tie slots through the floor either side of the SG90
                podCuts = append(podCuts, makeBox(context, id + ("podIrSlot" ~ e), 10, 15, e == 0 ? -45.1 : -28.3, e == 0 ? -42.7 : -25.9, zb - 8, zb + 5)); // IR board zip-tie slots (front / back)
            }
            podCuts = append(podCuts, cylinderBetween(context, id + "podDownWin", vector(12.2, -35.5, zb - 8), vector(12.2, -35.5, zb + 5), 5)); // Nov 23: moved beside the SG90
            podCuts = append(podCuts, cylinderBetween(context, id + "podAirOut", vector(0, -18.5, zt - 2.2), vector(0, -8, zt - 2.2), 1.6));
            // hinge clearance for the door knuckles (r 2.75 along the door spans) and the pin hole (Nov 23: 2.0 mm for a 1.2 mm steel wire pin, same as the aileron hinges; was 2.3 for filament)
            for (var si = 0; si < 2; si += 1)
            {
                const sx = si == 0 ? 1 : -1;
                for (var dk = 0; dk < size(doorSpans); dk += 1)
                    podCuts = append(podCuts, cylinderBetween(context, id + ("podDoorClr" ~ si ~ "_" ~ dk), vector(sx * hx, doorSpans[dk][0] - 0.4, za), vector(sx * hx, doorSpans[dk][1] + 0.4, za), 2.75));
                podCuts = append(podCuts, cylinderBetween(context, id + ("podPin" ~ si), vector(sx * hx, -116, za), vector(sx * hx, -34, za), 0.9)); // Nov 23 late: 1.8 (Bambu)
            }
            opBoolean(context, id + "podCuts", { "tools" : qUnion(podCuts), "targets" : podQ, "operationType" : BooleanOperationType.SUBTRACTION });

            // SEED DOORS: 1.5 mm plates flush in the opening (0.4 mm gaps), hinged along their OUTER edges on the axis at x +/-16.8 under the
            // floor. Each door has 3 knuckles on arms under the plate; the rear knuckle runs on as a shaft (y -71..-41) with a CRANK pointing
            // down-outboard (tip 5 mm from the axis) for the pushrod. One 5 g servo in the rear bay (shaft down, horn 5 mm radius, arms along
            // y, +/-45 degrees) pulls both cranks inward through two 1.2 mm Z-bent wires (15.8 mm between holes): both doors swing down 90.
            // The left door has a 0.8 mm tongue under the right door's edge, so the right door can't be sucked open on its own.
            for (var si = 0; si < 2; si += 1)
            {
                const sx = si == 0 ? 1 : -1;
                const dtag = id + ("door" ~ si);
                var dq = [makeBox(context, dtag + "plate", sx * 0.8, sx * 14.6, yd0 + 0.4, yd1 - 0.4, zb, zb + 1.5)]; // 1.6 mm gap at the centre: the inner edges dip 0.4 mm past the centre line while opening
                // 45-degree bevel on the top inner edge (its corner swings furthest toward the other door)
                opBoolean(context, dtag + "bevel", { "tools" : prismY(context, dtag + "bevelP", sx > 0 ? [vector(0.5, zb + 1.6), vector(0.5, zb + 0.1), vector(2.0, zb + 1.6)] : [vector(-0.5, zb + 1.6), vector(-2.0, zb + 1.6), vector(-0.5, zb + 0.1)], yd0, yd1), "targets" : dq[0], "operationType" : BooleanOperationType.SUBTRACTION });
                for (var dk = 0; dk < size(doorSpans); dk += 1)
                {
                    const sp = doorSpans[dk];
                    const armEnd = min(sp[1], yd1 - 0.4);
                    // arm: hangs under the plate from x 12 to the axis, 45-degree chamfer where it leaves the plate (it prints with the plate down)
                    const arm = [vector(sx * 12.0, zb + 0.5), vector(sx * 14.6, zb + 0.5), vector(sx * 14.6, zb), vector(sx * hx, zb - 2.2), vector(sx * hx, za - 2.25), vector(sx * 12.0, za - 2.25)];
                    dq = append(dq, prismY(context, dtag + ("arm" ~ dk), sx > 0 ? arm : reverse(arm), sp[0] + 0.2, armEnd));
                    dq = append(dq, cylinderBetween(context, dtag + ("knk" ~ dk), vector(sx * hx, sp[0] + 0.2, za), vector(sx * hx, sp[1] - 0.2, za), 2.25));
                    // 45-degree wedge under the knuckle's outer side (its print underside)
                    const wd = [vector(sx * hx, za + 2.25), vector(sx * (hx + 2.25), za), vector(sx * hx, za)];
                    dq = append(dq, prismY(context, dtag + ("wdg" ~ dk), sx > 0 ? wd : reverse(wd), sp[0] + 0.2, sp[1] - 0.2));
                }
                // crank on the shaft: R at y -51..-48, L at y -44..-41; tip 5 mm from the axis at 65 degrees below outboard-horizontal
                const cy = si == 0 ? -49.5 : -42.5;
                const tipX = sx * (hx + 5.5 * cos(65 * degree)); // crank tip 5.5 mm from the axis, 65 degrees below outboard-horizontal (horn radius 6, horn 2.2 mm under the floor)
                const tipZ = za - 5.5 * sin(65 * degree);
                const dxn = tipX - sx * hx;
                const dzn = tipZ - za;
                const nn = vector(-dzn, dxn) / 5.5 * 1.6; // half-width 1.6 normal to the crank
                const ck = [vector(sx * hx - nn[0], za - nn[1]), vector(sx * hx + nn[0], za + nn[1]), vector(tipX + nn[0], tipZ + nn[1]), vector(tipX - nn[0], tipZ - nn[1])];
                dq = append(dq, prismY(context, dtag + "crank", sx > 0 ? ck : reverse(ck), cy - 1.5, cy + 1.5));
                dq = append(dq, cylinderBetween(context, dtag + "crankTip", vector(tipX, cy - 1.5, tipZ), vector(tipX, cy + 1.5, tipZ), 2.6));
                if (si == 1)
                {
                    dq = append(dq, makeBox(context, dtag + "tongueA", -2.0, -0.8, yd0 + 2, yd1 - 2, zb - 1.4, zb + 0.6)); // root of the tongue, in the left plate
                    dq = append(dq, makeBox(context, dtag + "tongueB", -0.9, 2.2, yd0 + 2, yd1 - 2, zb - 1.4, zb - 0.4)); // 1 mm tongue 0.4 under the right door's edge
                }
                opBoolean(context, dtag + "join", { "tools" : qUnion(dq), "operationType" : BooleanOperationType.UNION });
                const doorQ = dq[0];
                opBoolean(context, dtag + "holes", { "tools" : qUnion([cylinderBetween(context, dtag + "pinH", vector(sx * hx, -116, za), vector(sx * hx, -34, za), 0.9), // Nov 23 late: 1.8 (Bambu)
                                    cylinderBetween(context, dtag + "tipH", vector(tipX, cy - 3, tipZ), vector(tipX, cy + 3, tipZ), 0.9)]), // Nov 23 late: 1.8 (Bambu)
                            "targets" : doorQ, "operationType" : BooleanOperationType.SUBTRACTION });
                setProperty(context, { "entities" : doorQ, "propertyType" : PropertyType.NAME, "value" : "Seed door " ~ (sx > 0 ? "R" : "L") });
                clampQs = append(clampQs, doorQ);
            }
            // LID: a 2 mm plate with the pod's top outline, 3 screw holes and the 8 mm wire passage over the camera bay
            {
                const outline = [vector(-15, -140), vector(15, -140), vector(19.5, -130), vector(23, -118), vector(23, -26), vector(10, -18),
                    vector(6, -12), vector(-6, -12), vector(-10, -18), vector(-23, -26), vector(-23, -118), vector(-19.5, -130)];
                const lidQ = polyPrismZ(context, id + "podLid", outline, zt, zt + lidT);
                var lidCuts = [];
                for (var pb = 0; pb < 3; pb += 1)
                    lidCuts = append(lidCuts, cylinderBetween(context, id + ("podLidScr" ~ pb), vector(podPts[pb][0], podPts[pb][1], zt - 1), vector(podPts[pb][0], podPts[pb][1], zt + lidT + 1), 1.75));
                for (var wx in [-2.5, 2.5])
                    lidCuts = append(lidCuts, cylinderBetween(context, id + ("podLidWire" ~ (wx > 0 ? "A" : "B")), vector(wx, wirePassY, zt - 1), vector(wx, wirePassY, zt + lidT + 1), 3.7));
                lidCuts = append(lidCuts, makeBox(context, id + "podLidWireM", -2.5, 2.5, wirePassY - 3.7, wirePassY + 3.7, zt - 1, zt + lidT + 1));
                opBoolean(context, id + "podLidCuts", { "tools" : qUnion(lidCuts), "targets" : lidQ, "operationType" : BooleanOperationType.SUBTRACTION });
                setProperty(context, { "entities" : lidQ, "propertyType" : PropertyType.NAME, "value" : "Mission pod lid" });
                clampQs = append(clampQs, lidQ);
            }
            setProperty(context, { "entities" : podQ, "propertyType" : PropertyType.NAME, "value" : "Mission pod (camera + seed bay)" });
            clampQs = append(clampQs, podQ);
        }

        // ================= Clean up and name the pieces =================
        try silent
        {
            opDeleteBodies(context, id + "deleteSheets", {
                        "entities" : qUnion([qSketchFilter(qCreatedBy(id, EntityType.BODY), SketchObject.YES), qUnion(planeQs)])
                    });
        }
        const extraQ = qUnion(concatenateArrays([clampQs, strapQs]));
        // (keys and servo covers are named where they are made)
        for (var q in evaluateQuery(context, qSubtraction(solidQ, extraQ)))
        {
            const bb = evBox3d(context, { "topology" : q, "tight" : false });
            const xc = (bb.minCorner[0] + bb.maxCorner[0]) / 2 / mm;
            const dy = (bb.maxCorner[1] - bb.minCorner[1]) / mm;
            var nm = "Wing center";
            if (abs(xc) > halfW - 1)
            {
                const sd = xc > 0 ? "R" : "L";
                if (dy < 0.6 * cT)
                {
                    nm = "Aileron " ~ sd;
                }
                else if (!definition.split)
                {
                    nm = "Wing " ~ sd;
                }
                else if (abs(xc) < ribs[1])
                {
                    nm = "Wing " ~ sd ~ "1 - root";
                }
                else if (abs(xc) < ribs[3])
                {
                    nm = "Wing " ~ sd ~ "2";
                }
                else
                {
                    nm = "Wing " ~ sd ~ "3 - tip";
                }
            }
            setProperty(context, { "entities" : q, "propertyType" : PropertyType.NAME, "value" : nm });
        }
    });

