FeatureScript 3095;
import(path : "onshape/std/common.fs", version : "3095.0");
import(path : "onshape/std/geometry.fs", version : "3095.0");

// Cessna 400 Corvalis-style TAIL for the GreenTech RC plane. Companion to the Cessna Fuselage / Cessna Wing features.
// Fits the fuselage exactly (global axes: Y aft, Z up, X right; station s = Y + 482.5):
//  - horizontal stabilizer slides through the 7 mm stab slot (stations 820..950, Z 18..25): 130 mm root chord,
//    6.5 mm thick at the centre, symmetric NACA 0005 -> 0007, straight trailing edge, swept leading edge, 330 mm span
//  - fin tang (5 mm thick) drops into the 5.2 mm fin slot (stations 840..958) behind the dorsal strake; fin is a swept
//    NACA 0006.5 -> 0008, 180 mm tall, with the rudder overhanging the tail cone like the Corvalis
//  - elevators (35% chord, 1 mm hinge gap, tape hinge) and rudder (35% chord) as separate hollow parts, with
//    control-horn screw holes (right elevator underside, rudder left side; pushrods exit the fuselage there)
//  - 3 mm carbon joiner rod through the stab (40% chord) ties the 3 stab print pieces together; 2 mm music-wire
//    hole along the elevator hinge line joins the two elevator halves through the stab centre
//  - everything is a 0.5 mm single skin (LW-PLA) with 0.6 mm ribs; stab tips are swept back (Cessna 400 style)
// Prints: Stab center (70 wide), Stab L/R (130), Elevator L/R, Fin (one piece, 180 tall), Rudder.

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
    const m = sec.m == undefined ? 0.02 : sec.m;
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
    const yt = 5 * sec.t * (0.2969 * sqrt(f) - 0.1260 * f - 0.3516 * f ^ 2 + 0.2843 * f ^ 3 - 0.1015 * f ^ 4) + f * ((sec.te == undefined ? 0.3 : sec.te) / sec.c);
    return camberAt(sec, f) - yt * sec.c;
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
            "t" : a.t + (b.t - a.t) * f,
            "te" : (a.te == undefined ? 0.3 : a.te) + ((b.te == undefined ? 0.3 : b.te) - (a.te == undefined ? 0.3 : a.te)) * f, // Nov 21: TE half-thickness
            "m" : a.m == undefined ? 0.02 : a.m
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
    return nacaPoints(sec.m == undefined ? 0.02 : sec.m, 0.4, sec.t, sec.c, sec.te == undefined ? 0.3 : sec.te, 36);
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

function cylinderBetween(context is Context, id is Id, a is Vector, b is Vector, r) returns Query
{
    fCylinder(context, id, {
                "bottomCenter" : a * millimeter,
                "topCenter" : b * millimeter,
                "radius" : r * millimeter
            });
    return qCreatedBy(id, EntityType.BODY);
}

// Planform corner tools for a swept Cessna 400 tip: big rounded LE corner, small TE corner; originally a semi-ellipse (spanwise semi-axis tipLen - d,
// chordwise semi-axis c/2 - d, centred on the mid-chord at x = halfSpan - tipLen). Extruded through Z.
function tipCorners(context is Context, id is Id, s, root is map, tip is map, halfSpan, tipLen, d) returns Query
{
    const xt = halfSpan - tipLen;
    const st = secLerp(root, tip, xt);
    const yle = pt3(st, 0, 0, 0)[1];
    const yte = pt3(st, 0, 1, 0)[1];
    const ymid = (yle + yte) / 2;
    const a = tipLen - 0.5 - d; // ends 0.5 mm short of the loft end face so no sliver face is left
    const b = (yte - yle) / 2 - d;
    const topPlane = plane(vector(0, 0, -200) * millimeter, vector(0, 0, 1), vector(1, 0, 0));
    var tools = [];
    for (var side = 0; side < 2; side += 1)
    {
        const sg = side == 0 ? -1 : 1; // -1: leading-edge corner, +1: trailing-edge corner
        // swept-back LE (big rounded corner out to 55% chord), nearly straight TE (small corner): Cessna 400 style tip
        const ymidS = side == 0 ? yle + (d > 0 ? 0.85 : 0.55) * (yte - yle) : yte - 0.15 * (yte - yle);
        const bS = side == 0 ? ymidS - yle - d : yte - ymidS - d;
        var arc = [];
        for (var i = 0; i <= 10; i += 1)
        {
            const ph = (90 * i / 10) * degree;
            arc = append(arc, vector(s * (xt + a * sin(ph)), ymidS + sg * bS * cos(ph)) * millimeter);
        }
        const far = ymidS + sg * (bS + d + 30);
        const sk = newSketchOnPlane(context, id + ("sk" ~ side), { "sketchPlane" : topPlane });
        skFitSpline(sk, "arc", { "points" : arc });
        skLineSegment(sk, "l1", { "start" : arc[10], "end" : vector(s * (halfSpan + 10), ymidS) * millimeter });
        skLineSegment(sk, "l2", { "start" : vector(s * (halfSpan + 10), ymidS) * millimeter, "end" : vector(s * (halfSpan + 10), far) * millimeter });
        skLineSegment(sk, "l3", { "start" : vector(s * (halfSpan + 10), far) * millimeter, "end" : vector(s * xt, far) * millimeter });
        skLineSegment(sk, "l4", { "start" : vector(s * xt, far) * millimeter, "end" : arc[0] });
        skSolve(sk);
        opExtrude(context, id + ("ex" ~ side), {
                    "entities" : qSketchRegion(id + ("sk" ~ side)),
                    "direction" : vector(0, 0, 1),
                    "endBound" : BoundingType.BLIND,
                    "endDepth" : 300 * millimeter
                });
        tools = append(tools, qCreatedBy(id + ("ex" ~ side), EntityType.BODY));
    }
    return qUnion(tools);
}


// Closed profile on an arbitrary plane (items are (u, v) mm pairs in that plane's sketch coordinates)
function drawProfileOn(context is Context, id is Id, sketchPlane is Plane, items is array) returns Query
{
    const sk = newSketchOnPlane(context, id, { "sketchPlane" : sketchPlane });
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

// horizontal plane at height z: sketch u = global Y (chord), v = -X (thickness) -- used for the fin sections
function finPlane(z) returns Plane
{
    return plane(vector(0, 0, z) * millimeter, vector(0, 0, 1), vector(0, 1, 0));
}

// Control-surface prism in the side view (fin / rudder): quad between the hinge line and the TE, from z1 to z2,
// extruded across X. (s1, z1) and (s2, z2) are the hinge points, (e1, e2) the TE + 5 mm.
function sidePrism(context is Context, id is Id, h1, z1, h2, z2, e1, e2) returns Query
{
    const pl = plane(vector(-200, 0, 0) * millimeter, vector(1, 0, 0), vector(0, 1, 0));
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : pl });
    const c = [vector(h1, z1), vector(h2, z2), vector(e2, z2), vector(e1, z1)];
    for (var i = 0; i < 4; i += 1)
    {
        skLineSegment(sk, "l" ~ i, { "start" : c[i] * millimeter, "end" : c[(i + 1) % 4] * millimeter });
    }
    skSolve(sk);
    opExtrude(context, id + "ex", {
                "entities" : qSketchRegion(id + "sk"),
                "direction" : vector(1, 0, 0),
                "endBound" : BoundingType.BLIND,
                "endDepth" : 400 * millimeter
            });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

// Control-surface prism in the top view (stab / elevator): quad between the hinge line and the TE, from x1 to x2
// Nov 24: prism from any plan polygon (mm, global X/Y), Z -200..100
function polyTop(context is Context, id is Id, pts is array) returns Query
{
    const pl = plane(vector(0, 0, -200) * millimeter, vector(0, 0, 1), vector(1, 0, 0));
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : pl });
    for (var i = 0; i < size(pts); i += 1)
        skLineSegment(sk, "l" ~ i, { "start" : pts[i] * millimeter, "end" : pts[(i + 1) % size(pts)] * millimeter });
    skSolve(sk);
    opExtrude(context, id + "ex", { "entities" : qSketchRegion(id + "sk"), "direction" : vector(0, 0, 1), "endBound" : BoundingType.BLIND, "endDepth" : 300 * millimeter });
    return qCreatedBy(id + "ex", EntityType.BODY);
}
// Nov 24: prism from any side-view polygon (mm, global Y/Z), X -200..200
function polySide(context is Context, id is Id, pts is array) returns Query
{
    const pl = plane(vector(-200, 0, 0) * millimeter, vector(1, 0, 0), vector(0, 1, 0));
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : pl });
    for (var i = 0; i < size(pts); i += 1)
        skLineSegment(sk, "l" ~ i, { "start" : pts[i] * millimeter, "end" : pts[(i + 1) % size(pts)] * millimeter });
    skSolve(sk);
    opExtrude(context, id + "ex", { "entities" : qSketchRegion(id + "sk"), "direction" : vector(1, 0, 0), "endBound" : BoundingType.BLIND, "endDepth" : 400 * millimeter });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

function topPrism(context is Context, id is Id, x1, h1, x2, h2, e1, e2) returns Query
{
    const pl = plane(vector(0, 0, -200) * millimeter, vector(0, 0, 1), vector(1, 0, 0));
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : pl });
    const c = [vector(x1, h1), vector(x2, h2), vector(x2, e2), vector(x1, e1)];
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

// Nov 20: prism from (u, v) points, extruded along the plane normal from w0 to w1. axis: "X" -> (u, v) = (Y, Z);
// "Y" -> (u, v) = (X, Z); "Z" -> (u, v) = (X, Y)
function prismAx(context is Context, id is Id, axis is string, pts is array, w0, w1) returns Query
{
    var pl;
    if (axis == "X")
        pl = plane(vector(w0, 0, 0) * millimeter, vector(1, 0, 0), vector(0, 1, 0));
    else if (axis == "Y")
        pl = plane(vector(0, w0, 0) * millimeter, vector(0, -1, 0), vector(1, 0, 0));
    else
        pl = plane(vector(0, 0, w0) * millimeter, vector(0, 0, 1), vector(1, 0, 0));
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : pl });
    for (var i = 0; i < size(pts); i += 1)
        skLineSegment(sk, "l" ~ i, { "start" : pts[i] * millimeter, "end" : pts[(i + 1) % size(pts)] * millimeter });
    skSolve(sk);
    opExtrude(context, id + "ex", { "entities" : qSketchRegion(id + "sk"), "direction" : axis == "X" ? vector(1, 0, 0) : (axis == "Y" ? vector(0, 1, 0) : vector(0, 0, 1)),
                "endBound" : BoundingType.BLIND, "endDepth" : (w1 - w0) * millimeter });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

// Nov 20: thin wall (thickness t) between two points (u, v) of the plane given by axis, extruded w0..w1
function wallAx(context is Context, id is Id, axis is string, p1 is Vector, p2 is Vector, t, w0, w1) returns Query
{
    const d = p2 - p1;
    const n = vector(-d[1], d[0]) / sqrt(d[0] ^ 2 + d[1] ^ 2) * (t / 2);
    return prismAx(context, id, axis, [p1 + n, p2 + n, p2 - n, p1 - n], w0, w1);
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
    leAft0, leAft1, neck0, neck1, tear is boolean, extraPin is Query, pinBack, pinFwd, rPinFixed, movTrim, cutAx, cutRad, glueWin is boolean)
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
            // Nov 30: movTrim shortens only the MOVING knuckles at both ends; cutAx / cutRad grow only the clearance cut in the
            // MOVING surface round each fixed knuckle (the fixed part's knuckles and cuts stay exactly as before)
            const cyl = i == 0 ? cylinderBetween(context, tag + "cyl", a + n * s0, a + n * s1, rK) : cylinderBetween(context, tag + "cyl", a + n * (s0 + movTrim), a + n * (s1 - movTrim), movTrim > 0 ? 1.95 : rK) /* Nov 30: elevator knuckle OD 3.9 (0.55 mm from the stab cut) */;
            const cutQ = i == 0 ? cylinderBetween(context, tag + "cut", a + n * (d - cutAx), a + n * (d + kLen + 0.4 + cutAx), rCut + cutRad) : cylinderBetween(context, tag + "cut", a + n * d, a + n * (d + kLen + 0.4), rCut);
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
    opBoolean(context, id + "movCut", { "tools" : qUnion(movCut), "targets" : movQ, "operationType" : BooleanOperationType.SUBTRACTION });
    opBoolean(context, id + "fixedCut", { "tools" : qUnion(fixedCut), "targets" : fixedQ, "operationType" : BooleanOperationType.SUBTRACTION });
    opBoolean(context, id + "movAdd", { "tools" : qUnion(concatenateArrays([[movQ], movAdd])), "operationType" : BooleanOperationType.UNION }); // the surface first: it keeps its identity
    opBoolean(context, id + "fixedAdd", { "tools" : qUnion(concatenateArrays([[fixedQ], fixedAdd])), "operationType" : BooleanOperationType.UNION });
    // pin hole: rPinFixed through the fixed parts (free fit), rPin through the moving surface (glue fit)
    opBoolean(context, id + "pinF", {
                "tools" : cylinderBetween(context, id + "pinHoleF", a - n * pinBack, b + n * pinFwd, rPinFixed),
                "targets" : qUnion(concatenateArrays([[fixedQ, extraPin], fixedAdd])),
                "operationType" : BooleanOperationType.SUBTRACTION
            });
    opBoolean(context, id + "pinM", {
                "tools" : cylinderBetween(context, id + "pinHoleM", a - n * pinBack, b + n * pinFwd, rPin),
                "targets" : qUnion(concatenateArrays([[movQ], movAdd])),
                "operationType" : BooleanOperationType.SUBTRACTION
            });
    // Nov 30: glue window: a 1.4 mm hole (prints ~1.1) from the top of each moving knuckle into the pin bore, so epoxy goes
    // INTO the knuckle after the rod is in (none squeezes out into the fixed knuckles)
    if (glueWin)
    {
        var gw = [];
        for (var p = 0; p < size(starts); p += 1)
        {
            const mid = starts[p] + (kLen + 0.4) + 0.2 + kLen / 2;
            gw = append(gw, cylinderBetween(context, id + ("glueWin" ~ p), a + n * mid, a + n * mid + up * 6, 0.7));
        }
        opBoolean(context, id + "glueWinCut", { "tools" : qUnion(gw), "targets" : movQ, "operationType" : BooleanOperationType.SUBTRACTION });
    }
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


// Measured top-skin shape of the Cessna Fuselage body over the tail cone (raycast on the finished part, 2026-10-27):
// [station, crown Z, k] with the skin at Z = crown - k * x^2 across the centreline (x in mm). Shared by the dorsal fairing
// (fuselage) and the fin root saddle (tail) so both meet the real skin, not the straight-line section interpolation.
const ROOF_TAB = [[690, 61.4, 0.008], [730, 56.5, 0.0094], [770, 53.4, 0.012], [800, 51.9, 0.014], [821, 51.0, 0.015], [840, 50.2, 0.016],
        [860, 49.55, 0.024], [880, 48.9, 0.027], [900, 48.2, 0.031], [911, 47.9, 0.033], [930, 47.3, 0.037], [958, 46.5, 0.047], [975, 46.0, 0.055]];
function roofAt(s) returns array
{
    var i = 0;
    while (i < size(ROOF_TAB) - 2 && ROOF_TAB[i + 1][0] < s)
        i += 1;
    const a = ROOF_TAB[i];
    const b = ROOF_TAB[i + 1];
    const f = (s - a[0]) / (b[0] - a[0]);
    return [a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f];
}
function roofZ(s, x) returns number
{
    const r = roofAt(s);
    return r[0] - r[1] * x * x;
}

annotation { "Feature Type Name" : "Cessna Tail" }
export const cessnaTail = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Stabilizer span" }
        isLength(definition.stabSpan, { (millimeter) : [150, 330, 800] } as LengthBoundSpec);

        annotation { "Name" : "Stabilizer tip chord" }
        isLength(definition.stabTipChord, { (millimeter) : [40, 80, 200] } as LengthBoundSpec);

        annotation { "Name" : "Fin height (above the fuselage)" }
        isLength(definition.finHeight, { (millimeter) : [80, 180, 400] } as LengthBoundSpec);

        annotation { "Name" : "Fin tip chord" }
        isLength(definition.finTipChord, { (millimeter) : [30, 60, 200] } as LengthBoundSpec);

        annotation { "Name" : "Fin leading-edge sweep (tip aft of root)" }
        isLength(definition.finSweep, { (millimeter) : [0, 95, 250] } as LengthBoundSpec);

        annotation { "Name" : "Wall thickness" }
        isLength(definition.wall, { (millimeter) : [0.4, 0.8, 3.0] } as LengthBoundSpec);

        annotation { "Name" : "Control surface chord fraction" }
        isReal(definition.csFrac, { (unitless) : [0.2, 0.35, 0.5] } as RealBoundSpec);

        annotation { "Name" : "Debug: stop after stage (0 = build all)" }
        isInteger(definition.debugStage, { (unitless) : [0, 0, 30] } as IntegerBoundSpec);
    }
    {
        const mm = millimeter;
        const L = 482.5;
        const solidQ = qBodyType(qCreatedBy(id, EntityType.BODY), BodyType.SOLID);
        const wall = max(definition.wall / mm, 1.0); // Nov 21: at least 1.0 mm (was 0.5, then 0.8)
        const cs = definition.csFrac;

        // ---------- Fuselage interface ----------
        const stabSlotLE = 820;   // stations
        const stabSlotTE = 950;
        const stabZ = 21.5;       // slot Z 18..25 -> mid-plane
        const finSlotLE = 840;
        const finSlotTE = 958;
        const finRootZ = 52;      // fuselage top is ~48..50 over the fin slot; the 5 mm tang goes down to Z 27
        const cenHalf = 35;       // stab centre piece half width (fuselage is +/-25 wide here)

        // ================= HORIZONTAL STABILIZER =================
        const halfSpan = definition.stabSpan / mm / 2;
        const cRoot = stabSlotTE - stabSlotLE;
        const cTip = definition.stabTipChord / mm;
        const sRoot = { "x" : 0, "c" : cRoot, "yLE" : stabSlotLE - L, "zPiv" : stabZ, "ang" : 0 * degree, "t" : 0.05, "m" : 0 };
        const sTip = { "x" : halfSpan, "c" : cTip, "yLE" : stabSlotTE - L - cTip, "zPiv" : stabZ, "ang" : 0 * degree, "t" : 0.07, "m" : 0, "te" : 0.9 }; // Nov 21: 1.8 mm TE at the tip (prints broke)
        const tipLen = 0.5 * cTip; // swept tip in planform, Cessna 400 style
        const elvX1 = cenHalf + 2;
        const elvX2 = halfSpan - tipLen - 4;
        const ribMid = cenHalf + (halfSpan - cenHalf) / 2;
        // the elevator hinge pin runs straight across the whole stab (constant Y), so one 2 mm rod joins both elevators
        const pinY = pt3(secLerp(sRoot, sTip, elvX2 - 1.0), 0, 1 - cs + 0.02, 0)[1];
        const pinFrac = function(sec) { return (pinY - sec.yLE) / sec.c; };
        var cenHalves = [];

        for (var si = 0; si < 2; si += 1)
        {
            const s = si == 0 ? 1 : -1;
            const sid = si == 0 ? "R" : "L";
            const pid = id + ("stab" ~ sid);
            // centre half (0 .. cenHalf) and outer panel (cenHalf .. tip)
            const p0 = drawProfile(context, pid + "p0", 0, outerItems(sRoot));
            const pc = drawProfile(context, pid + "pc", s * cenHalf, outerItems(secLerp(sRoot, sTip, cenHalf)));
            const cenQ = loftTwo(context, pid + "cenLoft", p0, pc);
            const pc2 = drawProfile(context, pid + "pc2", s * cenHalf, outerItems(secLerp(sRoot, sTip, cenHalf)));
            const pt = drawProfile(context, pid + "pt", s * halfSpan, outerItems(sTip));
            const outQ = loftTwo(context, pid + "outLoft", pc2, pt);
            if (definition.debugStage == 1)
                continue;
            opBoolean(context, pid + "tipTrim", {
                        "tools" : tipCorners(context, pid + "tipOuter", s, sRoot, sTip, halfSpan, tipLen, 0),
                        "targets" : outQ,
                        "operationType" : BooleanOperationType.SUBTRACTION
                    });
            // cavities: centre cell, two outer cells (rib at ribMid), tip cell trimmed with the inset ellipse
            const cellBounds = [[-0.3, cenHalf - 0.8], [cenHalf + 0.8, ribMid + 0.3], [ribMid - 0.3, halfSpan - 10.5]]; // Nov 21 handoff: solid last 10 mm (the tips broke) // Nov 11: mid rib = zigzag too (below) // Nov 11: the flat mid wall is replaced by a zigzag wall (below)
            var cells = [];
            for (var c = 0; c < 3; c += 1)
            {
                const xa = cellBounds[c][0];
                const xb = cellBounds[c][1];
                const sa = secLerp(sRoot, sTip, xa);
                const sb = secLerp(sRoot, sTip, xb);
                const hiA = c == 0 ? 0.80 : (c == 1 ? pinFrac(sa) - 0.04 : 0.56); // inner cell follows the straight hinge; tip cell stops at 56% (cavity >= 2 mm thick) (Nov 21 handoff)
                const hiB = c == 0 ? 0.80 : (c == 1 ? pinFrac(sb) - 0.04 : 0.56);
                const loC = c == 2 ? 0.06 : 0.03;
                const ca = drawProfile(context, pid + ("cellA" ~ c), s * xa, innerItems(sa, wall, loC, hiA));
                const cb = drawProfile(context, pid + ("cellB" ~ c), s * xb, innerItems(sb, wall, loC, hiB));
                cells = append(cells, loftTwo(context, pid + ("cell" ~ c), ca, cb));
            }
            opBoolean(context, pid + "tipCellTrim", {
                        "tools" : tipCorners(context, pid + "tipInner", s, sRoot, sTip, halfSpan, tipLen, wall),
                        "targets" : cells[2],
                        "operationType" : BooleanOperationType.SUBTRACTION
                    });
            if (definition.debugStage == 2)
                continue;
            // Nov 11: ONE straight 3 mm carbon rod (300 mm, uncut) across the whole stab at Y 405, mid-plane (the old 40%-chord V
            // needed two rods whose outer ends floated in the tip cell with nothing holding them). Each outer end stops blind in a
            // solid block; the block's underside is a cone because Stab L/R print standing on their root face.
            const rodY = 405;
            const rodE = 150.3; // hole cylinder ends here; the rod end seats ~0.2-0.6 mm up the 60-degree cone (printed holes run ~0.4 small) -> a 300 mm rod fits with ~1 mm play, up to ~301 mm
            const rodP = function(x) { return vector(x, rodY, stabZ); };
            // the block's underside is a wedge whose edge runs skin to skin (a cone tip floated in the cavity: the slicer flagged it)
            const wSk = newSketchOnPlane(context, pid + "rodWedgeSk", { "sketchPlane" : plane(vector(0, 0, stabZ - 10) * mm, vector(0, 0, 1), vector(1, 0, 0)) });
            const wP = [vector(s * (rodE - 12 + 0.01), rodY - 2.8), vector(s * (rodE - 12 + 0.01), rodY + 2.8), vector(s * (rodE - 15.2), rodY)];
            for (var k = 0; k < 3; k += 1)
                skLineSegment(wSk, "l" ~ k, { "start" : wP[k] * mm, "end" : wP[(k + 1) % 3] * mm });
            skSolve(wSk);
            opExtrude(context, pid + "rodBlockCone", { "entities" : qSketchRegion(pid + "rodWedgeSk"), "direction" : vector(0, 0, 1), "endBound" : BoundingType.BLIND, "endDepth" : 20 * mm });
            opBoolean(context, pid + "rodBlockCut", {
                        "tools" : qUnion([cylinderBetween(context, pid + "rodBlock", rodP(s * (rodE - 12)), rodP(s * (rodE + 4.4)), 2.8), qCreatedBy(pid + "rodBlockCone", EntityType.BODY)]),
                        "targets" : qUnion(cells),
                        "operationType" : BooleanOperationType.SUBTRACTION
                    });
            // Nov 11: mid wall of the stab centre as a 0.8 mm zigzag (50-degree faces). The old flat wall printed as a bridge (the
            // centre stands on its end) and the bridge covered the rod holes; the zigzag needs no bridging and is stiffer.
            for (var zw = 0; zw < 2; zw += 1)
            {
                const zx = zw == 0 ? 0 : s * ribMid; // stab-centre mid wall, then the outer panel's mid rib (both printed as bridges)
                const kZ = 1.19;
                const tZ = 1.05;
                const pz = 4.0;
                const y0 = sRoot.yLE - 6;
                const nT = ceil((cRoot + 12) / pz);
                const zs = newSketchOnPlane(context, pid + ("midSk" ~ zw), { "sketchPlane" : plane(vector(0, 0, stabZ - 10) * mm, vector(0, 0, 1), vector(1, 0, 0)) });
                var lp = [];
                for (var k = 0; k <= nT; k += 1)
                    lp = append(lp, vector(zx + (k % 2 == 0 ? -kZ * pz / 2 : kZ * pz / 2) - tZ / 2, y0 + k * pz));
                for (var k = nT; k >= 0; k -= 1)
                    lp = append(lp, vector(zx + (k % 2 == 0 ? -kZ * pz / 2 : kZ * pz / 2) + tZ / 2, y0 + k * pz));
                for (var k = 0; k < size(lp); k += 1)
                    skLineSegment(zs, "l" ~ k, { "start" : lp[k] * mm, "end" : lp[(k + 1) % size(lp)] * mm });
                skSolve(zs);
                opExtrude(context, pid + ("midExt" ~ zw), {
                            "entities" : qSketchRegion(pid + ("midSk" ~ zw)),
                            "direction" : vector(0, 0, 1),
                            "endBound" : BoundingType.BLIND,
                            "endDepth" : 20 * mm
                        });
                opBoolean(context, pid + ("midCut" ~ zw), { "tools" : qCreatedBy(pid + ("midExt" ~ zw), EntityType.BODY), "targets" : zw == 0 ? cells[0] : qUnion([cells[1], cells[2]]), "operationType" : BooleanOperationType.SUBTRACTION });
            }
            // Nov 11: two solid bosses for the #4 self-tapping screws that come up from the tail body's belly (stations 840 / 870).
            // Double teardrop (45-degree points both ways along X) because the centre may print standing on either end.
            for (var bi = 0; bi < 2; bi += 1)
            {
                const by = (bi == 0 ? 840 : 870) - L;
                fCylinder(context, pid + ("scrBossC" ~ bi), { "bottomCenter" : vector(0, by, stabZ - 10) * mm, "topCenter" : vector(0, by, stabZ + 10) * mm, "radius" : 4 * mm });
                const bsk = newSketchOnPlane(context, pid + ("scrBossSk" ~ bi), { "sketchPlane" : plane(vector(0, 0, stabZ - 10) * mm, vector(0, 0, 1), vector(1, 0, 0)) });
                const bp = [vector(-5.66, by), vector(-2.83, by - 2.83), vector(2.83, by - 2.83), vector(5.66, by), vector(2.83, by + 2.83), vector(-2.83, by + 2.83)];
                for (var k = 0; k < 6; k += 1)
                    skLineSegment(bsk, "l" ~ k, { "start" : bp[k] * mm, "end" : bp[(k + 1) % 6] * mm });
                skSolve(bsk);
                opExtrude(context, pid + ("scrBossX" ~ bi), { "entities" : qSketchRegion(pid + ("scrBossSk" ~ bi)), "direction" : vector(0, 0, 1), "endBound" : BoundingType.BLIND, "endDepth" : 20 * mm });
                opBoolean(context, pid + ("scrBossCut" ~ bi), { "tools" : qUnion([qCreatedBy(pid + ("scrBossC" ~ bi), EntityType.BODY), qCreatedBy(pid + ("scrBossX" ~ bi), EntityType.BODY)]), "targets" : cells[0], "operationType" : BooleanOperationType.SUBTRACTION });
            }
            // Nov 20: (1) a 1 mm sleeve + a skin-to-skin web along the 3 mm rod through every stab cell; (2) a 0.8 mm zigzag truss
            // between the 15%-chord line and the rod in the outer panel (legs lean <= 45 degrees: Stab L/R print standing on the root);
            // (3) solid pads where the joint straps screw on (hexagon ends = 45-degree points, so either print direction works)
            var stTools = [cylinderBetween(context, pid + "rodSleeve", rodP(-s * 1), rodP(s * (rodE + 2)), 2.8),
                    makeBox(context, pid + "rodWeb", -s * 1, s * (rodE + 2), rodY - 0.6, rodY + 0.6, stabZ - 10, stabZ + 10)];
            // Nov 21: ribs across the stab every 25 mm (the zigzag is gone); each one is a short bridge (the stab is 6 mm thick)
            for (var xr = 12.0; xr < halfSpan - tipLen - 3; xr += 25)
            {
                if (abs(xr - cenHalf) > 4 && abs(xr - ribMid) > 4)
                    stTools = append(stTools, makeBox(context, pid + ("stRib" ~ round(xr)), s * (xr - 0.4), s * (xr + 0.4), -400, 400, stabZ - 10, stabZ + 10));
            }
            // Nov 21 v5: the straps are gone. Solid blocks round the 2 internal joint pegs (front 18% / rear 40% chord), 12 mm each side
            // of the joint, skin to skin (the stab is only ~6 mm thick there)
            const jSec = secLerp(sRoot, sTip, cenHalf);
            const pegYs = [jSec.yLE + 0.18 * jSec.c, jSec.yLE + 0.40 * jSec.c];
            for (var pi = 0; pi < 2; pi += 1)
                stTools = append(stTools, makeBox(context, pid + ("pegBlk" ~ pi), s * (cenHalf - 12), s * (cenHalf + 12), pegYs[pi] - 6, pegYs[pi] + 6, stabZ - 10, stabZ + 10));
            opBoolean(context, pid + "stabSupport", { "tools" : qUnion(stTools), "targets" : qUnion(cells), "operationType" : BooleanOperationType.SUBTRACTION });
            opBoolean(context, pid + "cenHollow", { "tools" : cells[0], "targets" : cenQ, "operationType" : BooleanOperationType.SUBTRACTION });
            opBoolean(context, pid + "outHollow", { "tools" : qUnion([cells[1], cells[2]]), "targets" : outQ, "operationType" : BooleanOperationType.SUBTRACTION });

            if (definition.debugStage == 3)
                continue;
            // elevator: cut from the solid TE wedge of the outer panel, 1 mm gap, then hollowed
            const s1 = secLerp(sRoot, sTip, elvX1);
            const s2 = secLerp(sRoot, sTip, elvX2);
            const h1 = pinY - 0.02 * s1.c;
            const h2 = pinY - 0.02 * s2.c;
            const e1 = pt3(s1, 0, 1, 0)[1] + 5;
            const e2 = pt3(s2, 0, 1, 0)[1] + 5;
            const gap = 1.0;
            const keep = topPrism(context, pid + "elvKeep", s * (elvX1 + gap), h1 + gap, s * (elvX2 - gap), h2 + gap, e1, e2); // Nov 25: user wants straight elevator ends (tight gap); the stab tip over the elevator gets a PAINTED support instead
            const elvQ = insidePiece(context, pid + "elv", outQ, keep, solidQ);
            opBoolean(context, pid + "elvRemove", {
                        "tools" : topPrism(context, pid + "elvCut", s * elvX1, h1, s * elvX2, h2, e1, e2),
                        "targets" : outQ,
                        "operationType" : BooleanOperationType.SUBTRACTION
                    });
            const ea = secLerp(sRoot, sTip, elvX1 + gap + 1.0);
            const eb = secLerp(sRoot, sTip, elvX2 - gap - 1.0);
            const ia = drawProfile(context, pid + "elvInA", s * (elvX1 + gap + 1.0), innerItems(ea, wall, pinFrac(ea) + 0.035, pinFrac(ea) + 0.09));
            const ib = drawProfile(context, pid + "elvInB", s * (elvX2 - gap - 1.0), innerItems(eb, wall, pinFrac(eb) + 0.035, pinFrac(eb) + 0.09));
            // Nov 20: the elevator stays SOLID (it is thin; the hollow version was flimsy)


            if (definition.debugStage == 4)
                continue;
            // joiner rod (3.2 mm hole, 40% chord) through centre + outer; elevator joiner wire (2.2 mm) just behind the hinge
            // Nov 11: straight rod hole (3.6 mm, prints ~3.2 for the 3 mm rod) from 2 mm past the centreline to the blind stop
            fCone(context, pid + "rodTip", { "bottomCenter" : rodP(s * rodE) * mm, "topCenter" : rodP(s * (rodE + 2.75 * 0.87)) * mm, "bottomRadius" : 1.375 * mm, "topRadius" : 0.2 * mm });
            // Nov 11: 2.6 mm pilot holes (prints ~2.2) for the two #4 stab screws
            for (var bi = 0; bi < 2; bi += 1)
            {
                const by = (bi == 0 ? 840 : 870) - L;
                fCylinder(context, pid + ("scrPilot" ~ bi), { "bottomCenter" : vector(0, by, stabZ - 10) * mm, "topCenter" : vector(0, by, stabZ + 10) * mm, "radius" : 1.3 * mm });
                opBoolean(context, pid + ("scrPilotCut" ~ bi), { "tools" : qCreatedBy(pid + ("scrPilot" ~ bi), EntityType.BODY), "targets" : cenQ, "operationType" : BooleanOperationType.SUBTRACTION });
            }
            opBoolean(context, pid + "rodCut", {
                        "tools" : qUnion([cylinderBetween(context, pid + "rodHole", rodP(-s * 2), rodP(s * rodE), 1.375) /* Nov 23 late: 2.75 mm for a 2 mm CARBON rod (I have no 3 mm rod; 2.75 fit best on the Ender fit test) */, qCreatedBy(pid + "rodTip", EntityType.BODY)]),
                        "targets" : qUnion([cenQ, outQ]),
                        "operationType" : BooleanOperationType.SUBTRACTION
                    });
            if (definition.debugStage == 9)
                continue;
            // control horn on the right elevator half only (the joiner wire drives the left half): 3 mm plate under the
            // inner end, near the fuselage; 1.6 mm hole for the pushrod clevis
            if (si == 0)
            {
                const xh = elvX1 + 10; // Nov 21: 6 mm further out (was + 4): the thicker horn's inner gusset reached into the stab
                const sh = secLerp(sRoot, sTip, xh);
                const hA = pt3(sh, 0, 0.77, lowerAt(sh, 0.77));
                const hB = pt3(sh, 0, 0.87, lowerAt(sh, 0.87));
                const hzLow = min(hA[2], hB[2]);
                // Nov 20: the horn snapped off: 5 mm thick (was 3) with 45-degree gussets both sides
                const hornQ = makeBox(context, pid + "hornBox", s * (xh - 2.5), s * (xh + 2.5), hA[1], hB[1], hzLow - 12, max(hA[2], hB[2]) + 1.0);
                var gusQ = [];
                for (var g = 0; g < 2; g += 1)
                {
                    const gs = g == 0 ? 1 : -1;
                    const gx0 = s * xh + gs * 2.4;
                    gusQ = append(gusQ, prismAx(context, pid + ("hornGus" ~ g), "Y", [vector(gx0, hzLow - 5), vector(gx0, hzLow + 0.8), vector(gx0 + gs * 5.8, hzLow + 0.8)], hA[1] + 1, hB[1] - 1));
                }
                opBoolean(context, pid + "hornHoleCut", {
                            "tools" : cylinderBetween(context, pid + "hornHole", vector(s * (xh - 3), (hA[1] + hB[1]) / 2, hzLow - 7), vector(s * (xh + 3), (hA[1] + hB[1]) / 2, hzLow - 7), 1.0), // 2.0 mm (prints ~1.6) for the 1.2 mm Z-wire
                            "targets" : hornQ,
                            "operationType" : BooleanOperationType.SUBTRACTION
                        });
                opBoolean(context, pid + "hornAdd", {
                            "tools" : qUnion(concatenateArrays([[elvQ, hornQ], gusQ])),
                            "operationType" : BooleanOperationType.UNION
                        });
                setProperty(context, { "entities" : qUnion([elvQ, hornQ]), "propertyType" : PropertyType.NAME, "value" : "Elevator " ~ sid });
            }
            setProperty(context, { "entities" : cenQ, "propertyType" : PropertyType.NAME, "value" : "Stab center" });
            // ---- printed pin hinge on the joiner-wire line (hinge + 2% chord): the 2 mm joiner wire is the hinge pin, glued into the
            // elevator knuckles (2.2 mm hole) and free in the stab knuckles and the centre piece (2.3 mm hole, inserted from the stab tip).
            // 3 pairs of 8 mm knuckles, OD 4 (the stab is only 4.2-4.5 mm thick at the hinge). Stab knuckles get a neck across the gap.
            const ea1 = secLerp(sRoot, sTip, elvX1 + gap);
            const ea2 = secLerp(sRoot, sTip, elvX2 - gap);
            const hp1 = pt3(ea1, s * (elvX1 + gap), pinFrac(ea1), 0);
            const hp2 = pt3(ea2, s * (elvX2 - gap), pinFrac(ea2), 0);
            const elvLen = elvX2 - elvX1 - 2 * gap;
            pinHinge(context, pid + "hinge", outQ, elvQ, hp1, hp2, vector(0, 0, 1), [2, (elvLen - 16.8) / 2, elvLen - 18.8], 8, 2.1, 2.5, 1.325, // Nov 9 (after a test print): 2.65 mm glue hole / 2.75 mm free hole for the 2 mm rod, knuckles OD 4.2
                1 - 0.02 * ea1.c, 1 - 0.02 * ea2.c, 0.02 * ea1.c + 2, 0.02 * ea2.c + 2, false, cenQ, elvX1 + gap + 2, halfSpan + 5 - (elvX2 - gap), 1.375,
                0.6, 0.6, 0.4, true); // Nov 30 (smooth elevators v8): elevator knuckles 6.8 long (0.8 mm end gaps, were 0.2), 0.8 mm round the stab knuckles (was 0.4), glue windows
            // Nov 21 v5: STAB JOINT PEGS INSIDE, like the wing (the screwed-on straps are gone). Two loose PLA pegs per joint,
            // 16 x 6 x 2 mm at mid-thickness, front at 18% and rear at 40% chord, half in the stab centre and half in Stab L/R. Sockets
            // 0.3 mm bigger, 8.5 mm deep each side. M2 x 5 self-tapping screws: the front peg's 2 from the top, the rear peg's 2 from the
            // bottom, at 4 mm each side of the joint. Clearance 2.6 through the skin, pilot 1.8 in the peg (and 1.1 mm on into the block).
            for (var pi = 0; pi < 2; pi += 1)
            {
                const yk = pegYs[pi];
                const top = pi == 0;
                const tag = pid + ("peg" ~ pi);
                const sock = makeBox(context, tag + "S", s * (cenHalf - 8.5), s * (cenHalf + 8.5), yk - 3.3, yk + 3.3, stabZ - 1.3, stabZ + 1.3);
                const peg = makeBox(context, tag + "K", s * (cenHalf - 8), s * (cenHalf + 8), yk - 3, yk + 3, stabZ - 1, stabZ + 1);
                var pegHoles = [];
                var holes = [sock];
                for (var e = 0; e < 2; e += 1)
                {
                    const xs = s * (cenHalf + (e == 0 ? -4 : 4));
                    pegHoles = append(pegHoles, cylinderBetween(context, tag + ("ph" ~ e), vector(xs, yk, stabZ - 2), vector(xs, yk, stabZ + 2), 0.9));
                    holes = append(holes, cylinderBetween(context, tag + ("clr" ~ e), vector(xs, yk, top ? stabZ + 12 : stabZ - 12), vector(xs, yk, top ? stabZ + 1.15 : stabZ - 1.15), 1.3));
                    holes = append(holes, cylinderBetween(context, tag + ("pb" ~ e), vector(xs, yk, top ? stabZ - 1.15 : stabZ + 1.15), vector(xs, yk, top ? stabZ - 2.4 : stabZ + 2.4), 0.9));
                }
                opBoolean(context, tag + "pegHoles", { "tools" : qUnion(pegHoles), "targets" : peg, "operationType" : BooleanOperationType.SUBTRACTION });
                opBoolean(context, tag + "sockets", { "tools" : qUnion(holes), "targets" : qUnion([cenQ, outQ]), "operationType" : BooleanOperationType.SUBTRACTION });
                setProperty(context, { "entities" : peg, "propertyType" : PropertyType.NAME, "value" : "Stab peg " ~ sid ~ (top ? " front" : " rear") });
            }
            const sm = secLerp(sRoot, sTip, cenHalf + 20);
            setProperty(context, { "entities" : qContainsPoint(solidQ, pt3(sm, s * (cenHalf + 20), 0.012, 0) * mm), "propertyType" : PropertyType.NAME, "value" : "Stab " ~ sid });
            const em = secLerp(sRoot, sTip, (elvX1 + elvX2) / 2);
            setProperty(context, { "entities" : qContainsPoint(solidQ, pt3(em, s * (elvX1 + elvX2) / 2, 0.95, 0) * mm), "propertyType" : PropertyType.NAME, "value" : "Elevator " ~ sid });
            cenHalves = append(cenHalves, cenQ);
        }
        if (definition.debugStage > 0 && definition.debugStage <= 5)
            return;
        // merge the two centre halves into one piece
        opBoolean(context, id + "cenMerge", {
                    "tools" : qUnion(cenHalves),
                    "operationType" : BooleanOperationType.UNION
                });

        // ================= FIN + RUDDER =================
        const finH = definition.finHeight / mm;
        const fRootC = finSlotTE - finSlotLE;
        const fTipC = definition.finTipChord / mm;
        const fRoot = { "x" : finRootZ, "c" : fRootC, "yLE" : finSlotLE - L, "zPiv" : 0, "ang" : 0 * degree, "t" : 0.065, "m" : 0, "te" : 0.6 }; // Nov 21: 1.2 mm TE
        const fTip = { "x" : finRootZ + finH, "c" : fTipC, "yLE" : finSlotLE - L + definition.finSweep / mm, "zPiv" : 0, "ang" : 0 * degree, "t" : 0.09, "m" : 0, "te" : 0.8 }; // Nov 21: thicker tip (t 0.08 -> 0.09) and 1.6 mm TE
        const fid = id + "fin";
        const fr = drawProfileOn(context, fid + "root", finPlane(finRootZ), outerItems(fRoot));
        const ft = drawProfileOn(context, fid + "tip", finPlane(finRootZ + finH), outerItems(fTip));
        const finLoft = loftTwo(context, fid + "loft", fr, ft);
        // tang into the fin slot (5 mm thick, 2 mm clearance in length)
        fCuboid(context, fid + "tang", {
                    "corner1" : vector(-2.5, finSlotLE + 1.5 - L, 27) * mm,
                    "corner2" : vector(2.5, finSlotTE - 1.5 - L, finRootZ + 1) * mm
                });
        opBoolean(context, fid + "tangUnion", {
                    "tools" : qUnion([finLoft, qCreatedBy(fid + "tang", EntityType.BODY)]),
                    "operationType" : BooleanOperationType.UNION
                });
        // ---- root saddle: the root section is extended straight down and cut to the measured fuselage top skin + 0.3 mm,
        // so the fin sits on the body with no gap or step (the fuselage's root collar wraps this with 0.3 mm clearance)
        if (definition.debugStage == 11)
            return;
        // outline inset 0.12 mm so the saddle's sides never coincide with the fin's own surface (tangent contact breaks the union)
        const sadRaw = offsetLoop(outerPts(fRoot), 0.12);
        var sadPts = [];
        for (var p in sadRaw)
            sadPts = append(sadPts, toSketch(fRoot, p));
        const sadProf = drawProfileOn(context, fid + "sadProf", finPlane(finRootZ + 0.5), [{ "kind" : "spline", "pts" : sadPts }, { "kind" : "line", "pts" : [sadPts[size(sadPts) - 1], sadPts[0]] }]);
        if (definition.debugStage == 12)
            return;
        opExtrude(context, fid + "saddle", {
                    "entities" : sadProf,
                    "direction" : vector(0, 0, -1),
                    "endBound" : BoundingType.BLIND,
                    "endDepth" : 13 * mm
                });
        if (definition.debugStage == 13)
            return;
        var roofProf = [];
        var roofSk = [];
        for (var i = 0; i < 5; i += 1)
        {
            const s = 830 + 35 * i; // 830 .. 970
            const sid = fid + ("roofSk" ~ i);
            const sk = newSketchOnPlane(context, sid, { "sketchPlane" : plane(vector(0, s - L, 0) * mm, vector(0, -1, 0), vector(1, 0, 0)) });
            var top = [];
            for (var x = -12; x <= 12; x += 3)
                top = append(top, vector(x, roofZ(s, x) + 0.3) * mm);
            skFitSpline(sk, "roof", { "points" : top });
            skLineSegment(sk, "r", { "start" : top[size(top) - 1], "end" : vector(12, 20) * mm });
            skLineSegment(sk, "b", { "start" : vector(12, 20) * mm, "end" : vector(-12, 20) * mm });
            skLineSegment(sk, "l", { "start" : vector(-12, 20) * mm, "end" : top[0] });
            skSolve(sk);
            roofProf = append(roofProf, qSketchRegion(sid));
            roofSk = append(roofSk, qCreatedBy(sid, EntityType.BODY));
        }
        opLoft(context, fid + "roofTool", { "profileSubqueries" : roofProf, "bodyType" : ToolBodyType.SOLID });
        opDeleteBodies(context, fid + "roofSkDel", { "entities" : qUnion(roofSk) });
        if (definition.debugStage == 14)
            return;
        opBoolean(context, fid + "saddleCut", {
                    "tools" : qCreatedBy(fid + "roofTool", EntityType.BODY),
                    "targets" : qCreatedBy(fid + "saddle", EntityType.BODY),
                    "operationType" : BooleanOperationType.SUBTRACTION
                });
        if (definition.debugStage == 15)
            return;
        opBoolean(context, fid + "saddleUnion", {
                    "tools" : qUnion([finLoft, qCreatedBy(fid + "tang", EntityType.BODY), qCreatedBy(fid + "saddle", EntityType.BODY)]),
                    "operationType" : BooleanOperationType.UNION
                });
        const finQ = qUnion([finLoft, qCreatedBy(fid + "tang", EntityType.BODY), qCreatedBy(fid + "saddle", EntityType.BODY)]);
        if (definition.debugStage == 6)
            return;
        // fin cells (ribs at 1/3 and 2/3 height), cavity stops ahead of the rudder hinge
        const fz = [finRootZ + 0.8, finRootZ + finH / 3 - 0.3, finRootZ + finH / 3 + 0.3, finRootZ + 2 * finH / 3 - 0.3, finRootZ + 2 * finH / 3 + 0.3, finRootZ + finH - 6]; // Nov 21: top 6 mm solid (was a 0.6 mm cap that broke)
        var fcells = [];
        for (var c = 0; c < 3; c += 1)
        {
            const za = fz[2 * c];
            const zb = fz[2 * c + 1];
            const sa = secLerp(fRoot, fTip, za);
            const sb = secLerp(fRoot, fTip, zb);
            const hiF = c == 0 ? 0.61 : (c == 1 ? 0.57 : 0.50); // Nov 21 handoff: the cavity stops where the section is still >= 4 mm thick: 61 / 57 / 50 % up the fin
            const ca = drawProfileOn(context, fid + ("cellA" ~ c), finPlane(za), innerItems(sa, wall, 0.05, hiF));
            const cb = drawProfileOn(context, fid + ("cellB" ~ c), finPlane(zb), innerItems(sb, wall, 0.05, hiF));
            fcells = append(fcells, loftTwo(context, fid + ("cell" ~ c), ca, cb));
        }
        // Nov 20: the fin caved in when squeezed: two upright skin-to-skin webs (12% and 55% chord) and a 0.8 mm zigzag truss
        // between them, every leg leaning <= 45 degrees (the fin prints standing on its tang)
        {
            const yAt = function(z, f) { const q = secLerp(fRoot, fTip, z); return q.yLE + f * q.c; };
            const zA = finRootZ + 0.5;
            const zE = finRootZ + finH - 1;
            var fTools = [];
            for (var wi = 0; wi < 2; wi += 1)
            {
                const f = wi == 0 ? 0.12 : 0.55;
                fTools = append(fTools, wallAx(context, fid + ("web" ~ wi), "X", vector(yAt(zA, f), zA), vector(yAt(zE, f), zE), 1.0, -20, 20));
            }
            // Nov 21: a 3rd upright web at 35% chord and a level rib every 20 mm up the fin (replaces the zigzag); in the upright print each
            // rib is a short bridge between the webs (<= ~25 mm) and only ~7 mm across the fin's thickness
            {
                const f = 0.35;
                fTools = append(fTools, wallAx(context, fid + "web35", "X", vector(yAt(zA, f), zA), vector(yAt(zE, f), zE), 1.0, -20, 20));
            }
            for (var zr = finRootZ + 12.0; zr < finRootZ + finH - 4; zr += 20)
                fTools = append(fTools, makeBox(context, fid + ("rib" ~ round(zr)), -20, 20, -400, 400, zr - 0.5, zr + 0.5));
            opBoolean(context, fid + "finSupport", { "tools" : qUnion(fTools), "targets" : qUnion(fcells), "operationType" : BooleanOperationType.SUBTRACTION });
        }
        opBoolean(context, fid + "hollow", { "tools" : qUnion(fcells), "targets" : finQ, "operationType" : BooleanOperationType.SUBTRACTION });
        if (definition.debugStage == 7)
            return;
        // rudder: from 3 mm above the fin root to 2 mm below the tip
        const rz1 = finRootZ + 3;
        const rz2 = finRootZ + finH - 9; // Nov 22: a SOLID 8 mm fin cap over the rudder (was a 1 mm strip that broke; I want the cap kept)
        const q1 = secLerp(fRoot, fTip, rz1);
        const q2 = secLerp(fRoot, fTip, rz2);
        const rh1 = pt3(q1, 0, 1 - cs, 0)[1];
        const rh2 = pt3(q2, 0, 1 - cs, 0)[1];
        const re1 = pt3(q1, 0, 1, 0)[1] + 5;
        const re2 = pt3(q2, 0, 1, 0)[1] + 5;
        const rgap = 1.0;
        const rkeep = sidePrism(context, fid + "rudKeep", rh1 + rgap, rz1 + rgap, rh2 + rgap, rz2 - rgap, re1, re2); // Nov 24: user chose the FULL rudder; print the fin with a painted support under the cap
        const rudQ = insidePiece(context, fid + "rud", finQ, rkeep, solidQ);
        opBoolean(context, fid + "rudRemove", {
                    "tools" : sidePrism(context, fid + "rudCut", rh1, rz1, rh2, rz2, re1, re2),
                    "targets" : finQ,
                    "operationType" : BooleanOperationType.SUBTRACTION
                });
        const ra = secLerp(fRoot, fTip, rz1 + rgap + 1.0);
        const rb = secLerp(fRoot, fTip, rz2 - rgap - 1.0);
        const ria = drawProfileOn(context, fid + "rudInA", finPlane(rz1 + rgap + 1.0), innerItems(ra, wall, 0.70, 0.75));
        const rib = drawProfileOn(context, fid + "rudInB", finPlane(rz2 - rgap - 1.0), innerItems(rb, wall, 0.70, 0.75));
        // Nov 20: the rudder stays SOLID (it snapped and caved in when hollow)

        // rudder control-horn screw holes: two 1.6 mm holes through the rudder, 10 mm behind the hinge at Z 62 / 70
        var rhorn = [];
        for (var j = 0; j < 2; j += 1)
        {
            const hz = 62 + 8 * j;
            const qh = secLerp(fRoot, fTip, hz);
            const hy = pt3(qh, 0, 1 - cs, 0)[1] + 10;
            rhorn = append(rhorn, cylinderBetween(context, fid + ("hornHole" ~ j), vector(-20, hy, hz), vector(20, hy, hz), 1.0));
        }
        opBoolean(context, fid + "hornCut", {
                    "tools" : qUnion(rhorn),
                    "targets" : rudQ,
                    "operationType" : BooleanOperationType.SUBTRACTION
                });
        setProperty(context, { "entities" : finQ, "propertyType" : PropertyType.NAME, "value" : "Fin" });

        setProperty(context, { "entities" : rudQ, "propertyType" : PropertyType.NAME, "value" : "Rudder" });
        // control horn: 2 mm tab sticking out to the right of the rudder near its lower end, vertical 1.6 mm hole for the clevis pin
        const zh = rz1 + 10;
        const qh = secLerp(fRoot, fTip, zh);
        const yA = pt3(qh, 0, 0.74, 0)[1];
        const yB = pt3(qh, 0, 0.84, 0)[1];
        // Nov 20: the horn snapped: 4.5 mm thick (was 2) with a 45-degree gusset under it into the rudder
        const rTabQ = makeBox(context, fid + "hornTab", 0, 13, yA, yB, zh, zh + 4.5);
        const rGus = prismAx(context, fid + "hornGus", "Y", [vector(0.5, zh - 6), vector(0.5, zh + 0.5), vector(7, zh + 0.5)], yA + 1, yB - 1);
        opBoolean(context, fid + "hornGusU", { "tools" : qUnion([rTabQ, rGus]), "operationType" : BooleanOperationType.UNION });
        opBoolean(context, fid + "hornHoleCut", {
                    "tools" : cylinderBetween(context, fid + "hornHole", vector(9.5, (yA + yB) / 2, zh - 1), vector(9.5, (yA + yB) / 2, zh + 5.5), 1.0),
                    "targets" : rTabQ,
                    "operationType" : BooleanOperationType.SUBTRACTION
                });
        opBoolean(context, fid + "hornAdd", {
                    "tools" : qUnion([rudQ, rTabQ]),
                    "operationType" : BooleanOperationType.UNION
                });
        setProperty(context, { "entities" : qUnion([rudQ, rTabQ]), "propertyType" : PropertyType.NAME, "value" : "Rudder" });
        // ---- rudder pin hinge: axis in the middle of the 1 mm gap, 3 pairs of 8 mm knuckles (OD 4) on the lower 60% where the
        // fin is thick enough, 1.9 mm hole for a filament pin pushed in from the fin tip
        const rq1 = secLerp(fRoot, fTip, rz1 + rgap);
        const rq2 = secLerp(fRoot, fTip, rz2 - rgap);
        const rp1 = vector(0, pt3(rq1, 0, 1 - cs, 0)[1] + 0.5, rz1 + rgap);
        const rp2 = vector(0, pt3(rq2, 0, 1 - cs, 0)[1] + 0.5, rz2 - rgap);
        pinHinge(context, fid + "hinge", finQ, qUnion([rudQ, rTabQ]), rp1, rp2, vector(1, 0, 0), [2, 45, 88], 8, 2.0, 2.5, 0.95, 0.5, 0.5, 0, 0, false, qNothing(), 0.5, 15, 0.95, 0, 0, 0, false); // Nov 24: 1.9 mm for the 1.2 mm STEEL wire pin (no filament) // Nov 9: 2.3 mm (prints ~1.9) for the 1.75 mm filament pin
        const fm = secLerp(fRoot, fTip, finRootZ + finH / 2);
        setProperty(context, { "entities" : qContainsPoint(solidQ, vector(0, pt3(fm, 0, 0.012, 0)[1], finRootZ + finH / 2) * mm), "propertyType" : PropertyType.NAME, "value" : "Fin" });
        setProperty(context, { "entities" : qContainsPoint(solidQ, vector(0, pt3(fm, 0, 0.95, 0)[1], finRootZ + finH / 2) * mm), "propertyType" : PropertyType.NAME, "value" : "Rudder" });

        // Nov 11: two 2.6 mm screw holes straight across the fin tang, matching the tail body's fin screws (stations 860 / 900)
        for (var nfs = 0; nfs < 2; nfs += 1)
        {
            const fsy = (nfs == 0 ? 860 : 900) - L;
            const fsz = nfs == 0 ? 48 : 46.5;
            fCylinder(context, id + ("zFinHole" ~ nfs), { "bottomCenter" : vector(-10, fsy, fsz) * mm, "topCenter" : vector(10, fsy, fsz) * mm, "radius" : 1.3 * mm });
            opBoolean(context, id + ("zFinHoleCut" ~ nfs), { "tools" : qCreatedBy(id + ("zFinHole" ~ nfs), EntityType.BODY),
                        "targets" : qContainsPoint(qBodyType(qCreatedBy(id, EntityType.BODY), BodyType.SOLID), vector(0, fsy, fsz - 4) * mm),
                        "operationType" : BooleanOperationType.SUBTRACTION });
        }
        try silent
        {
            opDeleteBodies(context, id + "deleteSheets", {
                        "entities" : qSketchFilter(qCreatedBy(id, EntityType.BODY), SketchObject.YES)
                    });
        }
    });



// ================= Logo sticker mockup (Nov 17) =================
// Thin round stand-ins for the GreenTech logo stickers on both sides of the fin. NOT printed parts:
// they are named "MOCKUP ..." like the other stand-ins, so skip them when exporting STLs. The logo itself is a Decal on their outer faces.
annotation { "Feature Type Name" : "Logo sticker mockup" }
export const logoSticker = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Sticker diameter" }
        isLength(definition.dia, { (millimeter) : [10, 40, 80] } as LengthBoundSpec);
        annotation { "Name" : "Center Y (aft)" }
        isLength(definition.cy, { (millimeter) : [300, 405, 500] } as LengthBoundSpec);
        annotation { "Name" : "Center Z (up)" }
        isLength(definition.cz, { (millimeter) : [40, 82, 200] } as LengthBoundSpec);
    }
    {
        // The fin is the solid nearest to a point 30 mm out to the side of the sticker centre.
        const solids = qEverything(EntityType.BODY)->qBodyType(BodyType.SOLID);
        const near = evDistance(context, { "side0" : vector(-30 * millimeter, definition.cy, definition.cz), "side1" : solids });
        const fin = qNthElement(solids, near.sides[1].index);
        var i = 0;
        for (var side in [-1, 1])
        {
            // Sit the sticker just outside the thickest part of the fin, so it never cuts into it.
            const finBox = evBox3d(context, { "topology" : fin, "tight" : true });
            const x0 = side < 0 ? finBox.minCorner[0] : finBox.maxCorner[0];
            const sid = id + ("s" ~ i);
            fCylinder(context, sid, { "bottomCenter" : vector(x0 + side * 0.05 * millimeter, definition.cy, definition.cz),
                                      "topCenter" : vector(x0 + side * 0.35 * millimeter, definition.cy, definition.cz),
                                      "radius" : definition.dia / 2 });
            const q = qCreatedBy(sid, EntityType.BODY);
            setProperty(context, { "entities" : q, "propertyType" : PropertyType.NAME, "value" : "MOCKUP Logo sticker " ~ (side < 0 ? "left" : "right") });
            setProperty(context, { "entities" : q, "propertyType" : PropertyType.APPEARANCE, "value" : color(0.98, 0.98, 0.97) });
            i += 1;
        }
    }, { dia : 40 * millimeter, cy : 405 * millimeter, cz : 82 * millimeter });


// ================= Paint underside (Nov 17) =================
// Colours the underside lime green to show the paint scheme. Faces that wrap from top to bottom (wing and tail skins)
// are first split along the line where the surface turns from facing up to facing down (isocline split).
// The split only adds an edge on the surface: the solid shape does not change. Bodies made by the "Skip feature"
// (the mockups) and bodies that lie wholly forward of "Skip forward of Y" (the black nose parts) are left alone.
function sampleNormals(context is Context, f is Query) returns map
{
    var nDown = 0;
    var nUp = 0;
    for (var u in [0.1, 0.3, 0.5, 0.7, 0.9])
        for (var v in [0.1, 0.3, 0.5, 0.7, 0.9])
        {
            var n = vector(0, 0, 0);
            try silent
            {
                n = evFaceTangentPlane(context, { "face" : f, "parameter" : vector(u, v) }).normal;
            }
            if (n[2] < -0.3)
                nDown += 1;
            if (n[2] > 0.3)
                nUp += 1;
        }
    return { "down" : nDown, "up" : nUp };
}

annotation { "Feature Type Name" : "Paint underside" }
export const paintUnderside = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Skip feature (id of the mockup feature, or blank)" }
        definition.skip is string;
        annotation { "Name" : "Skip bodies wholly forward of Y" }
        isLength(definition.skipY, { (millimeter) : [-2000, -2000, 2000] } as LengthBoundSpec);
    }
    {
        var bodies = qEverything(EntityType.BODY)->qBodyType(BodyType.SOLID);
        if (definition.skip != "")
            bodies = qSubtraction(bodies, qCreatedBy(makeId(definition.skip), EntityType.BODY));
        var keep = [];
        for (var b in evaluateQuery(context, bodies))
            if (evBox3d(context, { "topology" : b, "tight" : true }).maxCorner[1] > definition.skipY)
                keep = append(keep, b);
        const paintBodies = qUnion(keep);
        var i = 0;
        for (var f in evaluateQuery(context, qOwnedByBody(paintBodies, EntityType.FACE)))
        {
            const s = sampleNormals(context, f);
            if (s.down > 0 && s.up > 0 && evArea(context, { "entities" : f }) > 300 * millimeter^2)
            {
                try silent
                {
                    opSplitByIsocline(context, id + ("split" ~ i), { "faces" : f, "direction" : vector(0, 0, 1), "angle" : 0 * degree });
                }
                i += 1;
            }
        }
        var faces = [];
        for (var f in evaluateQuery(context, qOwnedByBody(paintBodies, EntityType.FACE)))
        {
            const s = sampleNormals(context, f);
            if (s.down >= 13 && s.up == 0)
                faces = append(faces, f);
        }
        if (size(faces) > 0)
            setProperty(context, { "entities" : qUnion(faces), "propertyType" : PropertyType.APPEARANCE, "value" : color(126 / 255, 217 / 255, 87 / 255) });
    }, { skip : "", skipY : -2000 * millimeter });


// ================= Paint band (Nov 17) =================
// Paints a band of the surface one colour: stripes and black tips for the paint-scheme picture.
// Faces are split with temporary planes at the band edges (adds edges only, shape unchanged), then the faces
// that lie wholly inside the band are coloured. "Across X" bands are mirrored left/right (|x| from lo to hi);
// "Height Z" bands run from z = lo to z = hi. "Top faces only" skips faces that point down.
export enum PaintAxis
{
    annotation { "Name" : "Across X (both sides)" }
    X,
    annotation { "Name" : "Height Z" }
    Z
}

annotation { "Feature Type Name" : "Paint band" }
export const paintBand = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Axis" }
        definition.axis is PaintAxis;
        annotation { "Name" : "From" }
        isLength(definition.lo, { (millimeter) : [-2000, 0, 2000] } as LengthBoundSpec);
        annotation { "Name" : "To" }
        isLength(definition.hi, { (millimeter) : [-2000, 10, 2000] } as LengthBoundSpec);
        annotation { "Name" : "Red 0-255" }
        isInteger(definition.r, { (unitless) : [0, 0, 255] } as IntegerBoundSpec);
        annotation { "Name" : "Green 0-255" }
        isInteger(definition.g, { (unitless) : [0, 0, 255] } as IntegerBoundSpec);
        annotation { "Name" : "Blue 0-255" }
        isInteger(definition.b, { (unitless) : [0, 0, 255] } as IntegerBoundSpec);
        annotation { "Name" : "Top faces only" }
        definition.upOnly is boolean;
        annotation { "Name" : "Skip feature (mockups)" }
        definition.skip is string;
        annotation { "Name" : "Skip bodies wholly forward of Y" }
        isLength(definition.skipY, { (millimeter) : [-2000, -2000, 2000] } as LengthBoundSpec);
        annotation { "Name" : "Also skip bodies wholly between Y" }
        isLength(definition.exA, { (millimeter) : [-2000, 0, 2000] } as LengthBoundSpec);
        annotation { "Name" : "and Y" }
        isLength(definition.exB, { (millimeter) : [-2000, 0, 2000] } as LengthBoundSpec);
    }
    {
        var bodies = qEverything(EntityType.BODY)->qBodyType(BodyType.SOLID);
        if (definition.skip != "")
            bodies = qSubtraction(bodies, qCreatedBy(makeId(definition.skip), EntityType.BODY));
        var keep = [];
        for (var b in evaluateQuery(context, bodies))
        {
            const bb = evBox3d(context, { "topology" : b, "tight" : true });
            if (bb.maxCorner[1] <= definition.skipY)
                continue;
            if (bb.minCorner[1] >= definition.exA && bb.maxCorner[1] <= definition.exB)
                continue;
            keep = append(keep, b);
        }
        if (size(keep) == 0)
            return;
        const paintBodies = qUnion(keep);
        const isX = definition.axis == PaintAxis.X;
        const nrm = isX ? vector(1, 0, 0) : vector(0, 0, 1);
        var cuts = isX ? [definition.lo, definition.hi, -definition.lo, -definition.hi] : [definition.lo, definition.hi];
        var k = 0;
        for (var c in cuts)
        {
            opPlane(context, id + ("pl" ~ k), { "plane" : plane(nrm * c, nrm), "width" : 3 * meter, "height" : 3 * meter });
            k += 1;
        }
        const planes = qCreatedBy(id + "pl0", EntityType.BODY);
        var allPlanes = [];
        for (var j = 0; j < k; j += 1)
            allPlanes = append(allPlanes, qCreatedBy(id + ("pl" ~ j), EntityType.BODY));
        try silent
        {
            opSplitFace(context, id + "split", { "faceTargets" : qOwnedByBody(paintBodies, EntityType.FACE), "bodyTools" : qUnion(allPlanes) });
        }
        opDeleteBodies(context, id + "del", { "entities" : qUnion(allPlanes) });
        const tol = 0.5 * millimeter;
        var faces = [];
        for (var f in evaluateQuery(context, qOwnedByBody(paintBodies, EntityType.FACE)))
        {
            const fb = evBox3d(context, { "topology" : f, "tight" : true });
            var inside = false;
            if (isX)
            {
                inside = (fb.minCorner[0] >= definition.lo - tol && fb.maxCorner[0] <= definition.hi + tol) ||
                         (fb.maxCorner[0] <= -definition.lo + tol && fb.minCorner[0] >= -definition.hi - tol);
            }
            else
            {
                inside = fb.minCorner[2] >= definition.lo - tol && fb.maxCorner[2] <= definition.hi + tol;
            }
            if (!inside)
                continue;
            if (definition.upOnly)
            {
                var n = vector(0, 0, 0);
                try silent
                {
                    n = evFaceTangentPlane(context, { "face" : f, "parameter" : vector(0.5, 0.5) }).normal;
                }
                if (n[2] < 0.3)
                    continue;
            }
            faces = append(faces, f);
        }
        if (size(faces) > 0)
            setProperty(context, { "entities" : qUnion(faces), "propertyType" : PropertyType.APPEARANCE,
                                   "value" : color(definition.r / 255, definition.g / 255, definition.b / 255) });
    }, { axis : PaintAxis.X, lo : 0 * millimeter, hi : 10 * millimeter, r : 0, g : 0, b : 0, upOnly : false, skip : "",
         skipY : -2000 * millimeter, exA : 0 * millimeter, exB : 0 * millimeter });
