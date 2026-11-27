FeatureScript 3095;
import(path : "onshape/std/common.fs", version : "3095.0");
import(path : "onshape/std/geometry.fs", version : "3095.0");

// Cessna 400 Corvalis-style fuselage for the GreenTech RC plane (965 mm long, low wing).
// v2: body is a smooth LOFT through 14 Corvalis-like cross-sections (flat belly, rounded lower corners,
//     vertical cabin sides, elliptical roof / canopy) instead of a side x top block, then shelled thin, with:
//  - 5 printable sections with bolt-together bulkhead rings (3 mm, 8 mm wide) at each joint
//  - weight: 0.6 mm single skin (print in LW-PLA), thin rings and tray; strength comes from the rings + wing bolts
//  - motor firewall (follows the cowl shape) with M3 cross pattern + shaft hole
//  - WING BAY: the wing centre section is RECESSED into the belly: an airfoil-shaped pocket (same NACA 2414 root
//    section as the Cessna Wing feature, +0.3 mm clearance) is cut through the floor and the side skins, so the
//    wing's lower surface is flush with the flat belly (Z = -58). A 1.5 mm shelf plate above the wing (Z = -26.5)
//    carries the 4 x M4 bolt pads (stations 280 / 430, x = +/-30; bolts come up from under the wing, use heat-set
//    inserts in the pads) and doubles as the SG90 servo tray (stations 332..368, servos stand on top of it).
//  - stabilizer slot (0.5 mm end clearance) + fin slot, pushrod exit slots (elevator right side, rudder upper left),
//    nose-gear boss, removable canopy hatch (stations 230..380), dorsal strake,
//    cowl cooling inlets + belly exit
//    (body only: wing, tail, motor, spinner and gear are separate tabs and attach at the mounts below)
// Axes: fuselage along global Y. Firewall at Y = -482.5 mm, tail at Y = +482.5 mm. Z up, thrust line at Z = 0.
// "Station" s = distance back from the firewall in mm (Y = s - 482.5).

function makeBox(context is Context, id is Id, xa, xb, sa, sb, za, zb, L) returns Query
{
    fCuboid(context, id, {
                "corner1" : vector(xa, sa - L, za) * millimeter,
                "corner2" : vector(xb, sb - L, zb) * millimeter
            });
    return qCreatedBy(id, EntityType.BODY);
}

// Copy solidQ and keep only the part inside toolQ (toolQ is consumed).
// Returns a stable query for the newly created piece.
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

const PI_ = 3.14159265358979;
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

// chord-frame point (s, y) in mm -> sketch point (u = global Y, v = global Z) in mm, rotated nose-up by sec.ang about the 30% chord point
function toSketch(sec is map, p is Vector) returns Vector
{
    const dY = p[0] - 0.3 * sec.c;
    const dZ = p[1];
    const cs = cos(sec.ang);
    const sn = sin(sec.ang);
    return vector(sec.yLE + 0.3 * sec.c + dY * cs + dZ * sn, sec.zPiv - dY * sn + dZ * cs);
}

// upper-surface point (sketch u = Y, v = Z) of the wing root section at chord fraction f
function wingUpperZ(sec is map, f) returns number
{
    const m = 0.02;
    const p = 0.4;
    const yt = 5 * sec.t * (0.2969 * sqrt(f) - 0.1260 * f - 0.3516 * f ^ 2 + 0.2843 * f ^ 3 - 0.1015 * f ^ 4) + f * (0.3 / sec.c);
    var yc = 0;
    var dyc = 0;
    if (f < p)
    {
        yc = m / p ^ 2 * (2 * p * f - f ^ 2);
        dyc = 2 * m / p ^ 2 * (p - f);
    }
    else
    {
        yc = m / (1 - p) ^ 2 * ((1 - 2 * p) + 2 * p * f - f ^ 2);
        dyc = 2 * m / (1 - p) ^ 2 * (p - f);
    }
    const th = atan(dyc);
    return toSketch(sec, vector((f - yt * sin(th)) * sec.c, (yc + yt * cos(th)) * sec.c))[1];
}

// upper-surface Z (mm) of the wing root section at chord fraction f, looked up on the section's point list
// (indices 0..n-1 run from the trailing edge over the upper surface to the nose)
function upperZAt(sec is map, pts is array, f) returns number
{
    var best = 1000000;
    var bestZ = 0;
    const n = (size(pts) - 1) / 2;
    for (var i = 0; i < n; i += 1)
    {
        const d = abs(pts[i][0] - f * sec.c);
        if (d < best)
        {
            best = d;
            bestZ = toSketch(sec, pts[i])[1];
        }
    }
    return bestZ;
}

// Right half of a fuselage cross-section, bottom centre -> top centre, as vector(x, z) in mm:
// flat belly, corner arc of radius rc, vertical side up to the shoulder zm, then a superellipse (exponent n) roof.
function halfSection(w, zt, zb, zm, rc, n) returns array
{
    var pts = [];
    const r = min(min(rc, w - 1), (zm - zb) * 0.9);
    const k1 = 4;
    const k2 = 6;
    const k3 = 3;
    const k4 = 12;
    for (var i = 0; i < k1; i += 1)
    {
        pts = append(pts, vector((w - r) * i / k1, zb));
    }
    for (var i = 0; i < k2; i += 1)
    {
        const a = (-90 + 90 * i / k2) * degree;
        pts = append(pts, vector(w - r + r * cos(a), zb + r + r * sin(a)));
    }
    for (var i = 0; i < k3; i += 1)
    {
        pts = append(pts, vector(w, zb + r + (zm - zb - r) * i / k3));
    }
    for (var i = 0; i <= k4; i += 1)
    {
        const t = (90 * i / k4) * degree;
        pts = append(pts, vector(w * (max(cos(t), 0) ^ (2 / n)), zm + (zt - zm) * (max(sin(t), 0) ^ (2 / n))));
    }
    return pts;
}

// Section parameters [s, zt, zb, w, shoulder fraction, rc, n] linearly interpolated between table rows
// Nov 11: screw-joint hole points (x, z) e mm inside the outer skin of the section at station sa.
// Joints 579 / 772 (k 2, 3): the original pattern, j 0 left side, 1 right side (mid-height), 2 bottom centre, 3 top centre.
// Joints 193 / 386 (k 0, 1): j 0 left side, 1 right side, 2 / 3 top, 10 mm either side of the hatch finger scoop.
function jointScrewPt(st is array, sa, j, k) returns Vector
{
    const sp = sectionAt(st, sa);
    const e = sa > 700 ? 6.5 : 4.5; // the real tail cone at 772 is slimmer than the table: more inset there
    const zm = sp[2] + sp[4] * (sp[1] - sp[2]);
    // front joints (k 0, 1): the hatch finger scoop sits at the top centre right in front of the joint, so the two top
    // screws go 10 mm either side of it (j 2 left, 3 right), straight through the joint ring (no block: the hatch opening is
    // just ahead); no bottom screw (cooling exit at 193, wing centre at 386)
    if (k < 2 && j >= 2)
    {
        const xt = 10;
        const cc = (xt / sp[3]) ^ (sp[6] / 2);
        const sn = sqrt(max(0, 1 - cc * cc));
        return vector(j == 2 ? -xt : xt, zm + (sp[1] - zm) * (sn ^ (2 / sp[6])) - e);
    }
    if (j == 2)
        return vector(0, sp[2] + e);
    if (j == 3)
        return vector(0, sp[1] - e);
    const zc = (sp[1] + sp[2]) / 2;
    const sgn = j == 0 ? -1 : 1;
    var hw = sp[3];
    if (zc > zm)
    {
        const sn = ((zc - zm) / (sp[1] - zm)) ^ (sp[6] / 2);
        hw = sp[3] * (sqrt(max(0, 1 - sn * sn)) ^ (2 / sp[6]));
    }
    return vector(sgn * (hw - e), zc);
}

function sectionAt(st is array, s) returns array
{
    var i = 0;
    while (i < size(st) - 2 && st[i + 1][0] < s)
        i += 1;
    const a = st[i];
    const b = st[i + 1];
    const f = (s - a[0]) / (b[0] - a[0]);
    var out = [];
    for (var j = 0; j < 7; j += 1)
        out = append(out, a[j] + (b[j] - a[j]) * f);
    return out;
}

// Closed section sketch at station s (right spline + mirrored left spline). Sketch u = X, v = Z.
function sectionSketch(context is Context, id is Id, s, L, half is array) returns Query
{
    const sk = newSketchOnPlane(context, id, {
            "sketchPlane" : plane(vector(0, s - L, 0) * millimeter, vector(0, -1, 0), vector(1, 0, 0))
        });
    var right = [];
    var left = [];
    const n = size(half);
    for (var i = 0; i < n; i += 1)
    {
        right = append(right, vector(half[i][0], half[i][1]) * millimeter);
    }
    for (var i = n - 1; i >= 0; i -= 1)
    {
        left = append(left, vector(-half[i][0], half[i][1]) * millimeter);
    }
    skFitSpline(sk, "right", { "points" : right });
    skFitSpline(sk, "left", { "points" : left });
    skSolve(sk);
    return qSketchRegion(id);
}

// Triangular prism from three plan points (global X/Y, mm) between heights z0 and z1 (45-degree gables and teardrops)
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

// Triangular prism from three side-view points (global Y/Z, mm) between x0 and x1
function triPrismX(context is Context, id is Id, a is Vector, b is Vector, c is Vector, x0, x1) returns Query
{
    const pl = plane(vector(x0, 0, 0) * millimeter, vector(1, 0, 0), vector(0, 1, 0));
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : pl });
    const pts = [a, b, c];
    for (var i = 0; i < 3; i += 1)
    {
        skLineSegment(sk, "l" ~ i, { "start" : pts[i] * millimeter, "end" : pts[(i + 1) % 3] * millimeter });
    }
    skSolve(sk);
    opExtrude(context, id + "ex", {
                "entities" : qSketchRegion(id + "sk"),
                "direction" : vector(1, 0, 0),
                "endBound" : BoundingType.BLIND,
                "endDepth" : (x1 - x0) * millimeter
            });
    return qCreatedBy(id + "ex", EntityType.BODY);
}


// Prism from a closed side-view polygon (global Y/Z, mm) between x0 and x1
function polyPrismX(context is Context, id is Id, pts is array, x0, x1) returns Query
{
    const pl = plane(vector(x0, 0, 0) * millimeter, vector(1, 0, 0), vector(0, 1, 0));
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : pl });
    const n = size(pts);
    for (var i = 0; i < n; i += 1)
    {
        skLineSegment(sk, "l" ~ i, { "start" : pts[i] * millimeter, "end" : pts[(i + 1) % n] * millimeter });
    }
    skSolve(sk);
    opExtrude(context, id + "ex", {
                "entities" : qSketchRegion(id + "sk"),
                "direction" : vector(1, 0, 0),
                "endBound" : BoundingType.BLIND,
                "endDepth" : (x1 - x0) * millimeter
            });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

// Copy of a (trimmed) solid, hollowed to a wall of `depth` mm: its material lies between the outer surface and its
// inward normal offset, so intersecting it with boxes gives surface-following plates (hatch ledges, tongues).
function shellCopy(context is Context, id is Id, solid is Query, depth, allQ is Query) returns Query
{
    const before = evaluateQuery(context, allQ);
    opPattern(context, id + "copy", {
                "entities" : solid,
                "transforms" : [identityTransform()],
                "instanceNames" : ["c"]
            });
    const newQ = qUnion(evaluateQuery(context, qSubtraction(allQ, qUnion(before))));
    opShell(context, id + "shell", { "entities" : newQ, "thickness" : -depth * millimeter });
    return newQ;
}

// Open magnet pocket for a 6 x 3 mm disc (6.2 dia x 3.2 deep) with a 45-degree teardrop point toward `dir` (+1 / -1 along Y),
// so the pocket prints as a sideways hole without supports. Axis vertical at (x, s); opens at zOpen, dz = +1 (opens up) or -1.
function magnetPocket(context is Context, id is Id, x, s, zOpen, dz, dir, L) returns Query
{
    const z0 = dz > 0 ? zOpen - 3.2 : zOpen - 1;
    const z1 = dz > 0 ? zOpen + 1 : zOpen + 3.2;
    fCylinder(context, id + "cyl", {
                "bottomCenter" : vector(x, s - L, z0) * millimeter,
                "topCenter" : vector(x, s - L, z1) * millimeter,
                "radius" : 3.1 * millimeter
            });
    const tear = triPrismZ(context, id + "tear", vector(x - 2.19, s + dir * 2.19 - L), vector(x + 2.19, s + dir * 2.19 - L), vector(x, s + dir * 4.38 - L), z0, z1);
    return qUnion([qCreatedBy(id + "cyl", EntityType.BODY), tear]);
}

// Flush hatch system: hatch skin cut from the body with a 0.3 mm panel gap, a 1.2 mm landing ledge 4 mm wide under the
// opening edge, a lowered front ledge with a 6 mm tongue on the hatch, 4 magnet bosses (hatch + fuselage, pockets face
// each other 0.5 mm apart) and a 45-degree finger scoop in the rear edge. Everything prints without supports: the fuselage
// stands on its front face (bosses get -Y gables, pockets -> +Y teardrops), the hatch stands on its rear face
// (bosses get +Y gables, pockets -> -Y teardrops). Returns the finished hatch body.
//   hw = hatch half width, s0/s1 = hatch stations, zCut = bottom of the cut box, tHW = tongue half width,
//   bossF/bossR = [x0, x1, zB] of the +x front / rear hatch boss (mirrored to -x), zB = hatch boss bottom (magnet face)
//   regSolid = trimmed solid copy of the body around the hatch (consumed), zMin = lowest z for the surface-plate tools
function hatchSystem(context is Context, id is Id, mainQ is Query, solidQ is Query, regSolid is Query, hwL, hw, s0, s1, zCut, zCrown, tHW, bossF is array, bossR is array, zMin, L, engrave is boolean, name is string, dbg, hinged is boolean) returns Query
{
    const mm = millimeter;
    const sides = hinged ? [1] : [-1, 1]; // Nov 20: a hinged hatch has magnets on the right (+x) side only
    // outer surface height at (x, s), from the untouched body copy around the hatch
    const surfZ = function(x, s) {
        const r = evRaycast(context, { "entities" : regSolid, "ray" : line(vector(x, s - L, 200) * mm, vector(0, 0, -1)), "closest" : true });
        return r[0].intersection[2] / mm;
    };
    // outer side-wall x at (s, z): sgn = -1 left wall, +1 right wall (horizontal ray from outside)
    const sideX = function(sgn, s, z) {
        const r = evRaycast(context, { "entities" : regSolid, "ray" : line(vector(sgn * 200, s - L, z) * mm, vector(-sgn, 0, 0)), "closest" : true });
        if (size(r) == 0)
            throw regenError("hatch side ray missed at s " ~ s ~ " z " ~ z);
        return r[0].intersection[0] / mm;
    };
    // Nov 21: LOW SIDE HINGE. The hatch is the whole top of the section above zCut (the user wanted it bigger and the hinge lower);
    // the hinge runs along the LEFT side wall at the cut line, its axis 3 mm outside the wall so the knuckles clear the skin by 0.4 mm
    // (checked at the cut line and 2.6 mm above and below it). Opening swings the hatch up and over to the left like a gull-wing.
    const hA = s0 + 14;
    const hB = s1 - 14;
    const axX = function(s) { return min(min(sideX(-1, s, zCut - 2.6), sideX(-1, s, zCut)), sideX(-1, s, zCut + 2.6)) - 3.0; };
    const axA = vector(hinged ? axX(hA) : 0, hA - L, zCut);
    const axB = vector(hinged ? axX(hB) : 0, hB - L, zCut);
    const gapF = hinged ? 0.8 : 0.3;
    const autoZ = function(spec, front) {
        if (spec[2] > -500)
            return spec[2];
        const xc = (spec[0] + spec[1]) / 2;
        const sc = front ? s0 + 5.5 : s1 - 5.5;
        return min(min(surfZ(spec[0], sc), surfZ(spec[1], sc)), min(surfZ(xc, front ? s0 + 1 : s1 - 1), surfZ(xc, front ? s0 + 10 : s1 - 10))) - 5.0;
    };
    const zBF = autoZ(bossF, true);
    const zBR = autoZ(bossR, false);
    // magnet bosses on the right side wall at the cut line when spec[0] = -1000: [wall - 9.5, wall + 1.5] (clipped to the body)
    const bossXs = function(spec, front) {
        if (spec[0] > -500)
            return [spec[0], spec[1], (spec[0] + spec[1]) / 2];
        const sc = front ? s0 + 2.0 + 5.5 : s1 - 5.5;
        const xR = min(sideX(1, sc, zCut + 4), sideX(1, sc, zCut - 4));
        return [xR - 9.5, xR + 1.5, xR - 4.6];
    };
    const bxF = bossXs(bossF, true);
    const bxR = bossXs(bossR, false);
    // ---- hatch skin, then the opening with a 0.3 mm gap all round
    const hatchQ0 = insidePiece(context, id + "skin", mainQ, makeBox(context, id + "skinBox", -hwL, hw, s0, s1, zCut, 150, L), solidQ);
    opBoolean(context, id + "gapCut", {
                "tools" : makeBox(context, id + "gapBox", -hwL - 0.3, hw + 0.3, s0 - gapF, s1 + 0.3, zCut - 0.3, 150, L),
                "targets" : mainQ,
                "operationType" : BooleanOperationType.SUBTRACTION
            });
    if (dbg == 21)
        return hatchQ0;
    // ---- surface-following plate stock
    const S08 = shellCopy(context, id + "S08", regSolid, 1.4, solidQ); // the skin layer (cutter): 1.0 mm skin + 0.4 (Nov 21: was +0.1, measured 0.10-0.15 mm side play, too tight for a print)
    const S11 = shellCopy(context, id + "S11", regSolid, 1.4, solidQ);
    const S20 = shellCopy(context, id + "S20", regSolid, 2.3, solidQ);
    const S23 = shellCopy(context, id + "S23", regSolid, 2.6, solidQ);
    const S35 = shellCopy(context, id + "S35", regSolid, 3.8, solidQ);
    if (dbg == 22)
        return hatchQ0;
    const fOff = hinged ? 2.0 : 0; // hinged: the front bosses sit 2 mm back (the sloped axis moves them forward as the hatch lifts)
    const bosses = [[[bxF[0], bxF[1], zBF, bxF[2]], s0 + fOff, s0 + 10.5 + fOff, 1], [[bxR[0], bxR[1], zBR, bxR[2]], s1 - 10.5, s1, -1]];
    const lowBoss = bossF[0] < -500; // side-wall bosses: short columns (not up to the roof) // [spec, sa, sb, end] end = +1 front / -1 rear
    // ---- landing ledge band: 4 mm inside the opening + 4 mm under the skin, minus the tongue zone and the boss zones
    const expBox = makeBox(context, id + "expBox", -hwL - 4.3, hw + 4.3, s0 - 4.3, s1 + 4.3, max(zCut - 4.3, zMin), 150, L);
    var bandCut = [makeBox(context, id + "shrBox", -hwL + 3.7, hw - 3.7, s0 + 3.7, s1 - 3.7, zCut + 3.7, 150, L),
        makeBox(context, id + "frontEx", -tHW - 1.5, tHW + 1.5, s0 - 4.3, s0 + 3.7, zMin, 150, L)];
    for (var b = 0; b < 2; b += 1)
    {
        for (var sg in sides)
        {
            const spec = bosses[b][0];
            const xa = min(sg * (spec[0] - 0.5), sg * (spec[1] + 0.5));
            const xb = max(sg * (spec[0] - 0.5), sg * (spec[1] + 0.5));
            // (hinged: the front boss sits fOff back, so also clear the ledge in front of it, which it hits as it lifts)
            bandCut = append(bandCut, makeBox(context, id + ("bossEx" ~ b ~ (sg > 0 ? "R" : "L")), xa, xb, bosses[b][1] - 0.5 - (bosses[b][3] > 0 ? fOff + 1.0 : 0), bosses[b][2] + 0.5, zMin, 150, L));
        }
    }
    if (hinged) // no front / rear landing ledges on a side-hinged hatch: it slides sideways a little as it lifts and scraped them
                // in the swing test. The hinge holds the left side; the right-side ledge and the magnets hold the right.
    {
        bandCut = append(bandCut, makeBox(context, id + "frontBandEx", -150, 150, s0 - 6, s0 + 4.5, zCut + 4.5, 150, L));
        bandCut = append(bandCut, makeBox(context, id + "rearBandEx", -150, 150, s1 - 4.5, s1 + 6, zCut + 4.5, 150, L));
    }
    opBoolean(context, id + "band", { "tools" : qUnion(bandCut), "targets" : expBox, "operationType" : BooleanOperationType.SUBTRACTION });
    const ledge = insidePiece(context, id + "ledge", S23, expBox, solidQ); // Nov 21: S23 so the ledge stays 1.2 mm thick behind the 0.4 mm gap
    const skinCutA = insidePiece(context, id + "skinCutA", S08, makeBox(context, id + "skinCutBoxA", -hwL - 0.3, hw + 0.3, s0 - 0.3, s1 + 0.3, max(zCut - 0.3, zMin), 150, L), solidQ);
    opBoolean(context, id + "ledgeTrim", { "tools" : skinCutA, "targets" : ledge, "operationType" : BooleanOperationType.SUBTRACTION });
    if (dbg == 23)
        return hatchQ0;
    // ---- lowered front ledge (depth 2.3..3.5) under the tongue zone
    const fBox = makeBox(context, id + "fBox", -tHW - 1.5, tHW + 1.5, s0 - 8.3, s0 + 3.7, zMin, 150, L);
    const frontLedge = insidePiece(context, id + "frontLedge", S35, fBox, solidQ);
    // tongue slot (depth 0..2.3, 0.3 mm clearance round the tongue) and the hatch skin seat (depth 0..0.8 inside the opening);
    // outside the slot the plate keeps its full depth so it joins the skin and the side ledges
    const fCut = insidePiece(context, id + "fCut", S23, makeBox(context, id + "fCutBox", -tHW - 0.3, tHW + 0.3, s0 - 6.3, s0 + 3.7, zMin, 150, L), solidQ);
    const fSeat = insidePiece(context, id + "fSeat", S08, makeBox(context, id + "fSeatBox", -tHW - 1.5, tHW + 1.5, s0 - 0.3, s0 + 3.7, zMin, 150, L), solidQ);
    opBoolean(context, id + "frontLedgeTrim", { "tools" : qUnion([fCut, fSeat]), "targets" : frontLedge, "operationType" : BooleanOperationType.SUBTRACTION });
    if (dbg == 24)
        return hatchQ0;
    // ---- hatch tongue (depth 1.1..2.3 ahead of the hatch edge, full depth under the hatch skin)
    const tongue = insidePiece(context, id + "tongue", S23, makeBox(context, id + "tBox", -tHW, tHW, s0 - 6, s0 + 6, zMin, 150, L), solidQ);
    const tCut = insidePiece(context, id + "tCut", S11, makeBox(context, id + "tCutBox", -tHW, tHW, s0 - 6, s0, zMin, 150, L), solidQ);
    opBoolean(context, id + "tongueTrim", { "tools" : tCut, "targets" : tongue, "operationType" : BooleanOperationType.SUBTRACTION });
    if (dbg == 25)
        return hatchQ0;
    // ---- magnet bosses
    // tongue left off (Nov 8): it could not be lowered into its slot, and the printed hatches had it cut off; the magnets hold the front
    opDeleteBodies(context, id + "tongueDel", { "entities" : tongue });
    var hatchAdd = [];
    var bodyAdd = hinged ? [ledge] : [ledge, frontLedge];
    // Nov 21: 3 mm doubler on the inside of the body wall just under the opening (both sides, full length). It overlaps the 1.0 mm
    // skin AND the landing ledge (which starts 1.1 mm in, so it was left floating as a loose strip), and stiffens the opening's edge.
    const S30 = shellCopy(context, id + "S30", regSolid, 3.0, solidQ);
    bodyAdd = append(bodyAdd, insidePiece(context, id + "edgeDbl", S30, makeBox(context, id + "edgeDblBox", -hwL - 4.3, hw + 4.3, s0 - 4.3, s1 + 4.3, max(zCut - 6, zMin), zCut - 0.6, L), solidQ));
    opDeleteBodies(context, id + "delS30", { "entities" : S30 });
    if (hinged)
        opDeleteBodies(context, id + "frontLedgeDel", { "entities" : frontLedge });
    var pockets = [];
    for (var b = 0; b < 2; b += 1)
    {
        const spec = bosses[b][0];
        const sa = bosses[b][1];
        const sb = bosses[b][2];
        const front = bosses[b][3] > 0;
        const zB = spec[2];
        const zT = zB - (hinged ? 1.0 : 0.5); // fuselage boss top (magnet faces 0.5 mm apart; 1.0 on a hinged hatch so the bosses clear as it swings)
        for (var sg in sides)
        {
            const tag = id + ("boss" ~ b ~ (sg > 0 ? "R" : "L"));
            const xa = min(sg * spec[0], sg * spec[1]);
            const xb = max(sg * spec[0], sg * spec[1]);
            const xc = lowBoss ? spec[3] : (xa + xb) / 2;
            const sc = front ? sa + 5.5 : sb - 5.5;
            // hatch boss: solid column from zB up to the skin; +Y gable on a front boss (the rear boss ends on the print base)
            hatchAdd = append(hatchAdd, insidePiece(context, tag + "H", regSolid, makeBox(context, tag + "HBox", xa, xb, sa, sb, zB, lowBoss ? zB + 10 : 150, L), solidQ));
            // no +Y gable on the front boss (Nov 8 fix): it sat under the landing ledge, so the hatch jammed when lowered in.
            // The boss's aft face is a small overhang when the hatch stands on its rear face, so print it with supports there.
            pockets = append(pockets, { "hatch" : true, "q" : magnetPocket(context, tag + "HP", xc, sc, zB, -1, -1, L) });
            // fuselage boss: block under the hatch boss, joined to the skin outside the opening, -Y gable, pocket opening up
            const fa = front ? s0 - 4.3 : sa - 0.5;
            const fb = front ? sb + 0.3 : s1 + 4.3;
            const fq = insidePiece(context, tag + "F", regSolid, makeBox(context, tag + "FBox", xa - 0.5, xb + 0.5, fa, fb, zT - 4.5, lowBoss ? zT + 12 : 150, L), solidQ);
            const fg = insidePiece(context, tag + "FG", regSolid, triPrismX(context, tag + "FGable", vector(fa - L, zT - 4.5), vector(fa - L, zT + 8), vector(fa - 6.25 - L, zT + 1.75), xa - 0.5, xb + 0.5), solidQ);
            const skinCutF = insidePiece(context, tag + "SC", S08, makeBox(context, tag + "SCBox", xa - 0.5, xb + 0.5, s0 - gapF, s1 + 0.3, max(zCut - 0.3, zMin), 150, L), solidQ);
            opBoolean(context, tag + "FTrim", {
                        "tools" : qUnion([skinCutF, makeBox(context, tag + "clear", xa - 0.5, xb + 0.5, front ? s0 - gapF - 0.3 : sa - (hinged ? 2.5 : 0.5), front ? sb + 0.3 : s1 + 0.3, zT, 150, L)]),
                        "targets" : qUnion([fq, fg]),
                        "operationType" : BooleanOperationType.SUBTRACTION
                    });
            bodyAdd = append(bodyAdd, fq);
            bodyAdd = append(bodyAdd, fg);
            pockets = append(pockets, { "hatch" : false, "q" : magnetPocket(context, tag + "FP", xc, sc, zT, 1, 1, L) });
        }
    }
    if (dbg == 26)
        return hatchQ0;
    // ---- optional 0.4 mm window engraving (canopy): windshield line + two side windows per side, 0.8 mm lines
    if (engrave)
    {
        const S04 = shellCopy(context, id + "S04", regSolid, 0.4, solidQ);
        var lines = [makeBox(context, id + "eng0", -hwL, hw, s0 + 12, s0 + 12.8, zCut, 150, L)];
        var k = 1;
        for (var sg in [-1, 1])
        {
            for (var w in [[s0 + 16, s0 + 38], [s0 + 42, s0 + 76]])
            {
                const xa = min(sg * 25, sg * 60);
                const xb = max(sg * 25, sg * 60);
                lines = append(lines, makeBox(context, id + ("eng" ~ k), xa, xb, w[0], w[0] + 0.8, zCut + 1, zCut + 6, L));
                lines = append(lines, makeBox(context, id + ("eng" ~ (k + 1)), xa, xb, w[1] - 0.8, w[1], zCut + 1, zCut + 6, L));
                lines = append(lines, makeBox(context, id + ("eng" ~ (k + 2)), xa, xb, w[0], w[1], zCut + 1, zCut + 1.8, L));
                lines = append(lines, makeBox(context, id + ("eng" ~ (k + 3)), xa, xb, w[0], w[1], zCut + 5.2, zCut + 6, L));
                k += 4;
            }
        }
        var grooves = [];
        for (var g = 0; g < size(lines); g += 1)
        {
            grooves = append(grooves, insidePiece(context, id + ("groove" ~ g), S04, lines[g], solidQ));
        }
        opBoolean(context, id + "engrave", { "tools" : qUnion(grooves), "targets" : hatchQ0, "operationType" : BooleanOperationType.SUBTRACTION });
        opDeleteBodies(context, id + "delS04", { "entities" : S04 });
    }
    if (dbg == 27)
        return hatchQ0;
    // ---- assemble
    opBoolean(context, id + "hatchUnion", { "tools" : qUnion(append(hatchAdd, hatchQ0)), "operationType" : BooleanOperationType.UNION });
    opBoolean(context, id + "bodyUnion", { "tools" : qUnion(append(bodyAdd, mainQ)), "operationType" : BooleanOperationType.UNION });
    // ---- Nov 20: SIDE HINGE on the left edge: 2 groups of knuckles (body 6 / hatch 6 / body 6 mm, 0.4 mm gaps, OD 5.2) on one straight
    // axis that sits 0.4 mm clear of both surfaces, so the hatch swings up without touching the body knuckles. Each knuckle sits on a
    // web that only touches its own part's outer surface. A 2.3 mm hole (prints ~1.9) for a 1.75 mm filament pin runs the full length.
    var hingeH = [];
    var hingeB = [];
    if (hinged)
    {
        const u = (axB - axA) / norm(axB - axA);
        for (var g = 0; g < 2; g += 1)
        {
            const c0 = g == 0 ? axA : axB;
            const segs = [[-9.6, -3.4, false], [-3.0, 3.0, true], [3.4, 9.6, false]];
            for (var k = 0; k < 3; k += 1)
            {
                const kid = id + ("knk" ~ g ~ "_" ~ k);
                fCylinder(context, kid + "c", { "bottomCenter" : (c0 + u * (segs[k][0] - 1)) * mm, "topCenter" : (c0 + u * (segs[k][1] + 1)) * mm, "radius" : 2.6 * mm });
                const sMid = c0[1] + L + (segs[k][0] + segs[k][1]) / 2 * u[1];
                const az = c0[2] + (segs[k][0] + segs[k][1]) / 2 * u[2];
                // square the knuckle ends to y-planes (tilted ends left a floating tip in the print)
                const yk0 = c0[1] + segs[k][0] * u[1];
                const yk1 = c0[1] + segs[k][1] * u[1];
                fCuboid(context, kid + "e0", { "corner1" : vector(-200, yk0 - 10, -200) * mm, "corner2" : vector(200, yk0, 300) * mm });
                fCuboid(context, kid + "e1", { "corner1" : vector(-200, yk1, -200) * mm, "corner2" : vector(200, yk1 + 10, 300) * mm });
                opBoolean(context, kid + "eCut", { "tools" : qUnion([qCreatedBy(kid + "e0", EntityType.BODY), qCreatedBy(kid + "e1", EntityType.BODY)]), "targets" : qCreatedBy(kid + "c", EntityType.BODY), "operationType" : BooleanOperationType.SUBTRACTION });
                const ya = yk0 - 0.05; // web 0.05 mm LONGER than the knuckle at each end (flush faces broke the union; a shorter web
                const yb = yk1 + 0.05; // left the knuckle's first layer floating)
                // the web is lofted between its two end profiles, so it follows the side wall as the body widens along the knuckle
                const webLoft = function(nm, ptsA, ptsB) {
                    var profs = [];
                    var sks = [];
                    for (var e = 0; e < 2; e += 1)
                    {
                        const yy = e == 0 ? ya : yb;
                        const pp = e == 0 ? ptsA : ptsB;
                        const sk = newSketchOnPlane(context, kid + (nm ~ e), { "sketchPlane" : plane(vector(0, yy, 0) * mm, vector(0, -1, 0), vector(1, 0, 0)) });
                        for (var i = 0; i < size(pp); i += 1)
                            skLineSegment(sk, "l" ~ i, { "start" : pp[i] * mm, "end" : pp[(i + 1) % size(pp)] * mm });
                        skSolve(sk);
                        profs = append(profs, qSketchRegion(kid + (nm ~ e)));
                        sks = append(sks, qCreatedBy(kid + (nm ~ e), EntityType.BODY));
                    }
                    opLoft(context, kid + "w", { "profileSubqueries" : profs, "bodyType" : ToolBodyType.SOLID });
                    opDeleteBodies(context, kid + (nm ~ "Del"), { "entities" : qUnion(sks) });
                };
                var web;
                if (segs[k][2])
                {
                    // hatch web: from the knuckle UP to the hatch's side wall just above the cut (z +0.6 .. +5), 0.4 mm into the skin
                    const hp = function(yy) {
                        const ax = c0[0] + ((yy - c0[1]) / u[1]) * u[0];
                        return [vector(ax + 0.3, az + 0.8), vector(sideX(-1, yy + L, zCut + 0.6) + 0.4, zCut + 0.6), vector(sideX(-1, yy + L, zCut + 5) + 0.4, zCut + 5), vector(ax + 0.3, az + 2.4)];
                    };
                    webLoft("wH", hp(ya), hp(yb));
                    hingeH = append(hingeH, qCreatedBy(kid + "c", EntityType.BODY));
                    hingeH = append(hingeH, qCreatedBy(kid + "w", EntityType.BODY));
                }
                else
                {
                    // body web: from the knuckle DOWN to the body's side wall just below the cut (z -0.6 .. -5), 0.4 mm into the skin
                    const bp = function(yy) {
                        const ax = c0[0] + ((yy - c0[1]) / u[1]) * u[0];
                        return [vector(ax + 0.3, az - 0.8), vector(ax + 0.3, az - 2.4), vector(sideX(-1, yy + L, zCut - 5) + 0.4, zCut - 5), vector(sideX(-1, yy + L, zCut - 0.6) + 0.4, zCut - 0.6)];
                    };
                    webLoft("wB", bp(ya), bp(yb));
                    hingeB = append(hingeB, qCreatedBy(kid + "c", EntityType.BODY));
                    hingeB = append(hingeB, qCreatedBy(kid + "w", EntityType.BODY));
                }
            }
        }
        opBoolean(context, id + "hingeBodyU", { "tools" : qUnion(append(hingeB, mainQ)), "operationType" : BooleanOperationType.UNION });
    }
    // ---- Nov 21: FINGER GRIP at the opening side: a half-round notch (16 mm wide, 7 mm deep) in the body's RIGHT side wall right under
    // the hatch's bottom edge, halfway along, so a fingertip hooks under the hatch edge where it flips up (the rear finger hole is gone)
    {
        const sm = (s0 + s1) / 2;
        const xw = sideX(1, sm, zCut - 3);
        fCylinder(context, id + "grip", { "bottomCenter" : vector(xw - 6, sm - L, zCut) * mm, "topCenter" : vector(xw + 10, sm - L, zCut) * mm, "radius" : 8 * mm });
        opBoolean(context, id + "gripCut", { "tools" : qCreatedBy(id + "grip", EntityType.BODY), "targets" : mainQ, "operationType" : BooleanOperationType.SUBTRACTION });
    }
    if (dbg == 28)
        return hatchQ0;
    opDeleteBodies(context, id + "delStock", { "entities" : qUnion([S08, S11, S20, S23, S35, regSolid]) });
    // re-acquire the assembled hatch: the body 0.5 mm under the outer surface at the crown of the hatch
    const ray = evRaycast(context, {
            "entities" : solidQ,
            "ray" : line(vector(0, (s0 + s1) / 2 - L, 150) * mm, vector(0, 0, -1)),
            "closest" : true
        });
    const hatchQ = qContainsPoint(solidQ, ray[0].intersection - vector(0, 0, 0.5) * mm);
    // finger notch (Nov 8): 20 mm half-round notch in the hatch's rear edge, so together with the body scoop behind it
    // a fingertip goes in and hooks under the hatch
    // (Nov 21: no finger notch in the hatch any more; the grip is the notch in the body's right side wall)
    if (hinged)
    {
        opBoolean(context, id + "hingeHatchU", { "tools" : qUnion(append(hingeH, hatchQ)), "operationType" : BooleanOperationType.UNION });
        const u = (axB - axA) / norm(axB - axA);
        fCylinder(context, id + "hingePin", { "bottomCenter" : (axA - u * 12) * mm, "topCenter" : (axB + u * 12) * mm, "radius" : 1.0 * mm }); // Nov 23: 2.0 mm for a 1.2 mm STEEL wire pin (no filament), like the seed doors
        opBoolean(context, id + "hingePinCut", { "tools" : qCreatedBy(id + "hingePin", EntityType.BODY), "targets" : qUnion([hatchQ, mainQ]), "operationType" : BooleanOperationType.SUBTRACTION, "keepTools" : false });
    }
    var hp = [];
    var fp = [];
    for (var p in pockets)
    {
        if (p.hatch)
            hp = append(hp, p.q);
        else
            fp = append(fp, p.q);
    }
    opBoolean(context, id + "hatchPockets", { "tools" : qUnion(hp), "targets" : hatchQ, "operationType" : BooleanOperationType.SUBTRACTION });
    opBoolean(context, id + "bodyPockets", { "tools" : qUnion(fp), "targets" : mainQ, "operationType" : BooleanOperationType.SUBTRACTION });
    setProperty(context, { "entities" : hatchQ, "propertyType" : PropertyType.NAME, "value" : name });
    return hatchQ;
}

annotation { "Feature Type Name" : "Cessna Fuselage" }
export const cessnaFuselage = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Wall thickness" }
        isLength(definition.wall, { (millimeter) : [0.4, 1.0, 5.0] } as LengthBoundSpec);

        annotation { "Name" : "Belly corner radius (cowl / tail cone)" }
        isLength(definition.edgeRadius, { (millimeter) : [3.0, 12.0, 20.0] } as LengthBoundSpec);

        annotation { "Name" : "Firewall thickness" }
        isLength(definition.firewall, { (millimeter) : [1.0, 3.0, 10.0] } as LengthBoundSpec);

        annotation { "Name" : "Motor screw spacing A" }
        isLength(definition.holeA, { (millimeter) : [5.0, 19.0, 40.0] } as LengthBoundSpec);

        annotation { "Name" : "Motor screw spacing B" }
        isLength(definition.holeB, { (millimeter) : [5.0, 16.0, 40.0] } as LengthBoundSpec);

        annotation { "Name" : "Wing root chord (must match the Cessna Wing feature)" }
        isLength(definition.wingChord, { (millimeter) : [120, 200, 400] } as LengthBoundSpec);

        annotation { "Name" : "Wing leading edge station" }
        isLength(definition.wingLE, { (millimeter) : [150, 260, 500] } as LengthBoundSpec);

        annotation { "Name" : "Wing root incidence" }
        isAngle(definition.wingIncidence, { (degree) : [-2, 2, 6] } as AngleBoundSpec);

        annotation { "Name" : "Motor can diameter (UNCONFIRMED, measure the Radial 2218)" }
        isLength(definition.motorDia, { (millimeter) : [15, 28, 50] } as LengthBoundSpec);

        annotation { "Name" : "Motor length, firewall face to prop back plate (UNCONFIRMED)" }
        isLength(definition.motorLen, { (millimeter) : [20, 38, 80] } as LengthBoundSpec);

        annotation { "Name" : "Heat-set insert OD (hole = OD - 0.7)" }
        isLength(definition.insertOD, { (millimeter) : [4, 6.3, 10] } as LengthBoundSpec);

        annotation { "Name" : "Split into print sections", "Default" : true }
        definition.split is boolean;

        annotation { "Name" : "Debug: stop after stage (0 = build all)" }
        isInteger(definition.debugStage, { (unitless) : [0, 0, 99] } as IntegerBoundSpec);
    }
    {
        const mm = millimeter;
        const L = 482.5;
        const solidQ = qBodyType(qCreatedBy(id, EntityType.BODY), BodyType.SOLID);
        // A point on the outside of the firewall face: always identifies the main fuselage body.
        const mainQ = qContainsPoint(solidQ, vector(0, -L, 20) * mm); // z 20: clear of the motor screw slots (the upper one now reaches z 10.7)
        const rcScale = definition.edgeRadius / mm / 12;

        // ================= LOFTED BODY =================
        // [station, top Z, bottom Z, half width, shoulder fraction, belly corner radius, roof exponent]
        // cowl -> raked windshield -> canopy roof -> fastback -> slim tail cone. Wing bay 250..460 is flat and square-cornered.
        // Nov 20 v2 "JET" look: lower, flatter-topped nose with chines (low shoulder line, squarer section), a bubble canopy
        // peaking at 425, then a dropping spine. The firewall (0), wing bay width/belly, and the tail (680..965: stab/fin
        // interfaces and the measured roof table) are unchanged.
        const st = [
                [0, 34, -30, 30, 0.50, 10, 2.4],
                // Nov 21: "make it look like the TL Stream": slim pointed cowl, then a tall, round, long bubble canopy (peak over the
                // wing) that flows into a falling spine; belly flat under the wing then sweeping up to the tail (unchanged from 680 aft)
                [60, 40, -41, 43, 0.42, 13, 2.5],
                [140, 47, -50, 55, 0.40, 14, 2.4],
                [220, 54, -56, 61, 0.40, 12, 2.3],
                [300, 72, -58, 65, 0.40, 6, 2.2],
                [340, 84, -58, 65, 0.40, 3, 2.1],
                [380, 92, -58, 65, 0.42, 3, 2.0],
                [425, 94, -58, 65, 0.44, 3, 2.0],
                [500, 90, -58, 65, 0.44, 3, 2.1],
                [540, 84, -58, 65, 0.44, 3, 2.2],
                [580, 77, -53, 62, 0.44, 10, 2.2],
                [680, 63, -32, 45, 0.43, 11, 2.2],
                [820, 51, -7, 25, 0.50, 7, 2.2],
                [965, 46, 22, 12, 0.50, 3.5, 2.2]
            ];
        var profiles = [];
        var sketchIds = [];
        for (var i = 0; i < size(st); i += 1)
        {
            const p = st[i];
            const rc = (p[0] >= 330 && p[0] <= 545) ? p[5] : p[5] * rcScale; // flat, square-cornered wing bay
            const zm = p[2] + p[4] * (p[1] - p[2]);
            const sid = id + ("sec" ~ i);
            profiles = append(profiles, sectionSketch(context, sid, p[0], L, halfSection(p[3], p[1], p[2], zm, rc, p[6])));
            sketchIds = append(sketchIds, sid);
        }
        opLoft(context, id + "body", {
                    "profileSubqueries" : profiles,
                    "bodyType" : ToolBodyType.SOLID
                });
        var delSk = [];
        for (var sid in sketchIds)
        {
            delSk = append(delSk, qCreatedBy(sid, EntityType.BODY));
        }
        opDeleteBodies(context, id + "deleteSketches", { "entities" : qUnion(delSk) });
        // solid stock around the two hatch regions (consumed by hatchSystem; the shells made from it give surface-following plates)
        const regB = insidePiece(context, id + "regB", mainQ, makeBox(context, id + "regBBox", -70, 70, 20, 200, -12, 150, L), solidQ);
        const regC = insidePiece(context, id + "regC", mainQ, makeBox(context, id + "regCBox", -72, 72, 190, 390, 10, 150, L), solidQ);
        const regT = insidePiece(context, id + "regT", mainQ, makeBox(context, id + "regTBox", -40, 40, 670, 940, 20, 100, L), solidQ);
        const regS = insidePiece(context, id + "regS", mainQ, makeBox(context, id + "regSBox", -40, 40, 812, 966, 0, 100, L), solidQ); // stock for the tail slot doublers

        // ================= Wing root section (same as the Cessna Wing feature) =================
        const bellyZ = -58;
        const cW = definition.wingChord / mm;
        var wsec = { "x" : 0, "c" : cW, "yLE" : definition.wingLE / mm - L, "zPiv" : 0, "ang" : definition.wingIncidence, "t" : 0.14 };
        const wpts = nacaPoints(0.02, 0.4, 0.14, cW, 0.3, 36);
        var wmin = 1000000;
        for (var q in wpts)
        {
            const v = toSketch(wsec, q)[1];
            if (v < wmin)
                wmin = v;
        }
        wsec.zPiv = bellyZ - wmin;
        const wLEst = definition.wingLE / mm; // wing leading-edge station
        const padPos = [[-30, wLEst + 20], [30, wLEst + 20], [-30, wLEst + 170], [30, wLEst + 170]]; // bolts 20 / 170 mm behind the LE

        // ================= Internal structure (cut from solid copies BEFORE shelling) =================
        const joints = [193, 386, 579, 772];
        const ringW = 6; // joint ring width (and the height of its 45-degree chamfer wedge on the nose side)
        var flanges = [];
        for (var k = 0; k < size(joints); k += 1)
        {
            const s = joints[k];
            // 3 mm ring (1.5 each side of the joint) plus an 8 mm 45-degree chamfer wedge on its nose side, so the ring of the
            // nose-side piece (its top ring when printing standing on the front face) has no flat underside
            const bq = makeBox(context, id + ("flangeBox" ~ k), -150, 150, s - 1.5 - ringW, s + 1.5, -150, 150, L);
            flanges = append(flanges, insidePiece(context, id + ("flange" ~ k), mainQ, bq, solidQ));
        }
        if (definition.debugStage == 1)
            return;
        // Wing shelf: 1.5 mm plate just above the wing (also the SG90 servo tray), stations 262..458
        const shelfZ = -26.5;
        // Nov 20: floors were too thin for velcro: shelf 2.0 mm (was 1.2), battery + ESC floors 3.0 mm with ribs under the battery floor
        const trayBox = makeBox(context, id + "trayBox", -150, 150, 282, 538, shelfZ - 0.8, shelfZ + 2.7, L); // Nov 21: 3.5 mm
        const trayQ = insidePiece(context, id + "tray", mainQ, trayBox, solidQ);
        // Nov 23: pod wire hole through the wing shelf, over the wing centre's 12 x 7 mm wire passage (wing y -128.4 = station 354.1):
        // same stadium slot, so the servo plug and the camera/sensor wires reach the cabin
        opBoolean(context, id + "podWireShelf", {
                    "tools" : qUnion([makeBox(context, id + "podWireBox", -2.5, 2.5, 354.1 - 3.5, 354.1 + 3.5, shelfZ - 5, shelfZ + 8, L),
                            makeBox(context, id + "podWireBoxA", -6, -2.5, 354.1 - 3.5, 354.1 + 3.5, shelfZ - 5, shelfZ + 8, L),
                            makeBox(context, id + "podWireBoxB", 2.5, 6, 354.1 - 3.5, 354.1 + 3.5, shelfZ - 5, shelfZ + 8, L)]),
                    "targets" : trayQ,
                    "operationType" : BooleanOperationType.SUBTRACTION
                });
        // Nose battery + ESC tray: 2 mm plate at Z = -30 from station 40 to 190 (Tattu 3S 1300 forward, ESC behind it)
        const battZ = -30;
        const battBox = makeBox(context, id + "battBox", -150, 150, 40, 190, battZ - 2.8, battZ + 1.2, L); // Nov 21: 4 mm
        const battQ = insidePiece(context, id + "battTray", mainQ, battBox, solidQ);
        var floorRibs = [];
        for (var rx = -2; rx <= 2; rx += 1) // Nov 21: 5 ribs, 1.6 mm, under the battery floor down to the belly
            floorRibs = append(floorRibs, insidePiece(context, id + ("battRib" ~ (rx + 2)), mainQ, makeBox(context, id + ("battRibBox" ~ (rx + 2)), rx * 12 - 0.8, rx * 12 + 0.8, 40, 190, -150, battZ - 2.8, L), solidQ));
        // ESC mount in the Cockpit section: 1.2 mm bridge plate at Z -30, stations 240..270 (strap slot at 255), with a belly air exit behind it
        const escBox = makeBox(context, id + "escBox", -150, 150, 240, 270, battZ - 2.8, battZ + 1.2, L);
        const escQ = insidePiece(context, id + "escTray", mainQ, escBox, solidQ);
        // Nov 25 (Claude): 45-degree ribs (1.2 mm, every 15 mm) from the belly up to the front edges of the ESC plate (station 240) and the
        // wing shelf (station 282). Those edges were ~120 mm bridges when the Cockpit prints standing on its front face.
        for (var ri = -3; ri <= 3; ri += 1)
        {
            const rxx = ri * 15;
            floorRibs = append(floorRibs, insidePiece(context, id + ("escRamp" ~ (ri + 3)), mainQ, polyPrismX(context, id + ("escRampP" ~ (ri + 3)), [vector(240 - L, battZ - 2.3), vector(240 - L, -70), vector(240 - 37.7 - L, -70)], rxx - 0.6, rxx + 0.6), solidQ));
            floorRibs = append(floorRibs, insidePiece(context, id + ("shelfRamp" ~ (ri + 3)), mainQ, polyPrismX(context, id + ("shelfRampP" ~ (ri + 3)), [vector(282 - L, shelfZ - 0.3), vector(282 - L, -70), vector(282 - 43.2 - L, -70)], rxx - 0.6, rxx + 0.6), solidQ));
        }
        if (definition.debugStage == 7)
            return;
        // 4 x M4 bolt pads hanging from the shelf down onto the wing (the pocket cut shapes their bottoms to the airfoil + 0.3 mm)
        var pads = [];
        for (var i = 0; i < 4; i += 1)
        {
            const fchord = (padPos[i][1] - definition.wingLE / mm) / cW;
            const zTopWing = upperZAt(wsec, wpts, fchord);
            fCylinder(context, id + ("padCyl" ~ i), {
                        "bottomCenter" : vector(padPos[i][0], padPos[i][1] - L, zTopWing - 3) * mm, // trimmed to the wing surface by the pocket cut
                        "topCenter" : vector(padPos[i][0], padPos[i][1] - L, shelfZ + 1) * mm,
                        "radius" : 6 * mm
                    });
            // teardrop: 45-degree point toward the nose (the pad lies sideways when the piece prints standing on its front face)
            const tearQ = triPrismZ(context, id + ("padTear" ~ i), vector(padPos[i][0] - 4.8, padPos[i][1] - 3 - L), vector(padPos[i][0] + 4.8, padPos[i][1] - 3 - L),
                vector(padPos[i][0], padPos[i][1] - 7.8 - L), zTopWing - 3, shelfZ + 1);
            // cylinder and teardrop prism are trimmed separately and merge with everything else at the final union
            pads = append(pads, insidePiece(context, id + ("padCyl" ~ i ~ "p"), mainQ, qCreatedBy(id + ("padCyl" ~ i), EntityType.BODY), solidQ));
            pads = append(pads, insidePiece(context, id + ("padTear" ~ i ~ "p"), mainQ, tearQ, solidQ));
        }
        // front pads: 3 mm boss above the shelf (teardrop toward the nose like the pads) so the 5.6 mm insert hole is >= 9 mm deep
        for (var i = 0; i < 2; i += 1)
        {
            fCylinder(context, id + ("padTop" ~ i), {
                        "bottomCenter" : vector(padPos[i][0], padPos[i][1] - L, shelfZ + 1) * mm,
                        "topCenter" : vector(padPos[i][0], padPos[i][1] - L, shelfZ + 4.2) * mm,
                        "radius" : 6 * mm
                    });
            pads = append(pads, qCreatedBy(id + ("padTop" ~ i), EntityType.BODY));
            pads = append(pads, triPrismZ(context, id + ("padTopTear" ~ i), vector(padPos[i][0] - 4.8, padPos[i][1] - 3 - L), vector(padPos[i][0] + 4.8, padPos[i][1] - 3 - L),
                vector(padPos[i][0], padPos[i][1] - 7.8 - L), shelfZ + 1, shelfZ + 4.2));
        }
        // Joint bosses behind every joint: the flange is only 1.5 mm thick on the tail side, so a peg had almost nothing to grip in
        // the front of the Cockpit, Cabin, Tail cone and Fuselage 5. These give each joint hole 6 mm on that side too (they stand on
        // the print base when the piece prints on its front face). Same hole positions as the bulkhead ring holes below.
        for (var k = 0; k < size(joints); k += 1)
        {
            const s = joints[k];
            if (k >= 0)
            {
                // Nov 11 (the user's dad): screw joints with #4 self-tapping screws, no nuts. Each screw passes the nose-side ring and
                // bites into a 12 mm solid boss in the tail-side piece; the axis follows the taper so the 3.2 mm hole keeps ~2.9 mm
                // of wall to the outside along the whole boss.
                for (var j = 0; j < 4; j += 1)
                {
                    const pa = jointScrewPt(st, s, j, k);
                    const pb = jointScrewPt(st, s + 12, j, k);
                    const bid = id + ("jointBoss" ~ k ~ "_" ~ j);
                    const uq = vector((pb[0] - pa[0]) / 12, 1, (pb[1] - pa[1]) / 12);
                    // the axis is tilted, so the boss starts 0.75 mm past the joint plane: its tilted end face then stays on the
                    // tail-side piece (a 0.7 mm crescent of it landed on the nose-side piece and printed as a floating island);
                    // it still fuses into the 1.5 mm end wall it grows from
                    fCylinder(context, bid, {
                                "bottomCenter" : (vector(pa[0], s - L, pa[1]) + uq * 0.75) * mm,
                                "topCenter" : vector(pb[0], s + 12 - L, pb[1]) * mm,
                                "radius" : 4.2 * mm
                            });
                    pads = append(pads, insidePiece(context, bid + "p", mainQ, qCreatedBy(bid, EntityType.BODY), solidQ));
                    // straight 2 mm base from the joint plane (the print bed) so the tilted boss is attached from the first layer
                    const bbid = id + ("jointBossBase" ~ k ~ "_" ~ j);
                    fCylinder(context, bbid, {
                                "bottomCenter" : vector(pa[0], s - L, pa[1]) * mm,
                                "topCenter" : vector(pa[0], s + 2 - L, pa[1]) * mm,
                                "radius" : 4.2 * mm
                            });
                    pads = append(pads, insidePiece(context, id + ("jointBossBaseP" ~ k ~ "_" ~ j), mainQ, qCreatedBy(bbid, EntityType.BODY), solidQ));
                    if (k >= 2 || j < 2)
                    {
                        // nose side of the 772 joint (Tail cone back end): a solid block round each hole so the hole is a full circle
                        // like the tail side. The block hangs from the top end while printing, so its underside is a 45-degree ramp
                        // running down to the skin (no supports, no floating start).
                        const nrm = (j == 0 ? vector(-1, 0, 0) : (j == 1 ? vector(1, 0, 0) : (j == 2 ? vector(0, 0, -1) : vector(0, 0, 1))));
                        const tng = cross(nrm, vector(0, 1, 0));
                        const ghw = 5.0;
                        const gp0 = vector(pa[0], s - L, pa[1]);
                        const gsk = newSketchOnPlane(context, id + ("gusSk" ~ k ~ "_" ~ j), { "sketchPlane" : plane((gp0 - tng * ghw) * mm, tng, nrm) });
                        const gp = [vector(-ghw, 0), vector(14, 0), vector(14, -(6 + 14 + ghw)), vector(-ghw, -6)];
                        for (var g = 0; g < 4; g += 1)
                            skLineSegment(gsk, "l" ~ g, { "start" : gp[g] * mm, "end" : gp[(g + 1) % 4] * mm });
                        skSolve(gsk);
                        opExtrude(context, id + ("gusEx" ~ k ~ "_" ~ j), { "entities" : qSketchRegion(id + ("gusSk" ~ k ~ "_" ~ j)), "direction" : tng, "endBound" : BoundingType.BLIND, "endDepth" : 2 * ghw * mm });
                        pads = append(pads, insidePiece(context, id + ("gusP" ~ k ~ "_" ~ j), mainQ, qCreatedBy(id + ("gusEx" ~ k ~ "_" ~ j), EntityType.BODY), solidQ));
                    }
                    if (k < 2 && j >= 2)
                    {
                        // front-joint top screws: the joint ring is only ~4 mm deep there, so a compact block under the top skin
                        // makes the hole a full circle. 3 mm straight, then a 45-degree ramp up to the skin, so it stops behind
                        // the hatch edge (s - 10 / s - 11) and needs no support; it is clipped to the inside of the skin.
                        const tz = pa[1];
                        const tpts = [vector(s - L, tz + 14), vector(s - L, tz - 4.2), vector(s - 3 - L, tz - 4.2), vector(s - 3 - 18 - L, tz - 4.2 + 18), vector(s - 21 - L, tz + 14)];
                        const tq = polyPrismX(context, id + ("topBlk" ~ k ~ "_" ~ j), tpts, pa[0] - 4.2, pa[0] + 4.2);
                        pads = append(pads, insidePiece(context, id + ("topBlkP" ~ k ~ "_" ~ j), mainQ, tq, solidQ));
                    }
                }
                continue;
            }
            const fb = evBox3d(context, { "topology" : flanges[k], "tight" : true });
            const bcx = (fb.minCorner[0] + fb.maxCorner[0]) / 2;
            const bcz = (fb.minCorner[2] + fb.maxCorner[2]) / 2;
            const be = 3 * mm;
            const bp = [vector(fb.minCorner[0] + be, 0 * mm, bcz), vector(fb.maxCorner[0] - be, 0 * mm, bcz),
                    vector(bcx, 0 * mm, fb.minCorner[2] + be), vector(bcx, 0 * mm, fb.maxCorner[2] - be)];
            for (var j = 0; j < 4; j += 1)
            {
                const bid = id + ("jointBoss" ~ k ~ "_" ~ j);
                fCylinder(context, bid, {
                            "bottomCenter" : bp[j] + vector(0, s - L, 0) * mm,
                            "topCenter" : bp[j] + vector(0, s + 6 - L, 0) * mm,
                            "radius" : 4 * mm
                        });
                pads = append(pads, insidePiece(context, bid + "p", mainQ, qCreatedBy(bid, EntityType.BODY), solidQ));
            }
        }
        // Nov 11: two solid posts under the stab slot (stations 840 / 870) for the #4 screws that come up from the belly into the
        // stab centre; teardrop toward the nose (they lie sideways when the piece prints standing on its front face)
        for (var i = 0; i < 2; i += 1)
        {
            const ys = (i == 0 ? 840 : 870) - L;
            const cid = id + ("stabPost" ~ i);
            fCylinder(context, cid, { "bottomCenter" : vector(0, ys, -40) * mm, "topCenter" : vector(0, ys, 19) * mm, "radius" : 4.5 * mm });
            pads = append(pads, insidePiece(context, cid + "p", mainQ, qCreatedBy(cid, EntityType.BODY), solidQ));
            const tq = triPrismZ(context, id + ("stabTear" ~ i), vector(-3.6, ys - 2.7), vector(3.6, ys - 2.7), vector(0, ys - 6.4), -40, 19);
            pads = append(pads, insidePiece(context, id + ("stabTearP" ~ i), mainQ, tq, solidQ));
        }
        // Nov 11: solid bars across the hollow fin-root arch at the two fin screws (stations 860 / 900), so each screw hole is
        // fully surrounded; teardrop toward the nose for printing. The fin slot cut later reopens the slot for the fin tang.
        for (var i = 0; i < 2; i += 1)
        {
            const fy = (i == 0 ? 860 : 900) - L;
            const fz = i == 0 ? 48 : 46.5;
            const fcid = id + ("finBossCyl" ~ i);
            fCylinder(context, fcid, { "bottomCenter" : vector(-20, fy, fz) * mm, "topCenter" : vector(20, fy, fz) * mm, "radius" : 3.5 * mm });
            pads = append(pads, insidePiece(context, id + ("finBossCylP" ~ i), mainQ, qCreatedBy(fcid, EntityType.BODY), solidQ));
            const ftq = triPrismX(context, id + ("finBossTear" ~ i), vector(fy - 2.1, fz - 2.8), vector(fy - 2.1, fz + 2.8), vector(fy - 4.95, fz), -20, 20);
            pads = append(pads, insidePiece(context, id + ("finBossTearP" ~ i), mainQ, ftq, solidQ));
        }
        // Nov 20: PUSHROD GUIDES (the long rods bent when the servos pushed). A 6 mm post with an eyelet on each rod every ~100 mm,
        // from the servo tray in the cabin and from the roof / right wall in the tail cone. Each post has a 45-degree teardrop toward the
        // nose (the pieces print standing on their front face). The eyelet holes (2.8 mm, for the 2 mm carbon rod) are cut later.
        const rodR = function(s) { const f = (s - 343) / 593.8; return vector(2 + 7.5 * f, s, 62 * f); };
        const rodE = function(s) { const f = (s - 357) / 498; return vector(26 - 13 * f, s, 9 * f); };
        // [rod (0 rudder, 1 elevator), station, anchor: "tray" | "roof" | "wall"]
        const guides = [[0, 460, "tray"], [1, 460, "tray"], [0, 530, "tray"], [1, 530, "tray"], [0, 610, "roof"], [1, 610, "wall"],
                [0, 700, "roof"], [1, 700, "wall"], [0, 760, "roof"], [1, 760, "wall"]];
        var eyelets = [];
        for (var gi = 0; gi < size(guides); gi += 1)
        {
            const gsS = guides[gi][1];
            const p = guides[gi][0] == 0 ? rodR(gsS) : rodE(gsS);
            const gid = id + ("guide" ~ gi);
            const an = guides[gi][2];
            if (an == "wall")
            {
                fCylinder(context, gid, { "bottomCenter" : vector(p[0] - 3, gsS - L, p[2]) * mm, "topCenter" : vector(150, gsS - L, p[2]) * mm, "radius" : 3 * mm });
                pads = append(pads, insidePiece(context, gid + "p", mainQ, qCreatedBy(gid, EntityType.BODY), solidQ));
                pads = append(pads, insidePiece(context, gid + "t", mainQ, triPrismX(context, gid + "tear", vector(gsS - 1.8 - L, p[2] - 2.4), vector(gsS - 1.8 - L, p[2] + 2.4), vector(gsS - 4.3 - L, p[2]), p[0] - 3, 150), solidQ));
            }
            else
            {
                const z0 = an == "tray" ? shelfZ : p[2] - 3;
                const z1 = an == "tray" ? p[2] + 3 : 150;
                if (an == "tray")
                {
                    // Nov 25 (Claude): tray posts LEAN BACK 45 degrees (base forward on the shelf, top at the eyelet). Upright, they printed as
                    // sideways bars stuck out from the shelf (the Cabin stands on its front face) and needed tree supports that failed in LW-PLA.
                    const hP = z1 - z0;
                    fCylinder(context, gid, { "bottomCenter" : vector(p[0], gsS - hP - 3 - L, z0 - 3) * mm, "topCenter" : vector(p[0], gsS - L, z1) * mm, "radius" : 3 * mm });
                    pads = append(pads, insidePiece(context, gid + "p", mainQ, qCreatedBy(gid, EntityType.BODY), solidQ));
                }
                else
                {
                    fCylinder(context, gid, { "bottomCenter" : vector(p[0], gsS - L, z0) * mm, "topCenter" : vector(p[0], gsS - L, z1) * mm, "radius" : 3 * mm });
                    pads = append(pads, insidePiece(context, gid + "p", mainQ, qCreatedBy(gid, EntityType.BODY), solidQ));
                    pads = append(pads, insidePiece(context, gid + "t", mainQ, triPrismZ(context, gid + "tear", vector(p[0] - 2.4, gsS - 1.8 - L), vector(p[0] + 2.4, gsS - 1.8 - L), vector(p[0], gsS - 4.3 - L), z0, z1), solidQ));
                }
            }
            const dir = guides[gi][0] == 0 ? rodR(gsS + 10) - rodR(gsS - 10) : rodE(gsS + 10) - rodE(gsS - 10);
            const u = dir / norm(dir);
            const eyL = an == "tray" ? 14 : 6; // Nov 25 (Claude): the leaning tray posts pass just under the rod in front of the eyelet, so their rod hole runs 14 mm each way
            eyelets = append(eyelets, [vector(p[0], p[1] - L, p[2]) - u * eyL, vector(p[0], p[1] - L, p[2]) + u * eyL]);
        }
        pads = concatenateArrays([pads, floorRibs]);
        if (definition.debugStage == 2)
            return;
        // Nose gear boss just behind the firewall
        fCylinder(context, id + "noseBossCyl", {
                    "bottomCenter" : vector(0, 25 - L, -90) * mm,
                    "topCenter" : vector(0, 25 - L, -28) * mm,
                    "radius" : 9 * mm
                });
        // teardrop point toward the nose, like the pads
        const noseTear = triPrismZ(context, id + "noseTear", vector(-7.2, 20.5 - L), vector(7.2, 20.5 - L), vector(0, 13.3 - L), -90, -28);
        const noseBoss = insidePiece(context, id + "noseBoss", mainQ, qCreatedBy(id + "noseBossCyl", EntityType.BODY), solidQ);
        const noseTearPiece = insidePiece(context, id + "noseTearP", mainQ, noseTear, solidQ);
        // Nov 21: NOSE GEAR CHIN BLOCK, printed with the Nose (the glued-on block fell off): solid, 18 mm wide, from the firewall
        // back to station 40, 13 mm below the belly, round at the back. The 2.1 mm wire goes up a 30 mm deep hole through it and the
        // boss, and a #4 screw from the right side clamps it.
        // Nov 21 v5: streamlined chin (was a plain box): 45-degree front (prints without support on the front face), flat bottom
        // 19..34 round the gear wire (s 25), then a 30-degree tail back up into the belly (meets it at about station 50)
        const chinQ = polyPrismX(context, id + "chinFair", [vector(0.5 - L, -26.5), vector(0.5 - L, -29.5), vector(19 - L, -48), vector(34 - L, -48), vector(52 - L, -37.6)], -9.5, 9.5); // tail meets the belly at ~s 49.5

        // Firewall plate (made last: it shares the front face with the main body) follows the cowl shape exactly
        const fwBox = makeBox(context, id + "firewallBox", -150, 150, -1, definition.firewall / mm, -150, 150, L);
        const firewallQ = insidePiece(context, id + "firewall", mainQ, fwBox, solidQ);

        if (definition.debugStage == 3)
            return;
        // ================= Shell thin (open at the tail tip) =================
        const tailFace = qContainsPoint(qOwnedByBody(mainQ, EntityType.FACE), vector(0, L, 34) * mm);
        opShell(context, id + "shell", {
                    "entities" : tailFace,
                    "thickness" : -max(definition.wall, 0.9 * mm) // Nov 21 v6 lightening: 0.9 mm skin (0.8 made the joint-ring merge fail); floors, joints, hatch edges stay thick
                });

        // ================= Bulkhead rings: lightening hole + 4 joint bolt holes =================
        var cutTools = [];
        for (var k = 0; k < size(flanges); k += 1)
        {
            const s = joints[k];
            const bb = evBox3d(context, { "topology" : flanges[k], "tight" : true });
            const x0 = bb.minCorner[0];
            const x1 = bb.maxCorner[0];
            const z0 = bb.minCorner[2];
            const z1 = bb.maxCorner[2];
            // lightening hole = the section shape inset by the ring width (never breaks through the narrower roof)
            const sp = sectionAt(st, s);
            if (sp[3] > 2 * ringW + 6 && sp[1] - sp[2] > 2 * ringW + 6)
            {
                const zmL = sp[2] + ringW + sp[4] * (sp[1] - sp[2] - 2 * ringW);
                // flat ring part: inset-8 hole from 1.5 mm ahead of the joint to past the tail side
                const lsk = sectionSketch(context, id + ("lightenSk" ~ k), s - 1.5, L,
                    halfSection(sp[3] - ringW, sp[1] - ringW, sp[2] + ringW, zmL, max(sp[5] - ringW / 2, 2), sp[6]));
                opExtrude(context, id + ("lighten" ~ k), {
                            "entities" : lsk,
                            "direction" : vector(0, 1, 0),
                            "endBound" : BoundingType.BLIND,
                            "endDepth" : 6.5 * mm
                        });
                // chamfer part: the hole widens at 45 degrees from inset 8 (at s - 1.5) to inset 1.1 (just inside the skin) at s - 7.6, past the wedge's nose face so no film is left
                const insetS = definition.wall / mm + 0.3;
                const spN = sectionAt(st, s - 1.6 - ringW);
                const zmN = spN[2] + insetS + spN[4] * (spN[1] - spN[2] - 2 * insetS);
                const lskA = sectionSketch(context, id + ("lightenSkA" ~ k), s - 1.5, L,
                    halfSection(sp[3] - ringW, sp[1] - ringW, sp[2] + ringW, zmL, max(sp[5] - ringW / 2, 2), sp[6]));
                const lskB = sectionSketch(context, id + ("lightenSkB" ~ k), s - 1.6 - ringW, L,
                    halfSection(spN[3] - insetS, spN[1] - insetS, spN[2] + insetS, zmN, max(spN[5] - insetS / 2, 2), spN[6]));
                opLoft(context, id + ("lightenCone" ~ k), { "profileSubqueries" : [lskB, lskA], "bodyType" : ToolBodyType.SOLID });
                opDeleteBodies(context, id + ("lightenSkDel" ~ k), {
                            "entities" : qUnion([qCreatedBy(id + ("lightenSk" ~ k), EntityType.BODY), qCreatedBy(id + ("lightenSkA" ~ k), EntityType.BODY), qCreatedBy(id + ("lightenSkB" ~ k), EntityType.BODY)])
                        });
                opBoolean(context, id + ("lightenCut" ~ k), {
                            "tools" : qUnion([qCreatedBy(id + ("lighten" ~ k), EntityType.BODY), qCreatedBy(id + ("lightenCone" ~ k), EntityType.BODY)]),
                            "targets" : flanges[k],
                            "operationType" : BooleanOperationType.SUBTRACTION
                        });
            }
            const cx = (x0 + x1) / 2;
            const cz = (z0 + z1) / 2;
            if (k >= 0)
            {
                // Nov 11: screw-joint holes (3.2 mm, as before) on the tapered axis through the ring and 11.5 mm into the boss
                for (var j = 0; j < 4; j += 1)
                {
                    const pa = jointScrewPt(st, s, j, k);
                    const pb = jointScrewPt(st, s + 12, j, k);
                    const uu = vector((pb[0] - pa[0]) / 12, 1, (pb[1] - pa[1]) / 12);
                    const p0 = vector(pa[0], s - L, pa[1]);
                    const hid = id + ("jointHole" ~ k ~ "_" ~ j);
                    fCylinder(context, hid, { "bottomCenter" : (p0 - uu * 8) * mm, "topCenter" : (p0 + uu * 11.5) * mm, "radius" : 1.6 * mm });
                    cutTools = append(cutTools, qCreatedBy(hid, EntityType.BODY));
                    if (k >= 2 || j < 2)
                    {
                        // head seat in the block: 45-degree countersink 4.5..6.5 mm in front of the joint (centres a pan head, prints
                        // without support) plus a 7.2 mm access bore for the head and screwdriver
                        fCone(context, id + ("seatCone" ~ k ~ "_" ~ j), { "bottomCenter" : (p0 - uu * 4.5) * mm, "topCenter" : (p0 - uu * 8.0) * mm, "bottomRadius" : 1.6 * mm, "topRadius" : 3.6 * mm }); // 60-degree seat: stays printable on the side the 10-degree axis tilt flattens
                        fCylinder(context, id + ("seatBore" ~ k ~ "_" ~ j), { "bottomCenter" : (p0 - uu * 7.99) * mm, "topCenter" : (p0 - uu * 25) * mm, "radius" : 3.6 * mm });
                        cutTools = append(cutTools, qCreatedBy(id + ("seatCone" ~ k ~ "_" ~ j), EntityType.BODY));
                        cutTools = append(cutTools, qCreatedBy(id + ("seatBore" ~ k ~ "_" ~ j), EntityType.BODY));
                    }
                    if (k < 2 && j >= 2)
                    {
                        // head seat for the front-joint top screws: 60-degree cone 0.5..4 mm in front of the joint, access bore ahead
                        // (reach the head through the hatch opening)
                        fCone(context, id + ("tSeatCone" ~ k ~ "_" ~ j), { "bottomCenter" : (p0 - uu * 0.5) * mm, "topCenter" : (p0 - uu * 4.0) * mm, "bottomRadius" : 1.6 * mm, "topRadius" : 3.6 * mm });
                        fCylinder(context, id + ("tSeatBore" ~ k ~ "_" ~ j), { "bottomCenter" : (p0 - uu * 3.99) * mm, "topCenter" : (p0 - uu * 9.0) * mm, "radius" : 3.6 * mm }); // stops before the hatch (a longer bore cut grooves into the canopy hatch)
                        cutTools = append(cutTools, qCreatedBy(id + ("tSeatCone" ~ k ~ "_" ~ j), EntityType.BODY));
                        cutTools = append(cutTools, qCreatedBy(id + ("tSeatBore" ~ k ~ "_" ~ j), EntityType.BODY));
                    }
                }
                continue;
            }
            const e = 3 * mm; // M3 holes 3 mm in from the skin (1.4 mm of ring each side of the hole)
            const pts = [vector(x0 + e, 0 * mm, cz), vector(x1 - e, 0 * mm, cz), vector(cx, 0 * mm, z0 + e), vector(cx, 0 * mm, z1 - e)];
            for (var j = 0; j < 4; j += 1)
            {
                const hid = id + ("jointHole" ~ k ~ "_" ~ j);
                fCylinder(context, hid, {
                            "bottomCenter" : pts[j] + vector(0, s - 6 - L, 0) * mm,
                            "topCenter" : pts[j] + vector(0, s + 6 - L, 0) * mm,
                            "radius" : 1.6 * mm
                        });
                cutTools = append(cutTools, qCreatedBy(hid, EntityType.BODY));
            }
        }

        // Nov 11: tail screws (#4 self-tapping). Fin: two 2.6 mm holes straight across the solid fin-root collar (drill the fin tang
        // through them). Stab: two screws up from the belly through the posts; the head sits in a 6.6 mm counterbore at Z 12 so a
        // 12.7 mm screw passes the 6 mm post top and bites ~6 mm into the stab centre boss.
        for (var i = 0; i < 2; i += 1)
        {
            const fy = (i == 0 ? 860 : 900) - L;
            const fz = i == 0 ? 48 : 46.5;
            fCylinder(context, id + ("finScrew" ~ i), { "bottomCenter" : vector(-20, fy, fz) * mm, "topCenter" : vector(20, fy, fz) * mm, "radius" : 1.3 * mm });
            cutTools = append(cutTools, qCreatedBy(id + ("finScrew" ~ i), EntityType.BODY));
            const ys = (i == 0 ? 840 : 870) - L;
            fCylinder(context, id + ("stabScrewCb" ~ i), { "bottomCenter" : vector(0, ys, -40) * mm, "topCenter" : vector(0, ys, 12) * mm, "radius" : 3.3 * mm });
            fCylinder(context, id + ("stabScrewHole" ~ i), { "bottomCenter" : vector(0, ys, 11) * mm, "topCenter" : vector(0, ys, 25) * mm, "radius" : 1.8 * mm });
            cutTools = append(cutTools, qCreatedBy(id + ("stabScrewCb" ~ i), EntityType.BODY));
            cutTools = append(cutTools, qCreatedBy(id + ("stabScrewHole" ~ i), EntityType.BODY));
        }
        if (definition.debugStage == 4)
            return;
        // ================= Dorsal fairing + fin root collar (Corvalis-style), replaces the old flat dorsal strake =================
        // Top edge: nearly level from station 690 (Z 61.9) to 821 (62.5), then a 44.4 mm radius arc that meets the fin leading edge
        // at (852.4, 75.5) rising at 45 degrees (the fuselage prints standing on its front face, so the edge may not exceed 45).
        // Behind the junction the fairing is a 15 mm tall concave root collar (6 mm foot) around the fin, fading out at station 911,
        // ahead of the rudder hinge (916.7). Fin half-thickness at the skin level from the Cessna Tail root section (NACA 0065, c 118).
        const topZ = function(s)
            {
                if (s <= 821)
                    return 61.9 + 0.6 * (s - 690) / 131;
                if (s <= 852.4)
                    return 106.9 - sqrt(44.4 ^ 2 - (s - 821) ^ 2);
                return roofAt(s)[0] + 15;
            };
        const finHalfT = function(s)
            {
                if (s < 840.3)
                    return 0;
                const f = min((s - 840) / 118, 0.999);
                return (5 * 0.065 * (0.2969 * sqrt(f) - 0.1260 * f - 0.3516 * f ^ 2 + 0.2843 * f ^ 3 - 0.1015 * f ^ 4)) * 118 + f * 0.3;
            };
        const footF = function(s)
            {
                if (s < 840)
                    return min(3.5, 6 * (topZ(s) - roofAt(s)[0]) / 15); // narrow blade foot: stays off the rudder pushrod slot (x 4..16, 785..840)
                if (s < 846)
                    return 3.5 + 2.5 * (s - 840) / 6;
                if (s <= 895)
                    return 6;
                return max(2.0, 6 - 4.0 * (s - 895) / 16); // fade out ahead of the hinge. Nov 22: never thinner than 2 mm (0.6 mm ends looked/were weak)
            };
        const gFn = function(u) { return 1 - sqrt(max(0, 1 - (1 - u) ^ 2)); }; // concave quarter-ellipse: 1 at the foot, 0 at the top
        const fairSt = [690, 730, 770, 800, 821, 832, 840, 845, 849, 852.4, 856, 862, 870, 880, 892, 902, 911];
        var fairProfiles = [];
        var fairSk = [];
        for (var i = 0; i < size(fairSt); i += 1)
        {
            const s = fairSt[i];
            const zc = roofAt(s)[0];
            var zt = topZ(s);
            const Hf = min(zt - zc, 15);
            if (zt < zc + Hf + 0.3)
                zt = zc + Hf + 0.3;
            const blade = zt > zc + Hf + 0.5;
            const T = finHalfT(s);
            const F = footF(s);
            const xf = max(T + F, 1.0);
            const zf = roofZ(s, xf) - 0.5; // foot 0.5 mm into the skin (trimmed back to skin - 0.3 below)
            var right = [vector(xf, zf - 5), vector(xf, zf)];
            for (var u in [0.12, 0.3, 0.5, 0.72, 0.9])
            {
                const x = max(T + F * gFn(u), 1.0); // the blade is never thinner than 2 mm, so the half-profile never folds back
                right = append(right, vector(x, roofZ(s, x) + Hf * u));
            }
            right = append(right, vector(max(T, blade ? 2.0 : 1.0), zc + Hf));
            right = append(right, vector(1.0, zt));
            const sid = id + ("fairSk" ~ i);
            const sk = newSketchOnPlane(context, sid, {
                    "sketchPlane" : plane(vector(0, s - L, 0) * mm, vector(0, -1, 0), vector(1, 0, 0))
                });
            var left = [];
            for (var k = size(right) - 1; k >= 0; k -= 1)
                left = append(left, vector(-right[k][0], right[k][1]));
            // entity sequence is identical on every profile: line, spline, line, line(top), line, spline, line, line(bottom)
            skLineSegment(sk, "r0", { "start" : right[0] * mm, "end" : right[1] * mm });
            var rs = [];
            for (var k = 1; k <= 7; k += 1)
                rs = append(rs, right[k] * mm);
            skFitSpline(sk, "r1", { "points" : rs });
            skLineSegment(sk, "r2", { "start" : right[7] * mm, "end" : right[8] * mm });
            skLineSegment(sk, "top", { "start" : right[8] * mm, "end" : left[0] * mm });
            skLineSegment(sk, "l2", { "start" : left[0] * mm, "end" : left[1] * mm });
            var ls = [];
            for (var k = 1; k <= 7; k += 1)
                ls = append(ls, left[k] * mm);
            skFitSpline(sk, "l1", { "points" : ls });
            skLineSegment(sk, "l0", { "start" : left[7] * mm, "end" : left[8] * mm });
            skLineSegment(sk, "bot", { "start" : left[8] * mm, "end" : right[0] * mm });
            skSolve(sk);
            fairProfiles = append(fairProfiles, qSketchRegion(sid));
            fairSk = append(fairSk, qCreatedBy(sid, EntityType.BODY));
        }
        opLoft(context, id + "fairing", { "profileSubqueries" : fairProfiles, "bodyType" : ToolBodyType.SOLID });
        const fairQ = qCreatedBy(id + "fairing", EntityType.BODY);
        // hollow core of the dorsal blade (0.5 mm skin), stations 790..846, ends before the fin leading edge
        const coreSt = [790, 821, 832, 840, 846];
        var coreProfiles = [];
        for (var i = 0; i < size(coreSt); i += 1)
        {
            const s = coreSt[i];
            const zc = roofAt(s)[0];
            const zt = topZ(s);
            const Hf = min(zt - zc, 15);
            const F = footF(s);
            var right = [vector(F - 0.6, zc - 2), vector(F - 0.6, roofZ(s, F - 0.6) + 0.3)];
            for (var u in [0.12, 0.3, 0.5, 0.72, 0.9])
                right = append(right, vector(max(0.4, F * gFn(u) - 0.6), roofZ(s, F * gFn(u)) + Hf * u));
            right = append(right, vector(0.4, zt - 0.7));
            const sid = id + ("coreSk" ~ i);
            const sk = newSketchOnPlane(context, sid, {
                    "sketchPlane" : plane(vector(0, s - L, 0) * mm, vector(0, -1, 0), vector(1, 0, 0))
                });
            var pts = [];
            for (var k = 0; k < size(right); k += 1)
                pts = append(pts, right[k]);
            for (var k = size(right) - 1; k >= 0; k -= 1)
                pts = append(pts, vector(-right[k][0], right[k][1]));
            for (var k = 0; k < size(pts); k += 1)
                skLineSegment(sk, "c" ~ k, { "start" : pts[k] * mm, "end" : pts[(k + 1) % size(pts)] * mm });
            skSolve(sk);
            coreProfiles = append(coreProfiles, qSketchRegion(sid));
            fairSk = append(fairSk, qCreatedBy(sid, EntityType.BODY));
        }
        opLoft(context, id + "fairCore", { "profileSubqueries" : coreProfiles, "bodyType" : ToolBodyType.SOLID });
        // fin clearance: the Cessna Tail fin (Nov 22 v7: NACA 0065 -> 009, chord 118 -> 84, LE 840 -> 935 over Z 52 -> 241) offset 0.3 mm,
        // as a ruled loft between its sections at Z 40 and Z 90
        var finProf = [];
        for (var k = 0; k < 2; k += 1)
        {
            const z = k == 0 ? 40 : 90;
            const f = (z - 52) / 189;
            const c = 118 - 34 * f;
            const le = 840 + 95 * f;
            const pts = offsetLoop(nacaPoints(0, 0.4, 0.065 + 0.025 * f, c, 0.6, 36), -0.45); // Nov 22 v7: 1.2 mm fin TE, 0.45 clearance
            const sid = id + ("finToolSk" ~ k);
            const sk = newSketchOnPlane(context, sid, { "sketchPlane" : plane(vector(0, 0, z) * mm, vector(0, 0, 1), vector(0, 1, 0)) });
            var sp = [];
            for (var p in pts)
                sp = append(sp, vector(le - L + p[0], p[1]) * mm);
            skFitSpline(sk, "s", { "points" : sp });
            skLineSegment(sk, "te", { "start" : sp[size(sp) - 1], "end" : sp[0] });
            skSolve(sk);
            finProf = append(finProf, qSketchRegion(sid));
            fairSk = append(fairSk, qCreatedBy(sid, EntityType.BODY));
        }
        opLoft(context, id + "finTool", { "profileSubqueries" : finProf, "bodyType" : ToolBodyType.SOLID });
        // Nov 8: the fin is lowered in from above and its upper sections are wider than the collar at its front, so it jammed on
        // the way in (its root is its widest part there). Clear the fairing for the fin's whole path: its sections from Z 50 to 160 (offset 0.3 mm), each extruded
        // straight up through the collar height.
        var finPath = [];
        for (var fh = 50; fh <= 160; fh += 5)
        {
            const fpF = (fh - 52) / 189;
            const fpC = 118 - 34 * fpF;
            const fpLE = 840 + 95 * fpF;
            const fpPts = offsetLoop(nacaPoints(0, 0.4, 0.065 + 0.025 * fpF, fpC, 0.6, 36), -0.45);
            const fpSid = id + ("finPathSk" ~ fh);
            const fpSk = newSketchOnPlane(context, fpSid, { "sketchPlane" : plane(vector(0, 0, 40) * mm, vector(0, 0, 1), vector(0, 1, 0)) });
            var fpSp = [];
            for (var fq in fpPts)
                fpSp = append(fpSp, vector(fpLE - L + fq[0], fq[1]) * mm);
            skFitSpline(fpSk, "s", { "points" : fpSp });
            skLineSegment(fpSk, "te", { "start" : fpSp[size(fpSp) - 1], "end" : fpSp[0] });
            skSolve(fpSk);
            opExtrude(context, id + ("finPath" ~ fh), {
                        "entities" : qSketchRegion(fpSid),
                        "direction" : vector(0, 0, 1),
                        "endBound" : BoundingType.BLIND,
                        "endDepth" : 50 * mm
                    });
            fairSk = append(fairSk, qCreatedBy(fpSid, EntityType.BODY));
            finPath = append(finPath, qCreatedBy(id + ("finPath" ~ fh), EntityType.BODY));
        }
        opDeleteBodies(context, id + "fairSkDel", { "entities" : qUnion(fairSk) });
        // trim to the skin: remove the body interior deeper than 0.3 mm below the outer surface, then the fin clearance and the core
        const S03t = shellCopy(context, id + "S03t", regT, 0.3, solidQ);
        opBoolean(context, id + "interior", { "tools" : S03t, "targets" : regT, "operationType" : BooleanOperationType.SUBTRACTION });
        opBoolean(context, id + "fairCut", {
                    "tools" : qUnion(concatenateArrays([[regT, qCreatedBy(id + "finTool", EntityType.BODY), qCreatedBy(id + "fairCore", EntityType.BODY)], finPath])),
                    "targets" : fairQ,
                    "operationType" : BooleanOperationType.SUBTRACTION
                });

        // ================= Merge all structure into the fuselage =================
        var mergeList = [mainQ, firewallQ, noseBoss, noseTearPiece, trayQ, battQ, escQ, fairQ, chinQ];
        for (var f in flanges)
        {
            mergeList = append(mergeList, f);
        }
        for (var pq in pads)
        {
            mergeList = append(mergeList, pq);
        }
        // Nov 21 v6: merge one piece at a time (with the 0.9 mm skin a single all-at-once union fails; step by step it works)
        for (var mi = 1; mi < size(mergeList); mi += 1)
            opBoolean(context, id + ("mergeStep" ~ mi), { "tools" : qUnion([mainQ, mergeList[mi]]), "operationType" : BooleanOperationType.UNION });

        if (definition.debugStage == 5)
            return;
        // ================= Holes and slots =================
        // Motor: 4 x M3 cross pattern + 8 mm shaft clearance
        const a = definition.holeA / 2;
        const b = definition.holeB / 2;
        const centers = [vector(1, 0, 0) * a, vector(-1, 0, 0) * a, vector(0, 0, 1) * b, vector(0, 0, -1) * b];
        const radial = [vector(1, 0, 0), vector(-1, 0, 0), vector(0, 0, 1), vector(0, 0, -1)];
        // radial slots 3.4 wide x 2 long (two r1.7 ends 1 mm in / out plus a box) so the measured 16 x 19 pattern fits with +/-1 mm
        for (var i = 0; i < 4; i += 1)
        {
            const c = centers[i] / mm;
            const d = radial[i];
            for (var k = 0; k < 2; k += 1)
            {
                const e = c + d * (k == 0 ? -1 : 1);
                fCylinder(context, id + ("motorHole" ~ i ~ "_" ~ k), {
                            "bottomCenter" : vector(e[0], -L - 5, e[2]) * mm,
                            "topCenter" : vector(e[0], -L + 15, e[2]) * mm,
                            "radius" : 1.8 * mm // Nov 23: 3.6 clearance for the M3 motor screws (was 3.4)
                        });
                cutTools = append(cutTools, qCreatedBy(id + ("motorHole" ~ i ~ "_" ~ k), EntityType.BODY));
            }
            const hx = abs(d[0]) * 1 + abs(d[2]) * 1.65; // box 0.05 inside the round ends: no tangent faces between the tools
            const hz = abs(d[2]) * 1 + abs(d[0]) * 1.65;
            cutTools = append(cutTools, makeBox(context, id + ("motorSlot" ~ i), c[0] - hx, c[0] + hx, -5, 15, c[2] - hz, c[2] + hz, L));
        }
        fCylinder(context, id + "shaftHole", {
                    "bottomCenter" : vector(0, -L - 5, 0) * mm,
                    "topCenter" : vector(0, -L + 15, 0) * mm,
                    "radius" : 4 * mm
                });
        cutTools = append(cutTools, qCreatedBy(id + "shaftHole", EntityType.BODY));

        // Cooling: two cowl inlets beside the motor + a belly exit slot behind the cowl (ESC / battery airflow)
        for (var i = 0; i < 2; i += 1)
        {
            fCylinder(context, id + ("inlet" ~ i), {
                        "bottomCenter" : vector(INLETS[i][0], -L - 5, INLETS[i][1]) * mm,
                        "topCenter" : vector(INLETS[i][0], -L + 15, INLETS[i][1]) * mm,
                        "radius" : INLET_R * mm
                    });
            cutTools = append(cutTools, qCreatedBy(id + ("inlet" ~ i), EntityType.BODY));
        }
        // Motor wire slot 10 x 6 below the shaft, between the lower motor screw and the inlets
        cutTools = append(cutTools, makeBox(context, id + "wireSlot", WIRE_SLOT[0], WIRE_SLOT[1], -5, 15, WIRE_SLOT[2], WIRE_SLOT[3], L));
        // Motor guard: 4 x M3 (3.2 mm) at 45/135/225/315 degrees on radius can/2 + 8, clear of the A/B motor screw cross
        const gR = definition.motorDia / mm / 2 + 12; // Nov 21: 4 mm further out (the motor wires come out right where the holes were)
        for (var i = 0; i < 4; i += 1)
        {
            const ang = (45 + 90 * i) * degree;
            fCylinder(context, id + ("guardHole" ~ i), {
                        "bottomCenter" : vector(gR * cos(ang), -L - 5, gR * sin(ang)) * mm,
                        "topCenter" : vector(gR * cos(ang), -L + 15, gR * sin(ang)) * mm,
                        "radius" : 1.8 * mm // Nov 23: 3.6 clearance for M3 (3.2 printed ~2.85 and an M3 would not pass)
                    });
            cutTools = append(cutTools, qCreatedBy(id + ("guardHole" ~ i), EntityType.BODY));
            // M3 hex nut pocket (5.6 across flats, 2.6 deep) in the back face of the firewall: nuts glued in, guard removable from the front
            const nsk = newSketchOnPlane(context, id + ("nutSk" ~ i), {
                    "sketchPlane" : plane(vector(0, definition.firewall + 0.5 * mm - L * mm, 0), vector(0, -1, 0), vector(1, 0, 0))
                });
            skRegularPolygon(nsk, "hex", {
                        "center" : vector(gR * cos(ang), gR * sin(ang)) * mm,
                        "firstVertex" : vector(gR * cos(ang) + 2.8 / cos(30 * degree), gR * sin(ang)) * mm,
                        "sides" : 6
                    });
            skSolve(nsk);
            opExtrude(context, id + ("nutPocket" ~ i), {
                        "entities" : qSketchRegion(id + ("nutSk" ~ i)),
                        "direction" : vector(0, -1, 0),
                        "endBound" : BoundingType.BLIND,
                        "endDepth" : 3.1 * mm
                    });
            opDeleteBodies(context, id + ("nutSkDel" ~ i), { "entities" : qCreatedBy(id + ("nutSk" ~ i), EntityType.BODY) });
            cutTools = append(cutTools, qCreatedBy(id + ("nutPocket" ~ i), EntityType.BODY));
        }
        // Nov 21 v4: the open belly exit is now 6 SLOTS with 2.4 mm bars running front to back (bars under the battery floor ribs at
        // x -12 / 0 / 12, so the ribs still reach the belly). 708 mm2 open (the 2 nose inlets are 157 mm2). Each slot's rear end
        // is a 45-degree point: it's the ceiling when the piece prints standing on its front face.
        {
            const xs = [[-18, -13.2], [-10.8, -7.2], [-4.8, -1.2], [1.2, 4.8], [7.2, 10.8], [13.2, 18]];
            for (var i = 0; i < size(xs); i += 1)
            {
                cutTools = append(cutTools, makeBox(context, id + ("coolSlot" ~ i), xs[i][0], xs[i][1], 150, 180, -90, -40, L));
                cutTools = append(cutTools, triPrismZ(context, id + ("coolTooth" ~ i), vector(xs[i][0], 180 - L), vector(xs[i][1], 180 - L),
                            vector((xs[i][0] + xs[i][1]) / 2, 180 + (xs[i][1] - xs[i][0]) / 2 - L), -90, -40));
            }
        }

        // Nov 21 v5: head reliefs over the right wing's front key screws: those two #4 heads (x +/-60.5, station 390) sit under the
        // body, 2 mm proud of the wing top (z -29.4). 7.2 mm wide, 3 mm deep, so the wing still sits flat with the screws in.
        for (var i = 0; i < 2; i += 1)
        {
            fCylinder(context, id + ("keyHeadRelief" ~ i), { "bottomCenter" : vector(i == 0 ? 60.5 : -60.5, 390 - L, -29.7) * mm, "topCenter" : vector(i == 0 ? 60.5 : -60.5, 390 - L, -26.4) * mm, "radius" : 3.6 * mm });
            cutTools = append(cutTools, qCreatedBy(id + ("keyHeadRelief" ~ i), EntityType.BODY));
        }
        // Wing: 4 x M4 holes up through the pads and the shelf, 5.6 mm for M4x8.1 brass heat-set inserts (6.3 mm OD knurl)
        for (var i = 0; i < 4; i += 1)
        {
            fCylinder(context, id + ("wingHole" ~ i), {
                        "bottomCenter" : vector(padPos[i][0], padPos[i][1] - L, -100) * mm,
                        "topCenter" : vector(padPos[i][0], padPos[i][1] - L, -15) * mm,
                        "radius" : (definition.insertOD / mm - 0.7) / 2 * mm
                    });
            cutTools = append(cutTools, qCreatedBy(id + ("wingHole" ~ i), EntityType.BODY));
        }
        // Wing pocket: the root airfoil offset outward 0.3 mm, lofted across the fuselage width + 1.5 mm each side,
        // cuts the belly skin, the side skins and the joint ring at station 386 so the wing drops in from below
        const wout = offsetLoop(wpts, -0.3);
        var witems = [];
        var wsk = [];
        for (var q in wout)
        {
            wsk = append(wsk, toSketch(wsec, q));
        }
        witems = [{ "kind" : "spline", "pts" : wsk }, { "kind" : "line", "pts" : [wsk[size(wsk) - 1], wsk[0]] }];
        var wprof = [];
        for (var i = 0; i < 2; i += 1)
        {
            const xs = (i == 0 ? -1 : 1) * 66.5;
            const sk = newSketchOnPlane(context, id + ("wingPocketSk" ~ i), {
                    "sketchPlane" : plane(vector(xs, 0, 0) * mm, vector(1, 0, 0), vector(0, 1, 0))
                });
            var k = 0;
            for (var it in witems)
            {
                var pts = [];
                for (var q in it.pts)
                {
                    pts = append(pts, vector(q[0], q[1]) * mm);
                }
                if (it.kind == "spline")
                    skFitSpline(sk, "e" ~ k, { "points" : pts });
                else
                    skLineSegment(sk, "e" ~ k, { "start" : pts[0], "end" : pts[1] });
                k += 1;
            }
            skSolve(sk);
            wprof = append(wprof, qSketchRegion(id + ("wingPocketSk" ~ i)));
        }
        opLoft(context, id + "wingPocket", { "profileSubqueries" : wprof, "bodyType" : ToolBodyType.SOLID });
        opDeleteBodies(context, id + "wingPocketSkDel", {
                    "entities" : qUnion([qCreatedBy(id + "wingPocketSk0", EntityType.BODY), qCreatedBy(id + "wingPocketSk1", EntityType.BODY)])
                });
        cutTools = append(cutTools, qCreatedBy(id + "wingPocket", EntityType.BODY));
        // Belly opening: the wing centre section has a flat bottom on the belly plane from 4% to 98% chord, so the
        // belly skin (and the bottom of the joint ring at 386) is removed over that footprint (+0.3 mm clearance)
        const uA = toSketch(wsec, vector(0.04 * cW, 0))[0];
        const uB = toSketch(wsec, vector(0.98 * cW, 0))[0];
        cutTools = append(cutTools, makeBox(context, id + "bellyOpening", -66.5, 66.5, uA - 0.3 + L, uB + 0.3 + L, -70, -50, L));

        // Battery strap: long slots x 10..32 from station 110 to 165, so the strap and the battery (72 long, tray 40..190) can sit
        // anywhere with the battery centre between stations 110 and 154 (+/-22 mm trim). ESC strap slots 3 x 22 at station 255.
        cutTools = append(cutTools, makeBox(context, id + "strapL0", -32, -10, 110, 165, battZ - 5, battZ + 7, L));
        cutTools = append(cutTools, makeBox(context, id + "strapR0", 10, 32, 110, 165, battZ - 5, battZ + 7, L));
        cutTools = append(cutTools, makeBox(context, id + "escStrapL", -32, -10, 253.5, 256.5, battZ - 5, battZ + 7, L));
        cutTools = append(cutTools, makeBox(context, id + "escStrapR", 10, 32, 253.5, 256.5, battZ - 5, battZ + 7, L));
        // belly air exit behind the ESC (stations 272..290) with 45-degree teeth on its tail-end edge, like the nose exit
        // Nov 21 v4: 5 slots with 2.4 mm bars instead of one open hole (367 mm2 open), pointed 45-degree rear ends
        {
            const xs = [[-15, -10.2], [-7.8, -4.2], [-1.8, 1.8], [4.2, 7.8], [10.2, 15]];
            for (var i = 0; i < size(xs); i += 1)
            {
                cutTools = append(cutTools, makeBox(context, id + ("escSlot" ~ i), xs[i][0], xs[i][1], 272, 290, -90, -40, L));
                cutTools = append(cutTools, triPrismZ(context, id + ("escTooth" ~ i), vector(xs[i][0], 290 - L), vector(xs[i][1], 290 - L),
                            vector((xs[i][0] + xs[i][1]) / 2, 290 + (xs[i][1] - xs[i][0]) / 2 - L), -90, -40));
            }
        }
        cutTools = append(cutTools, makeBox(context, id + "battAir", -15, 15, 177, 188, battZ - 5, battZ + 7, L));
        // Aileron servo wire slots through the shelf. Nov 21: moved to 35% of the wing chord, over the wing centre's wire chambers
        // (the wing's wire tunnel moved there), and plug-size: 14 x 11 mm at x 43..57
        for (var i = 0; i < 2; i += 1)
        {
            const sg = i == 0 ? -1 : 1;
            const yw = wLEst + 0.35 * cW;
            cutTools = append(cutTools, makeBox(context, id + ("shelfWire" ~ i), sg * 43, sg * 57, yw - 5.5, yw + 5.5, shelfZ - 3, shelfZ + 5, L));
        }
        // Nov 22 v7: the mission pod's wire passage: 8 mm hole through the wing shelf at x 0, station wingLE + 13.5 (over the wing centre's
        // passage at y -129), with a 45-degree gable on its aft side (the top when the Cockpit piece prints standing on its front face)
        {
            const yp = wLEst + 14.1; // station 354.1 = y -128.4
            for (var wx in [-1.5, 1.5])
            {
                fCylinder(context, id + ("podWireHole" ~ (wx > 0 ? "A" : "B")), { "bottomCenter" : vector(wx, yp - L, shelfZ - 3) * mm, "topCenter" : vector(wx, yp - L, shelfZ + 5) * mm, "radius" : 3.5 * mm });
                cutTools = append(cutTools, qCreatedBy(id + ("podWireHole" ~ (wx > 0 ? "A" : "B")), EntityType.BODY));
            }
            cutTools = append(cutTools, makeBox(context, id + "podWireHoleM", -1.5, 1.5, yp - 3.5 - L, yp + 3.5 - L, shelfZ - 3, shelfZ + 5, L * 0));
            cutTools = append(cutTools, triPrismZ(context, id + "podWireGable", vector(-2.47, yp + 2.47 - L), vector(2.47, yp + 2.47 - L), vector(0, yp + 4.95 - L), shelfZ - 3, shelfZ + 5));
        }
        // SG90 servo openings in the tray (23.2 x 12.6 body, long axis fore-aft) + 2 mm tab screw holes 28 mm apart
        for (var i = 0; i < 2; i += 1)
        {
            const sx = i == 0 ? -14 : 14;
            cutTools = append(cutTools, makeBox(context, id + ("servoCut" ~ i), sx - 6.3, sx + 6.3, 338.4, 361.6, shelfZ - 1, shelfZ + 5, L));
            for (var j = 0; j < 2; j += 1)
            {
                const sy = j == 0 ? 336 : 364;
                fCylinder(context, id + ("servoScrew" ~ i ~ "_" ~ j), {
                            "bottomCenter" : vector(sx, sy - L, shelfZ - 1) * mm,
                            "topCenter" : vector(sx, sy - L, shelfZ + 5) * mm,
                            "radius" : 1.0 * mm
                        });
                cutTools = append(cutTools, qCreatedBy(id + ("servoScrew" ~ i ~ "_" ~ j), EntityType.BODY));
            }
        }

        // Lightening holes: wing shelf between the pads, servo openings and wire holes; nose tray centre strip between the strap slots.
        // Rectangular holes with 6 mm 45-degree teeth on their tail-end edge (the top edge when the piece prints standing on its front face)
        // Nov 21: NO lightening holes any more (the user: the floor must hold the battery). The shelf and the battery floor are solid.
        const lightHoles = [];
        for (var i = 0; i < size(lightHoles); i += 1)
        {
            const hL = lightHoles[i];
            cutTools = append(cutTools, makeBox(context, id + ("lightHole" ~ i), hL[0], hL[1], hL[2], hL[3], hL[4] - 1, hL[4] + 3, L));
            const nT = round((hL[1] - hL[0]) / 6);
            const tw = (hL[1] - hL[0]) / nT;
            for (var j = 0; j < nT; j += 1)
            {
                const xa = hL[0] + tw * j;
                cutTools = append(cutTools, triPrismZ(context, id + ("lightTooth" ~ i ~ "_" ~ j), vector(xa, hL[3] - L), vector(xa + tw, hL[3] - L), vector(xa + tw / 2, hL[3] + tw / 2 - L), hL[4] - 1, hL[4] + 3));
            }
        }

        // Nose gear wire hole: Nov 21 2.6 mm (prints ~2.3) for the 2.1 mm wire, blind: from the chin bottom up to z -18 (30 mm deep)
        fCylinder(context, id + "noseGearHole", {
                    "bottomCenter" : vector(0, 25 - L, -60) * mm,
                    "topCenter" : vector(0, 25 - L, -18) * mm,
                    "radius" : 1.7 * mm // Nov 23 late: 3.4 mm for the real ~3 mm (likely 1/8") gear wire, from the fit test
                });
        cutTools = append(cutTools, qCreatedBy(id + "noseGearHole", EntityType.BODY));
        // clamp screw: #4 pilot (2.6) from the right side, 2 mm behind the wire so its thread bites the wire; blind, stops 3 mm past it
        fCylinder(context, id + "noseClampPilot", { "bottomCenter" : vector(12, 27.5 - L, -42) * mm, "topCenter" : vector(-3, 27.5 - L, -42) * mm, "radius" : 1.3 * mm }); // Nov 23 late: 2.5 mm off the wire (was 2.0) for the ~3 mm wire
        cutTools = append(cutTools, qCreatedBy(id + "noseClampPilot", EntityType.BODY));

        // Horizontal stabilizer slot through the tail cone, mid-height like the Corvalis. Nov 8 fix: shaped to the stab centre's
        // outline instead of a 7.4 mm rectangle (which left up to 3 mm gaps behind the thickest point). [station, half height]
        // pairs = the stab centre's half thickness (envelope over its whole swept width, so it still slides in sideways)
        // + 0.25 mm clearance; centred on Z 21.5. It narrows to the trailing edge, so it prints without a gable.
        const stabHalf = [[819.7, 0], [820.05, 0.45], [820.3, 0.72], [820.6, 0.9], [821, 1.07], [821.5, 1.24], [822, 1.38], [823, 1.62], [824, 1.81], [825, 1.98], [826, 2.12], [827, 2.25], [828, 2.36], [829, 2.47], [830, 2.57], [832, 2.73], [834, 2.88], [836, 3.01], [838, 3.12], [840, 3.21], [842, 3.28], [844, 3.36], [846, 3.42], [848, 3.46], [850, 3.5], [852, 3.53], [854, 3.55], [856, 3.57], [858, 3.59], [860, 3.59], [862, 3.58], [864, 3.58], [866, 3.58], [868, 3.58], [870, 3.57], [872, 3.57], [874, 3.55], [876, 3.53], [878, 3.5], [880, 3.47], [882, 3.44], [884, 3.4], [886, 3.35], [888, 3.31], [890, 3.26], [892, 3.2], [894, 3.15], [896, 3.09], [898, 3.03], [900, 2.96], [902, 2.9], [904, 2.83], [906, 2.75], [908, 2.68], [910, 2.6], [912, 2.52], [914, 2.44], [916, 2.36], [918, 2.27], [920, 2.18], [922, 2.09], [924, 2], [926, 1.91], [928, 1.81], [930, 1.71], [932, 1.61], [934, 1.51], [936, 1.41], [938, 1.3], [940, 1.19], [942, 1.08], [944, 0.97], [946, 0.85], [949.95, 0.62], [950.4, 0.62]];
        var stabPts = [];
        for (var sp in stabHalf)
            stabPts = append(stabPts, vector(sp[0] - L, 21.5 + sp[1]));
        for (var si = size(stabHalf) - 1; si > 0; si -= 1)
            stabPts = append(stabPts, vector(stabHalf[si][0] - L, 21.5 - stabHalf[si][1]));
        cutTools = append(cutTools, polyPrismX(context, id + "stabSlot", stabPts, -100, 100));
        // Vertical fin slot (5.2 mm wide) in the top of the tail cone
        cutTools = append(cutTools, makeBox(context, id + "finSlot", -2.8, 2.8, 840, 958, 25, 150, L)); // 5.6 mm for the 5 mm tang
        cutTools = append(cutTools, triPrismZ(context, id + "finGable", vector(-2.8, 958 - L), vector(2.8, 958 - L), vector(0, 960.8 - L), 25, 150));
        // Short pushrod exits: elevator rod leaves the right side below the stab, rudder rod the upper left below the fin
        cutTools = append(cutTools, makeBox(context, id + "elevRodExit", 0, 60, 882, 896, 8, 13, L));
        cutTools = append(cutTools, triPrismX(context, id + "elevRodGable", vector(896 - L, 8), vector(896 - L, 13), vector(898.5 - L, 10.5), 0, 60));
        cutTools = append(cutTools, makeBox(context, id + "rudRodExit", -60, 0, 904, 918, 36, 41, L));
        cutTools = append(cutTools, triPrismX(context, id + "rudRodGable2", vector(918 - L, 36), vector(918 - L, 41), vector(920.5 - L, 38.5), -60, 0));
        // Pushrod exits (servos sit in the tray at station ~350: right bay = elevator, left bay = rudder).
        // Elevator rod jogs out through the right side wall of the tail cone, under the stab slot, to the horn under the right elevator.
        // Nov 11: shortened (was stations 830..900, Z 3..16): it cut away the whole right wall under the stab and left only a
        // 2 mm strip for the stab to sit on. Now 868..900, Z 4..14.5, so a 3.5 mm doubled strip runs under the stab slot.
        cutTools = append(cutTools, makeBox(context, id + "elvRodSlot", 18, 46, 868, 900, 4, 14.5, L));
        cutTools = append(cutTools, triPrismX(context, id + "elvRodGable", vector(900 - L, 4), vector(900 - L, 14.5), vector(905.25 - L, 9.25), 18, 46));
        // Rudder rod leaves through the top skin just ahead of the stab (the stab centre fills the tail cone slot) and runs up beside the fin to the rudder tab.
        cutTools = append(cutTools, makeBox(context, id + "rudRodSlot", 4, 16, 785, 840, 30, 150, L));
        cutTools = append(cutTools, triPrismZ(context, id + "rudRodGable", vector(4, 840 - L), vector(16, 840 - L), vector(10, 846 - L), 30, 150));

        // Thicker walls round the stab and fin slots (Nov 8): the two side walls above the stab slot were loose single-skin
        // strips until the stab and fin were glued in. The skin is doubled inward to 1.6 mm in a band 3 mm above and below the
        // stab slot and 4 mm either side of the fin slot (about 4 g); the slot cuts below go through it.
        const S16 = shellCopy(context, id + "S16", regS, 1.6, solidQ);
        const dblBoxes = [makeBox(context, id + "dblStabBox", -40, 40, 815, 955, 14.5, 28.5, L),
                makeBox(context, id + "dblFinBox", -7, 7, 835, 963, 24, 100, L)];
        var dblQ = [];
        for (var k = 0; k < size(dblBoxes); k += 1)
        {
            dblQ = append(dblQ, insidePiece(context, id + ("dbl" ~ k), S16, dblBoxes[k], solidQ));
        }
        opDeleteBodies(context, id + "delS16", { "entities" : qUnion([S16, regS]) });
        opBoolean(context, id + "dblUnion", { "tools" : qUnion(append(dblQ, mainQ)), "operationType" : BooleanOperationType.UNION });

        for (var ei = 0; ei < size(eyelets); ei += 1)
        {
            fCylinder(context, id + ("eyelet" ~ ei), { "bottomCenter" : eyelets[ei][0] * mm, "topCenter" : eyelets[ei][1] * mm, "radius" : 1.4 * mm });
            cutTools = append(cutTools, qCreatedBy(id + ("eyelet" ~ ei), EntityType.BODY));
        }
        opBoolean(context, id + "cuts", {
                    "tools" : qUnion(cutTools),
                    "targets" : mainQ,
                    "operationType" : BooleanOperationType.SUBTRACTION
                });

        if (definition.debugStage == 6)
            return;
        // ================= Hatches: canopy (cockpit, 296..376) and battery (nose top, 52..182), flush with ledges, tongues, magnets =================
        // Nov 20: BIGGER hatches that flip open sideways like a hood: hinged on the LEFT edge, which sits up on the roof (x = -28 / -20)
        // so the hinge side doesn't wrap down the side (a wrapped side swung into its own ledge in the swing test); they wrap down the right side. (printed knuckles + a 1.75 mm filament pin),
        // 2 magnets on the right edge. Canopy 205..376 x +/-52 (was 296..376 x +/-45); battery 45..182 x +/-34 (was 52..182 x +/-26).
        // Magnet boss heights are found from the surface (-1000 = auto).
        // Nov 21: FULL-WIDTH hatches (everything above the cut line), hinge low on the LEFT side wall, magnets low on the right wall.
        // Canopy cut at z 30, battery at z 22: just above the side joint screws (386 at z 22, 193 at z 15) so their blocks stay on the body.
        const canopyQ = hatchSystem(context, id + "canopy", mainQ, solidQ, regC, 80, 80, 205, 376, 30, sectionAt(st, 336)[1], 18,
            [-1000, 0, 30], [-1000, 0, 30], 15, L, true, "Canopy hatch", definition.debugStage, true);
        if (definition.debugStage == 8)
            return;
        const battHatchQ = hatchSystem(context, id + "batt", mainQ, solidQ, regB, 80, 80, 45, 182, 22, sectionAt(st, 117)[1], 14,
            [-1000, 0, 22], [-1000, 0, 22], 8, L, false, "Battery hatch", definition.debugStage - 10, true);
        const hatchQ = qUnion([canopyQ, battHatchQ]);

        // ================= Split into print sections =================
        const bodiesQ = qSubtraction(solidQ, hatchQ);
        if (definition.split)
        {
            var planes = [];
            for (var k = 0; k < size(joints); k += 1)
            {
                const pid = id + ("cutPlane" ~ k);
                opPlane(context, pid, { "plane" : plane(vector(0, joints[k] - L, 0) * mm, vector(0, 1, 0)) });
                planes = append(planes, qCreatedBy(pid, EntityType.BODY));
                opSplitPart(context, id + ("split" ~ k), {
                            "targets" : bodiesQ,
                            "tool" : qCreatedBy(pid, EntityType.FACE)
                        });
            }
            opDeleteBodies(context, id + "deletePlanes", { "entities" : qUnion(planes) });
        }

        // Nov 11: drop dust-sized slivers (the 772 screw holes graze the ring's inner edge and can leave a ~0.01 cm3 speck)
        var nSliver = 0;
        for (var q in evaluateQuery(context, bodiesQ))
        {
            if (evVolume(context, { "entities" : q }) < 100 * millimeter ^ 3)
            {
                opDeleteBodies(context, id + ("sliver" ~ nSliver), { "entities" : q });
                nSliver += 1;
            }
        }
        // ================= Name the pieces nose -> tail =================
        var items = [];
        for (var q in evaluateQuery(context, bodiesQ))
        {
            const bb = evBox3d(context, { "topology" : q, "tight" : false });
            items = append(items, { "q" : q, "y" : bb.minCorner[1] });
        }
        items = sort(items, function(x, y)
            {
                return (x.y - y.y) / meter;
            });
        const names = ["Fuselage 1 - Nose", "Fuselage 2 - Cockpit", "Fuselage 3 - Cabin", "Fuselage 4 - Tail cone", "Fuselage 5 - Tail"];
        for (var n = 0; n < size(items); n += 1)
        {
            var nm = "Fuselage";
            if (definition.split)
            {
                nm = n < size(names) ? names[n] : ("Fuselage piece " ~ (n + 1));
            }
            setProperty(context, { "entities" : items[n].q, "propertyType" : PropertyType.NAME, "value" : nm });
        }
    });

// Cowl cooling inlets through the firewall (x, z in mm): shared by the fuselage and the motor guard flange
const INLETS = [[-9.5, -23.5], [9.5, -23.5]];
const INLET_R = 5;
const WIRE_SLOT = [-6.5, 6.5, -19, -11.6]; // Nov 20: 13 x 7.4 mm (was 10 x 6: the motor wires + bullets didn't fit); clears the lower motor screw slot and the inlets

// Round profile sketch at station s (circle of radius r about the thrust line)
function circleSketch(context is Context, id is Id, s, L, r) returns Query
{
    const sk = newSketchOnPlane(context, id, {
            "sketchPlane" : plane(vector(0, s - L, 0) * millimeter, vector(0, -1, 0), vector(1, 0, 0))
        });
    skCircle(sk, "c", { "center" : vector(0, 0) * millimeter, "radius" : r * millimeter });
    skSolve(sk);
    return qSketchRegion(id);
}

annotation { "Feature Type Name" : "Motor guard" }
export const motorGuard = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Motor can diameter (UNCONFIRMED, measure the Radial 2218)" }
        isLength(definition.motorDia, { (millimeter) : [15, 28, 50] } as LengthBoundSpec);

        annotation { "Name" : "Motor length, firewall face to prop back plate (UNCONFIRMED)" }
        isLength(definition.motorLen, { (millimeter) : [20, 38, 80] } as LengthBoundSpec);

        annotation { "Name" : "Motor screw spacing A (UNCONFIRMED)" }
        isLength(definition.holeA, { (millimeter) : [5.0, 19.0, 40.0] } as LengthBoundSpec);

        annotation { "Name" : "Motor screw spacing B (UNCONFIRMED)" }
        isLength(definition.holeB, { (millimeter) : [5.0, 16.0, 40.0] } as LengthBoundSpec);

        annotation { "Name" : "Wall thickness" }
        isLength(definition.wall, { (millimeter) : [0.8, 1.6, 4.0] } as LengthBoundSpec);

        annotation { "Name" : "Belly corner radius (same as the fuselage)" }
        isLength(definition.edgeRadius, { (millimeter) : [3.0, 12.0, 20.0] } as LengthBoundSpec);
    }
    {
        const mm = millimeter;
        const L = 482.5;
        const w = definition.wall / mm;
        const Lg = definition.motorLen / mm - 5; // guard length: ends 5 mm behind the prop back plate
        const rb = definition.motorDia / mm / 2 + 2; // bore radius: 2 mm clearance round the bell
        const rf = rb + w + 3; // front lip outer radius (1.6 wall + 3 mm bumper ring)
        const flange = 4;
        const lip = 3;
        const rcScale = definition.edgeRadius / mm / 12;
        // fuselage section rows 0 and 60 extrapolated forward: [zt, zb, w, shoulder, rc, n]
        const r0 = [34, -30, 30, 0.50, 10 * rcScale, 2.4];
        const r60 = [45, -41, 43, 0.46, 13 * rcScale, 2.4];
        const secAt = function(s, inset)
            {
                var p = [];
                for (var j = 0; j < 6; j += 1)
                    p = append(p, r0[j] + (r60[j] - r0[j]) * s / 60);
                const zt = p[0] - inset;
                const zb = p[1] + inset;
                const hw = p[2] - inset;
                const zm = zb + p[3] * (zt - zb);
                return halfSection(hw, zt, zb, zm, max(p[4] - inset / 2, 2), p[5]);
            };
        const sMid = -14; // the outline is still the extrapolated fuselage shape here, then it blends into the round lip
        const sLipBack = -(Lg - lip - 3); // round lip region starts here
        // ---- outer: fuselage outline at station 0 -> extrapolated outline -> round lip (slightly tapered to the front)
        // Nov 21 v5: STREAMLINED COWL (the user: "the nose guard looks horrible, make it like the TL-Ultralight"). The old guard
        // necked in behind a round bumper lip. Now the fuselage section blends smoothly into a circle round the motor: each section is
        // the extrapolated fuselage section moved toward the circle by u^2 (u = 0 at the firewall, 1 at 2 mm from the front), then a
        // 2 mm rounded lip. Every wall slopes 31 degrees or less, so it prints standing on its flange with no support.
        const sEnd = -(Lg - 2);
        const blendSec = function(s, wt) {
                var p = [];
                for (var j = 0; j < 6; j += 1)
                    p = append(p, r0[j] + (r60[j] - r0[j]) * s / 60);
                const zm0 = p[1] + p[3] * (p[0] - p[1]);
                return halfSection(p[2] + (rf - p[2]) * wt, p[0] + (rf - p[0]) * wt, p[1] + (-rf - p[1]) * wt, zm0 + (0 - zm0) * wt,
                    max(p[4] + (rf - p[4]) * wt, 2), p[5] + (2 - p[5]) * wt);
            };
        const us = [0, 0.2, 0.4, 0.55, 0.7, 0.82, 0.92];
        var outer = [];
        var dels = [];
        for (var i = 0; i < size(us); i += 1)
        {
            outer = append(outer, sectionSketch(context, id + ("o" ~ i), sEnd * us[i], L, i == 0 ? secAt(0, 0) : blendSec(sEnd * us[i], us[i] ^ 2)));
            dels = append(dels, qCreatedBy(id + ("o" ~ i), EntityType.BODY));
        }
        outer = append(outer, circleSketch(context, id + "oC1", sEnd, L, rf));
        outer = append(outer, circleSketch(context, id + "oC2", -Lg, L, rf - 1.2));
        dels = concatenateArrays([dels, [qCreatedBy(id + "oC1", EntityType.BODY), qCreatedBy(id + "oC2", EntityType.BODY)]]);
        opLoft(context, id + "outer", { "profileSubqueries" : outer, "bodyType" : ToolBodyType.SOLID });
        opDeleteBodies(context, id + "delSk", { "entities" : qUnion(dels) });
        const solidQ = qBodyType(qCreatedBy(id, EntityType.BODY), BodyType.SOLID);
        const guardQ = qCreatedBy(id + "outer", EntityType.BODY);
        // solid flange (back 4 mm) and lip (front 3 mm) kept from the solid loft, then the loft is shelled to a uniform wall
        const flangeQ = insidePiece(context, id + "flange", guardQ, makeBox(context, id + "flangeBox", -100, 100, -flange, 1, -100, 100, L), solidQ);
        const lipQ = insidePiece(context, id + "lip", guardQ, makeBox(context, id + "lipBox", -100, 100, -Lg - 1, -(Lg - lip), -100, 100, L), solidQ);
        // Nov 21 v5: a 1.2 mm 45-degree FUNNEL from the cowl wall in to the front lip (the guard prints standing on its flange, lip up).
        // The old solid cone under the lip no longer reached the wider streamlined cowl and floated. Cut to the cowl's outer shape.
        const sLip = -(Lg - lip);
        const R0 = rb + 0.3;
        const fa = [circleSketch(context, id + "fa0", sLip + 0.01, L, R0 + 1.7), circleSketch(context, id + "fa1", sLip + 16, L, R0 + 1.7 + 15.99)];
        opLoft(context, id + "funA", { "profileSubqueries" : fa, "bodyType" : ToolBodyType.SOLID });
        const fb = [circleSketch(context, id + "fb0", sLip - 1, L, R0 - 1), circleSketch(context, id + "fb1", sLip + 17, L, R0 + 17)];
        opLoft(context, id + "funB", { "profileSubqueries" : fb, "bodyType" : ToolBodyType.SOLID });
        opDeleteBodies(context, id + "funSkDel", { "entities" : qUnion([qCreatedBy(id + "fa0", EntityType.BODY), qCreatedBy(id + "fa1", EntityType.BODY), qCreatedBy(id + "fb0", EntityType.BODY), qCreatedBy(id + "fb1", EntityType.BODY)]) });
        opBoolean(context, id + "funCut", { "tools" : qCreatedBy(id + "funB", EntityType.BODY), "targets" : qCreatedBy(id + "funA", EntityType.BODY), "operationType" : BooleanOperationType.SUBTRACTION });
        const funnelQ = insidePiece(context, id + "funnel", guardQ, qCreatedBy(id + "funA", EntityType.BODY), solidQ);
        opShell(context, id + "shell", {
                    "entities" : qUnion([qContainsPoint(qOwnedByBody(guardQ, EntityType.FACE), vector(0, -L, 20) * mm),
                            qContainsPoint(qOwnedByBody(guardQ, EntityType.FACE), vector(0, -L - Lg, rb + 1) * mm)]),
                    "thickness" : -definition.wall
                });
        // 45-degree cone ring behind the lip: the cavity roof closes down to the bore without a flat overhang when printing
        opBoolean(context, id + "join", {
                    "tools" : qUnion([guardQ, flangeQ, lipQ, funnelQ]),
                    "operationType" : BooleanOperationType.UNION
                });
        var cuts = [];
        // bore through everything (lip and flange)
        fCylinder(context, id + "bore", {
                    "bottomCenter" : vector(0, -Lg - 5 - L, 0) * mm,
                    "topCenter" : vector(0, 5 - L, 0) * mm,
                    "radius" : rb * mm
                });
        cuts = append(cuts, qCreatedBy(id + "bore", EntityType.BODY));
        // 4 x M3 (3.2 mm) mounting holes at 45/135/225/315 degrees on radius can/2 + 8 (clear of the A/B motor screw cross)
        const gR = definition.motorDia / mm / 2 + 12; // Nov 21: 4 mm further out (the motor wires come out right where the holes were)
        for (var i = 0; i < 4; i += 1)
        {
            const ang = (45 + 90 * i) * degree;
            fCylinder(context, id + ("hole" ~ i), {
                        "bottomCenter" : vector(gR * cos(ang), -5 - L, gR * sin(ang)) * mm,
                        "topCenter" : vector(gR * cos(ang), 5 - L, gR * sin(ang)) * mm,
                        "radius" : 1.8 * mm // Nov 23: 3.6 clearance for M3
                    });
            cuts = append(cuts, qCreatedBy(id + ("hole" ~ i), EntityType.BODY));
        }
        // same cooling inlets and motor wire slot as the firewall, through the flange
        for (var i = 0; i < 2; i += 1)
        {
            fCylinder(context, id + ("inlet" ~ i), {
                        "bottomCenter" : vector(INLETS[i][0], -flange - 2 - L, INLETS[i][1]) * mm,
                        "topCenter" : vector(INLETS[i][0], 5 - L, INLETS[i][1]) * mm,
                        "radius" : INLET_R * mm
                    });
            cuts = append(cuts, qCreatedBy(id + ("inlet" ~ i), EntityType.BODY));
        }
        cuts = append(cuts, makeBox(context, id + "wire", WIRE_SLOT[0], WIRE_SLOT[1], -flange - 2, 5, WIRE_SLOT[2], WIRE_SLOT[3], L));
        // Nov 21: the solid back flange is opened to r 21 (was the 15.75 bore) so the motor wires can bend out of the motor base
        fCylinder(context, id + "wireRelief", { "bottomCenter" : vector(0, -flange - 1 - L, 0) * mm, "topCenter" : vector(0, 1 - L, 0) * mm, "radius" : (gR - 1.6 - 3.1) * mm });
        cuts = append(cuts, qCreatedBy(id + "wireRelief", EntityType.BODY));
        // 4 axial cooling slots (6 mm) at 12 / 3 / 6 / 9 o'clock, from 4 mm ahead of the flange to 4 mm behind the lip,
        // with a 45-degree point at the front end (the top while printing on the flange)
        const sA = -flange - 4;
        const sB = -(Lg - lip) + 4;
        cuts = append(cuts, makeBox(context, id + "slotTop", -3, 3, sB, sA, rb - 2, 60, L));
        cuts = append(cuts, triPrismZ(context, id + "slotTopTip", vector(-3, sB - L), vector(3, sB - L), vector(0, sB - 3 - L), rb - 2, 60));
        cuts = append(cuts, makeBox(context, id + "slotBot", -3, 3, sB, sA, -60, -rb + 2, L));
        cuts = append(cuts, triPrismZ(context, id + "slotBotTip", vector(-3, sB - L), vector(3, sB - L), vector(0, sB - 3 - L), -60, -rb + 2));
        cuts = append(cuts, makeBox(context, id + "slotR", rb - 2, 60, sB, sA, -3, 3, L));
        cuts = append(cuts, triPrismX(context, id + "slotRTip", vector(sB - L, -3), vector(sB - L, 3), vector(sB - 3 - L, 0), rb - 2, 60));
        cuts = append(cuts, makeBox(context, id + "slotL", -60, -rb + 2, sB, sA, -3, 3, L));
        cuts = append(cuts, triPrismX(context, id + "slotLTip", vector(sB - L, -3), vector(sB - L, 3), vector(sB - 3 - L, 0), -60, -rb + 2));
        opBoolean(context, id + "cut", {
                    "tools" : qUnion(cuts),
                    "targets" : guardQ,
                    "operationType" : BooleanOperationType.SUBTRACTION
                });
        setProperty(context, { "entities" : guardQ, "propertyType" : PropertyType.NAME, "value" : "Motor guard" });
    });


// ================= Electronics mockup (Nov 13, linkages added Nov 14) =================
// Simple coloured stand-in blocks that show WHERE each electronics part and pushrod goes. NOT printed parts:
// suppress this feature (or skip the "MOCKUP" parts) when exporting STLs. All positions are in the shared plane axes
// (Y aft, Z up, X right, station s = Y + 482.5), taken from the trays, horn holes and exit slots in the real parts.
function mockPart(context is Context, q is Query, name is string, c is Color)
{
    setProperty(context, { "entities" : q, "propertyType" : PropertyType.NAME, "value" : "MOCKUP " ~ name });
    setProperty(context, { "entities" : q, "propertyType" : PropertyType.APPEARANCE, "value" : c });
}

// one straight rod piece between two points (x, s, z), radius r
function mockRod(context is Context, id is Id, a is array, b is array, r is number, name is string, c is Color)
{
    const L = 482.5;
    fCylinder(context, id, { "bottomCenter" : vector(a[0], a[1] - L, a[2]) * millimeter, "topCenter" : vector(b[0], b[1] - L, b[2]) * millimeter, "radius" : r * millimeter });
    mockPart(context, qCreatedBy(id, EntityType.BODY), name, c);
}

// a point dist mm from a toward b
function mockAlong(a is array, b is array, dist is number) returns array
{
    const d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    const n = sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    return [a[0] + d[0] * dist / n, a[1] + d[1] * dist / n, a[2] + d[2] * dist / n];
}

annotation { "Feature Type Name" : "Electronics mockup" }
export const electronicsMockup = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Battery centre station (slide range 110 to 154)" }
        isLength(definition.battC, { (millimeter) : [110, 132, 154] } as LengthBoundSpec);

        annotation { "Name" : "Motor length, firewall face to prop back plate (same as Motor guard)" }
        isLength(definition.motorLen, { (millimeter) : [20, 36, 80] } as LengthBoundSpec);

        annotation { "Name" : "Show body parts (motor, battery, ESC, receiver, tail servos, tail pushrods)", "Default" : true }
        definition.showBody is boolean;

        annotation { "Name" : "Show wing parts (aileron servos and pushrods)", "Default" : false }
        definition.showWing is boolean;
    }
    {
        const mm = millimeter;
        const L = 482.5;
        const red = color(0.85, 0.15, 0.15);
        const orange = color(1.0, 0.55, 0.0);
        const blue = color(0.15, 0.35, 0.9);
        const green = color(0.1, 0.65, 0.25);
        const grey = color(0.35, 0.35, 0.38);
        const yellow = color(0.95, 0.85, 0.1);
        const carbon = color(0.08, 0.08, 0.08);
        const steel = color(0.75, 0.75, 0.78);
        const brass = color(0.8, 0.6, 0.2);
        const white = color(0.95, 0.95, 0.95);

        if (definition.showBody)
        {
            const shelfTop = -26.5 + 1.2;
            const trayTop = -30 + 1.2;
            const ml = definition.motorLen / mm;

            fCylinder(context, id + "motor", { "bottomCenter" : vector(0, -1 - L, 0) * mm, "topCenter" : vector(0, -1 - (ml - 6) - L, 0) * mm, "radius" : 14 * mm });
            mockPart(context, qCreatedBy(id + "motor", EntityType.BODY), "Motor", grey);
            fCylinder(context, id + "shaft", { "bottomCenter" : vector(0, -1 - (ml - 6) - L, 0) * mm, "topCenter" : vector(0, -1 - ml - 14 - L, 0) * mm, "radius" : 2.5 * mm });
            mockPart(context, qCreatedBy(id + "shaft", EntityType.BODY), "Motor shaft", grey);

            const bc = definition.battC / mm;
            mockPart(context, makeBox(context, id + "battery", -17.5, 17.5, bc - 36, bc + 36, trayTop, trayTop + 25, L), "Battery 3S 1300", red);

            mockPart(context, makeBox(context, id + "esc", -12.5, 12.5, 233, 278, trayTop, trayTop + 10, L), "ESC (speed controller)", orange);

            const tabZ = shelfTop + 11;
            const topZ = tabZ - 15.9 + 22.7;
            for (var i = 0; i < 2; i += 1)
            {
                const sx = i == 0 ? -14 : 14;
                const nm = i == 0 ? "Rudder servo (left)" : "Elevator servo (right)";
                const sid = id + ("servo" ~ i);
                mockPart(context, makeBox(context, sid + "body", sx - 6.1, sx + 6.1, 338.6, 361.4, tabZ - 15.9, topZ, L), nm, blue);
                mockPart(context, makeBox(context, sid + "tabs", sx - 6.1, sx + 6.1, 334, 366, tabZ, tabZ + 2.5, L), nm ~ " tabs", blue);
                for (var j = 0; j < 2; j += 1)
                    mockPart(context, makeBox(context, sid + ("spacer" ~ j), sx - 5, sx + 5, j == 0 ? 334 : 361.4, j == 0 ? 338.6 : 366, shelfTop, tabZ, L), "Servo spacer 11 mm", yellow);
            }

            const armZ0 = topZ + 4;
            const tips = [[2, 343], [26, 357]]; // rudder arm 16 mm toward the centre (clears the top screw boss at 772), elevator arm 12 mm out
            const hubs = [[-14, 343], [14, 357]];
            for (var i = 0; i < 2; i += 1)
            {
                const aid = id + ("arm" ~ i);
                mockPart(context, makeBox(context, aid, min(hubs[i][0], tips[i][0]) - 2.5, max(hubs[i][0], tips[i][0]) + 2.5, hubs[i][1] - 2.5, hubs[i][1] + 2.5, armZ0, armZ0 + 2, L), i == 0 ? "Rudder servo arm" : "Elevator servo arm", white);
                fCylinder(context, aid + "hub", { "bottomCenter" : vector(hubs[i][0], hubs[i][1] - L, topZ) * mm, "topCenter" : vector(hubs[i][0], hubs[i][1] - L, armZ0 + 2) * mm, "radius" : 3 * mm });
                mockPart(context, qCreatedBy(aid + "hub", EntityType.BODY), "Servo output", white);
                fCylinder(context, aid + "stop", { "bottomCenter" : vector(tips[i][0], tips[i][1] - L, armZ0 - 2) * mm, "topCenter" : vector(tips[i][0], tips[i][1] - L, armZ0 + 5) * mm, "radius" : 1.6 * mm });
                mockPart(context, qCreatedBy(aid + "stop", EntityType.BODY), "Pushrod stopper (EZ connector)", brass);
            }
            const rodZ = armZ0 + 3.5;

            const rS = [2, 343, rodZ];
            const rA = [9.5, 936.8, 62]; // rod arrives under the rudder tab, Z-bend goes UP through its hole (keeps the rod low past the 772 joint)
            const rS1 = mockAlong(rS, rA, 40);
            const rH1 = mockAlong(rA, rS, 60);
            mockRod(context, id + "rud0", rS, rS1, 0.6, "Rudder pushrod steel end (servo)", steel);
            mockRod(context, id + "rud1", rS1, rH1, 1.0, "Rudder pushrod 2 mm carbon", carbon);
            mockRod(context, id + "rud2", rH1, rA, 0.6, "Rudder pushrod Z-wire (horn)", steel);
            mockRod(context, id + "rud3", rA, [9.5, 936.8, 70], 0.6, "Rudder Z-bend", steel);
            mockRod(context, id + "rud4", [9.5, 936.8, 70], [9.5, 940.8, 70], 0.6, "Rudder Z-bend", steel);

            const eS = [26, 357, rodZ];
            const eB = [13, 855, 9]; // bend point: the rod then crosses the side wall inside the slot (868..900)
            const eA = [43, 928.8, 12.7]; // Nov 21: follows the elevator horn, moved 6 mm outboard
            const eS1 = mockAlong(eS, eB, 40);
            const eB0 = mockAlong(eB, eS, 15);
            mockRod(context, id + "elv0", eS, eS1, 0.6, "Elevator pushrod steel end (servo)", steel);
            mockRod(context, id + "elv1", eS1, eB0, 1.0, "Elevator pushrod 2 mm carbon", carbon);
            mockRod(context, id + "elv2", eB0, eB, 0.6, "Elevator pushrod Z-wire (bent)", steel);
            mockRod(context, id + "elv3", eB, eA, 0.6, "Elevator pushrod Z-wire (bent)", steel);
            mockRod(context, id + "elv4", eA, [51, 928.8, 12.7], 0.6, "Elevator Z-bend", steel);
            mockRod(context, id + "elv5", [51, 928.8, 12.7], [51, 932.8, 12.7], 0.6, "Elevator Z-bend", steel);

            mockPart(context, makeBox(context, id + "rx", -11, 11, 284, 326, shelfTop, shelfTop + 13, L), "Receiver", green);
        }

        if (definition.showWing)
        {
            for (var k = 0; k < 2; k += 1)
            {
                const sg = k == 0 ? 1 : -1;
                const nm = k == 0 ? "Right" : "Left";
                const wid = id + ("ail" ~ k);
                const sx = 371.0 * sg; // Nov 23: servo moved with the 1360 span (servoX = ailX1 - 34)
                // Nov 21 v4: SG90 lying CHORDWISE in the new pocket, shifted 4 mm with the tube stagger (R forward, L back), tabs in the
                // cover recess (z -38.6..-36.1), 15.9 mm of case above them inside the wing, 4.3 mm below them under the cover hump,
                // output boss at the back end coming out of the cover's 13 mm hole
                const st0 = k == 0 ? 406.0 : 414.0;
                const zt = -33.63; // Nov 23: top of the new servo cover at x 371
                mockPart(context, makeBox(context, wid + "body", sx - 5.9, sx + 5.9, st0 - 11.25, st0 + 11.25, zt - 4.3, zt + 18.4, L), nm ~ " aileron servo", blue);
                mockPart(context, makeBox(context, wid + "tabs", sx - 5.9, sx + 5.9, st0 - 16.1, st0 + 16.1, zt, zt + 2.5, L), nm ~ " aileron servo tabs", blue);
                const hub = [sx, st0 + 5.8];
                const tip = [sx + 10 * sg, st0 + 5.8];
                fCylinder(context, wid + "hub", { "bottomCenter" : vector(hub[0], hub[1] - L, zt - 4.3) * mm, "topCenter" : vector(hub[0], hub[1] - L, zt - 10.3) * mm, "radius" : 3 * mm });
                mockPart(context, qCreatedBy(wid + "hub", EntityType.BODY), "Servo output", white);
                mockPart(context, makeBox(context, wid + "arm", min(hub[0], tip[0]) - 2.5, max(hub[0], tip[0]) + 2.5, hub[1] - 2.5, hub[1] + 2.5, zt - 10.3, zt - 8.3, L), nm ~ " aileron servo arm", white);
                fCylinder(context, wid + "stop", { "bottomCenter" : vector(tip[0], tip[1] - L, zt - 8.3) * mm, "topCenter" : vector(tip[0], tip[1] - L, zt - 15.3) * mm, "radius" : 1.6 * mm });
                mockPart(context, qCreatedBy(wid + "stop", EntityType.BODY), "Pushrod stopper (EZ connector)", brass);
                const aS = [tip[0], tip[1], zt - 13.8];
                const aA = [415.0 * sg, 479.7, -32.57]; // Nov 23: new horn at x 419 (ailX1 + 14)
                mockRod(context, wid + "rod", aS, aA, 0.6, nm ~ " aileron Z-wire", steel);
                mockRod(context, wid + "z1", aA, [423.0 * sg, 479.7, -32.57], 0.6, nm ~ " aileron Z-bend", steel);
                mockRod(context, wid + "z2", [423.0 * sg, 479.7, -32.57], [423.0 * sg, 483.7, -32.57], 0.6, nm ~ " aileron Z-bend", steel);
            }
        }
    });
