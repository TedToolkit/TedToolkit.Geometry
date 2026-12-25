// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-offset/src/offset/offset_faces.rs::{level, closes_at_level, edge_level_range}
// and offset_executive/step_gaps.rs::squeeze_edges_closed_at_points for circular notches.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryOffsetWallPastRimNotches(BrepFaceId selected, double distance, double tolerance,
        CancellationToken cancellationToken, SupportOffsetLineage? lineage)
    {
        // One full-height cylinder, a shallow overlapping circular pocket, and a plug of
        // the same radius with a common floor. Each exposed pocket wall ends at a triangular
        // ceiling. The two walls of the plug meet along an exposed meridian.
        if (_faces.Length != 10 || _edges.Length != 22 || _vertices.Length != 14 || _loops.Length != 10 ||
            GetFace(selected).SurfaceLabel is not CylinderFaceLabel wall || !(Tolerance > 0) ||
            _faces.Any(f => f.Loops.Length != 1 || f.MassAttribute is not null || f.ProceduralBlend is not null ||
                f.ProceduralSweep is not null || f.DraftedSurface is not null || f.ScrewSweepDefinition is not null ||
                f.NativeScrewProvenance is not null) ||
            _edges.Any(e => e.MassAttribute is not null || e.StartVertex is null || e.EndVertex is null) ||
            _vertices.Any(v => v.MassAttribute is not null))
            return null;

        var wallId = selected.Index;
        var disks = new List<int>();
        var floors = new List<int>();
        var ledges = new List<int>();
        var sockets = new List<int>();
        var plugs = new List<int>();
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            var size = GetLoop(face.Loops[0]).TrimCount;
            if (face.SurfaceLabel is CylinderFaceLabel c)
            {
                if (!(c.Radius > 0) || c.Frame.CheckAxes() != FrameAxisIssues.None ||
                    !face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(c.Frame, c.Radius)))
                    return null;
                if (i == wallId && size == 10)
                    continue;
                if (size == 4)
                    sockets.Add(i);
                else if (size == 5)
                    plugs.Add(i);
                else
                    return null;
            }
            else if (face.Plane is null)
                return null;
            else if (size == 1)
                disks.Add(i);
            else if (size == 6)
                floors.Add(i);
            else if (size == 3)
                ledges.Add(i);
            else
                return null;
        }
        if (disks.Count != 1 || floors.Count != 1 || sockets.Count != 2 || plugs.Count != 2 || ledges.Count != 3)
            return null;

        var disk = disks[0];
        var floor = floors[0];
        var shelf = ledges.FindAll(i => Adjacent(i, plugs[0]) && Adjacent(i, plugs[1]));
        if (shelf.Count != 1)
            return null;
        var shoulder = shelf[0];
        ledges.Remove(shoulder);
        var eps = Math.Min(tolerance, Tolerance) / 16;
        var axis = wall.Frame.ZAxis;
        if (!FacesRadially(selected, wall, outward: true))
            return null;
        var center = AtBase(wall);
        var plug = (CylinderFaceLabel)_faces[plugs[0]].SurfaceLabel!;
        var plugCenter = AtBase(plug);
        if (!Frame3d.TryCreateFromStep(center, axis, plugCenter.OffsetFrom(center), out var frame))
            return null;

        var radius = wall.Radius;
        var small = plug.Radius;
        var moved = radius + distance;
        var d = frame.ToLocal(plugCenter).X;
        var p = frame.ToLocal(AtBase((CylinderFaceLabel)_faces[sockets[0]].SurfaceLabel!)).X;
        var height = frame.ToLocal(_faces[disk].Plane!.Origin).Z;
        var depth = frame.ToLocal(_faces[shoulder].Plane!.Origin).Z;
        // first_closing compares against the local vertex zones as well as the
        // model tolerance. Bound them all here, including the two corner rulings.
        var clearance = Math.Max(Math.Max(Tolerance, tolerance), _vertices.Max(v => v.Tolerance));
        if (!(height > depth + clearance && depth > clearance && small > clearance &&
              d > small + clearance && p > d + clearance && p - d < 2 * small - clearance &&
              p - small < radius - clearance && radius < d + small - clearance &&
              moved > d - small + clearance && moved > small + clearance))
            return null;
        if (!OnCylinder(plugs, d) || !OnCylinder(sockets, p) ||
            !OnPlane(floor, 0) || !OnPlane(disk, height) || !OnPlane(shoulder, depth) ||
            !ledges.TrueForAll(i => OnPlane(i, depth)))
            return null;

        // In this section the far edge of each pocket lies on the common chord of two
        // equal circles. Its endpoints have one level throughout the depth. The remaining
        // short edges run on one side of the line of centers, so their radial extrema
        // occur at their ends. The arc and ruling checks below certify this whole band.
        var middle = (p + d) / 2;
        var halfChord = Math.Sqrt(small * small - (p - d) * (p - d) / 4);
        var level = double.Hypot(middle, halfChord);
        if (!(radius > level + clearance && moved < level - clearance))
            return null;

        var wallSeam = SeamAngle(wallId, wallId, 0);
        if (wallSeam < 0)
            wallSeam += Math.Tau;
        var plugSeam = SeamAngle(plugs[0], plugs[1], d);
        var atPocket = CircleCut(radius, p);
        var atPlug = CircleCut(radius, d);
        var target = CircleCut(moved, d);
        var cornerAngle = Math.Atan2(halfChord, middle - d);
        var gap = clearance / small;
        if (!(atPocket.Wall > atPlug.Wall && atPlug.Wall > gap &&
              Math.Max(target.Wall, atPocket.Wall) + gap < Math.Min(wallSeam, Math.Tau - wallSeam) &&
              Math.Abs(plugSeam) + gap < atPlug.Side && atPlug.Side < cornerAngle &&
              cornerAngle < target.Side && target.Side < Math.PI - gap))
            return null;

        // Retain the old support pairs. Only the two bottom arcs share a pair, and
        // the selected wall's seam distinguishes their two intervals.
        var used = new HashSet<int>();
        var sources = new Dictionary<(int, int, int), int>();
        var seam = Polar(0, radius, wallSeam);
        var split = Polar(d, small, plugSeam);
        var minus = Side(-1);
        var plus = Side(1);
        if (minus < 0 || plus < 0 || minus == plus ||
            !Ruling(wallId, wallId, seam, height) || !Ruling(minus, plus, split, depth) ||
            !Arc(wallId, disk, 0, radius, height, wallSeam, wallSeam + Math.Tau) ||
            !Arc(wallId, shoulder, 0, radius, depth, -atPlug.Wall, atPlug.Wall) || used.Count != _edges.Length)
            return null;
        if (!CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            return null;

        var result = BrepPrimitives.CreateWallWithExposedPlug(frame, moved, d, small, height, depth,
            wallSeam, plugSeam, target.Wall, target.Side, Tolerance, eps, cancellationToken);
        if (result is null || !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;
        if (lineage is not null)
        {
            // Construction order in CreateWallWithExposedPlug. A ruling between the
            // displaced cylinder and a plug half did not exist on this pair before.
            int[] origins = [wallId, minus, plus, floor, shoulder, disk];
            var edges = new int[result._edges.Length][];
            for (var i = 0; i < edges.Length; i++)
            {
                var uses = result.GetRadialEdgeUses(new(i));
                if (uses.Length != 2)
                    return null;
                var a = origins[uses[0].Face.Index];
                var b = origins[uses[1].Face.Index];
                var side = 0;
                if ((a == floor && b == wallId) || (b == floor && a == wallId))
                {
                    var start = result._vertices[result._edges[i].StartVertex!.Value.Index].Point;
                    side = start.OffsetFrom(Polar(0, moved, wallSeam)).Length < eps ? -1 : 1;
                }
                if (sources.Remove(Key(a, b, side), out var source))
                    edges[i] = [source];
                else if ((a == wallId && plugs.Contains(b)) || (b == wallId && plugs.Contains(a)))
                    edges[i] = [];
                else
                    return null;
            }
            lineage.Set(Array.ConvertAll(origins, i => new[] { i }), edges);
        }
        return result;

        bool Adjacent(int a, int b) => Shared(a, b) >= 0;

        int Shared(int a, int b)
        {
            for (var i = 0; i < _edges.Length; i++)
                if (SameNotchPair(GetRadialEdgeUses(new(i)), a, b))
                    return i;
            return -1;
        }

        Point3d AtBase(CylinderFaceLabel c) =>
            c.Frame.Origin.Along(axis, _faces[floor].Plane!.Origin.OffsetFrom(c.Frame.Origin).Dot(axis));

        // level uses an oriented normal at the center of the active chart. Only
        // an exterior wall grows with positive distance. Pocket normals point in.
        bool FacesRadially(BrepFaceId id, CylinderFaceLabel cylinder, bool outward)
        {
            var surface = GetFace(id).Surface;
            var bounds = surface.ActiveSurfaceBounds;
            var u = bounds.U.Evaluate(.5);
            var v = bounds.V.Evaluate(.5);
            var delta = surface.Evaluate(u, v).OffsetFrom(cylinder.Frame.Origin);
            var z = cylinder.Frame.ZAxis;
            if (!delta.Subtract(z.Scale(delta.Dot(z))).TryNormalizeDirection(out var radial) ||
                !surface.TryEvaluateNormal(u, v, out var normal))
                return false;
            var alignment = normal.Dot(radial) * (ReadOutwardFaceUse(id).IsReversed ? -1 : 1);
            return Math.Abs(alignment - (outward ? 1 : -1)) <= 1e-6;
        }

        bool OnCylinder(List<int> halves, double x)
        {
            var expected = frame.ToWorld(new Point3d(x, 0, 0));
            foreach (var i in halves)
            {
                var c = (CylinderFaceLabel)_faces[i].SurfaceLabel!;
                if (!FacesRadially(new(i), c, plugs.Contains(i)) ||
                    !(Math.Abs(c.Radius - small) + AtBase(c).OffsetFrom(expected).Length +
                      c.Frame.ZAxis.Cross(axis).Length * (height + small) <= eps))
                    return false;
            }
            return true;
        }

        bool OnPlane(int id, double z) =>
            TryGetPrismPlane(_faces[id], out var plane, out var error) &&
            error + Math.Abs(frame.ToLocal(plane.Origin).Z - z) +
                plane.ZAxis.Cross(axis).Length * (plane.Origin.OffsetFrom(center).Length + d + small + radius) <= eps;

        double SeamAngle(int a, int b, double x)
        {
            var edge = Shared(a, b);
            if (edge < 0)
                return double.NaN;
            var v = frame.ToLocal(_vertices[_edges[edge].StartVertex!.Value.Index].Point);
            return Math.Atan2(v.Y, v.X - x);
        }

        // Positive and negative stations of the parallel cylinder intersection.
        (double Wall, double Side) CircleCut(double r, double spacing)
        {
            var x = (r * r + spacing * spacing - small * small) / (2 * spacing);
            var y = Math.Sqrt((r - x) * (r + x));
            return (Math.Atan2(y, x), Math.Atan2(y, x - spacing));
        }

        Point3d Polar(double x, double r, double angle, double z = 0) =>
            frame.ToWorld(new Point3d(x + r * Math.Cos(angle), r * Math.Sin(angle), z));

        int Side(int sign)
        {
            var pocket = sockets.FindAll(i =>
            {
                var id = Shared(i, wallId);
                return id >= 0 && frame.ToLocal(_vertices[_edges[id].StartVertex!.Value.Index].Point).Y * sign > clearance;
            });
            if (pocket.Count != 1)
                return -1;
            var socket = pocket[0];
            var byPlug = plugs.FindAll(i => Adjacent(socket, i));
            var byCeiling = ledges.FindAll(i => Adjacent(socket, i));
            if (byPlug.Count != 1 || byCeiling.Count != 1)
                return -1;
            var half = byPlug[0];
            var cover = byCeiling[0];
            var before = sign < 0;
            var wallStart = before ? wallSeam : atPocket.Wall;
            var wallEnd = before ? Math.Tau - atPocket.Wall : wallSeam;
            var baseStart = before ? -cornerAngle : plugSeam;
            var baseEnd = before ? plugSeam : cornerAngle;
            var shelfStart = before ? -atPlug.Side : plugSeam;
            var shelfEnd = before ? plugSeam : atPlug.Side;
            if (!Ruling(wallId, socket, Polar(0, radius, sign * atPocket.Wall), depth) ||
                !Ruling(socket, half, Polar(d, small, sign * cornerAngle), depth) ||
                !Arc(wallId, floor, 0, radius, 0, wallStart, wallEnd, sign) ||
                !Arc(half, floor, d, small, 0, baseStart, baseEnd) ||
                !Arc(half, shoulder, d, small, depth, shelfStart, shelfEnd) ||
                !ShortArc(wallId, cover, 0, radius, depth, atPlug.Wall, atPocket.Wall) ||
                !ShortArc(half, cover, d, small, depth, atPlug.Side, cornerAngle) ||
                !ShortArc(socket, cover, p, small, depth, atPocket.Side, Math.PI - cornerAngle) ||
                !ShortArc(socket, floor, p, small, 0, atPocket.Side, Math.PI - cornerAngle))
                return -1;
            return half;

            bool ShortArc(int a, int b, double x, double r, double z, double lo, double hi) =>
                before ? Arc(a, b, x, r, z, -hi, -lo) : Arc(a, b, x, r, z, lo, hi);
        }

        static (int, int, int) Key(int a, int b, int side) => a < b ? (a, b, side) : (b, a, side);

        int Match(int a, int b, Point3d first, Point3d last, int side)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var i = 0; i < _edges.Length; i++)
            {
                if (used.Contains(i) || !SameNotchPair(GetRadialEdgeUses(new(i)), a, b))
                    continue;
                var edge = _edges[i];
                var s = _vertices[edge.StartVertex!.Value.Index].Point;
                var t = _vertices[edge.EndVertex!.Value.Index].Point;
                if (!(s.OffsetFrom(first).Length <= eps && t.OffsetFrom(last).Length <= eps ||
                      t.OffsetFrom(first).Length <= eps && s.OffsetFrom(last).Length <= eps))
                    continue;
                if (!sources.TryAdd(Key(a, b, side), i))
                    return -1;
                used.Add(i);
                return i;
            }
            return -1;
        }

        bool Ruling(int a, int b, Point3d from, double length)
        {
            var id = Match(a, b, from, from.Along(axis, length), 0);
            return id >= 0 && _edges[id].CurveLabel is null &&
                _edges[id].Curve is LineSegment3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2 };
        }

        bool Arc(int a, int b, double x, double r, double z, double lo, double hi, int side = 0)
        {
            if (!(hi > lo && (hi - lo) * r > clearance))
                return false;
            var id = Match(a, b, Polar(x, r, lo, z), Polar(x, r, hi, z), side);
            if (id < 0)
                return false;
            var edge = _edges[id];
            if (edge.CurveLabel is not Circle3d circle ||
                !(circle.Frame.Origin.OffsetFrom(frame.ToWorld(new Point3d(x, 0, z))).Length +
                    Math.Abs(circle.Radius - r) + circle.Frame.ZAxis.Cross(axis).Length * r <= eps))
                return false;
            var form = edge.Curve switch
            {
                BSplineCurve direct => direct,
                HomogeneousBSplineCurve homogeneous when homogeneous.TryToBSplineCurve(out var converted) => converted,
                _ => null,
            };
            return form is not null &&
                ConicSectionForm.FromSpline(circle, form.Extract(edge.Interval)) is { } conic &&
                Math.Abs(conic.Angles.Length - (hi - lo)) * r <= eps;
        }
    }
}
