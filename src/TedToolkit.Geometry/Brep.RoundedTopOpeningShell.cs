// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar-opening bridge in offset/offset_executive/reach/opening.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct RoundedTopOpening(Frame3d Frame, Bounds3d Bounds, double Radius, double Resolution,
        int[] Planes, BrepFaceId Round, BrepEdgeId OpeningRail);

    private Brep? TryShellRoundedTopOpening(BrepFaceId opening, double wall, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (ReadRoundedTopOpening(opening, tolerance, cancellationToken) is not { } stock)
            return null;
        var bounds = stock.Bounds;
        var radius = stock.Radius - wall;
        var x = bounds.Min.X + wall;
        var y = bounds.Min.Y + wall;
        var z = bounds.Min.Z + wall;
        var height = bounds.Size.Y - 2 * wall;
        if (!(radius > tolerance && x < -tolerance && z < -tolerance && height > tolerance))
            return null;
        if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new ArgumentException("Shelling requires a valid outward solid.");

        // The inset quarter circle ends one wall below the opening. The vertical segment from
        // its tangent point to the original plane becomes the square bridge in the shell.
        var cavity = BuildRoundedTopCavity(x, y, z, radius, stock.Radius, height, tolerance);
        var portals = Enumerable.Range(0, cavity._faces.Length).Select(i => new BrepFaceId(i))
            .Where(id => cavity.ReadRoundPlane(id, default, tolerance) is { } plane &&
                plane.Normal.Z >= 1 - 1e-12 && Math.Abs(plane.Level - stock.Radius) <= stock.Resolution)
            .ToArray();
        if (portals is not [var portal])
            return null;
        var placed = cavity.Transform(Transform3d.FromFrame(stock.Frame));
        if (lineage is null)
            return AssembleSinglePortalShell(placed, opening.Index, portal.Index, new SupportOffsetLineage(),
                tolerance, stock.Resolution, cancellationToken, lineage: null);
        if (ReadRoundedTopCavityLineage(cavity, stock, portal) is not { } mapped)
            return null;

        var assembly = new ShellLineage(outerOffset: false, innerFaceAlongEdge: (mapped.Bridge, stock.OpeningRail));
        var shell = AssembleSinglePortalShell(placed, opening.Index, portal.Index, mapped.Origins,
            tolerance, stock.Resolution, cancellationToken, assembly);
        if (shell is null || assembly.FaceSourcesAlongEdges is not { } along ||
            along.Count(origin => origin == stock.OpeningRail.Index) != 1)
            return null;
        lineage.ReadBoundary(assembly);
        return shell;
    }

    private RoundedTopOpening? ReadRoundedTopOpening(BrepFaceId opening, double tolerance, CancellationToken cancellationToken)
    {
        if (_faces.Length != 7 || _edges.Length != 15 || _vertices.Length != 10 ||
            _faces.Any(face => face.Loops.Length != 1 || face.MassAttribute.HasValue) ||
            _edges.Any(edge => edge.MassAttribute.HasValue) || _vertices.Any(vertex => vertex.MassAttribute.HasValue))
            return null;
        var roundIds = Enumerable.Range(0, _faces.Length).Where(i => _faces[i].SurfaceLabel is CylinderFaceLabel).ToArray();
        if (roundIds is not [var index] || index == opening.Index ||
            _faces[index].Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d cylinder)
            return null;
        var round = new BrepFaceId(index);
        var origin = cylinder.Frame.Origin;
        var scale = Math.Max(cylinder.Radius, GetBounds().MaximumLength);
        var resolution = CertifiedGeometry.Gamma(256) * Math.Max(scale, origin.MaximumMagnitude);
        if (!(resolution > 0 && resolution < tolerance / 8))
            return null;
        var angularRoundoff = resolution / scale;

        var edges = GetFaceEdgeIds(round);
        var rails = edges.Where(id => IsAffineBooleanEdge(GetEdge(id).Curve)).ToArray();
        if (edges.Length != 4 || rails is not [var first, var second] ||
            GetRoundedTopMate(round, first) is not { } firstMate || GetRoundedTopMate(round, second) is not { } secondMate ||
            firstMate == secondMate || firstMate != opening && secondMate != opening)
            return null;
        var side = firstMate == opening ? secondMate : firstMate;
        if (ReadRoundPlane(opening, origin, resolution) is not { } top ||
            ReadRoundPlane(side, origin, resolution) is not { } flank ||
            Math.Abs(top.Normal.Dot(flank.Normal)) > angularRoundoff ||
            !Frame3d.TryCreateFromStep(origin, top.Normal, flank.Normal, out var frame) ||
            cylinder.Frame.ZAxis.Cross(frame.YAxis).Length > angularRoundoff)
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        if (ReadRoundedTopBounds(frame, round, opening, side, cylinder.Radius, resolution, angularRoundoff) is not { } stock ||
            !HasRoundedTopVertices(frame, stock.Bounds, cylinder.Radius, resolution) ||
            !HasRoundedTopRim(frame, stock.Bounds, cylinder.Radius, resolution, angularRoundoff, edges, rails))
            return null;
        return new(frame, stock.Bounds, cylinder.Radius, resolution, stock.Planes, round, firstMate == opening ? first : second);
    }

    private BrepFaceId? GetRoundedTopMate(BrepFaceId round, BrepEdgeId rail)
    {
        var uses = GetRadialEdgeUses(rail);
        return uses is [var first, var second] && first.Face != second.Face
            ? first.Face == round ? second.Face : second.Face == round ? first.Face : null
            : null;
    }

    private (Bounds3d Bounds, int[] Planes)? ReadRoundedTopBounds(Frame3d frame, BrepFaceId round, BrepFaceId opening,
        BrepFaceId flank, double radius, double resolution, double angularRoundoff)
    {
        var axes = new[] { frame.XAxis, frame.YAxis, frame.ZAxis };
        var levels = new double[6];
        var owners = Enumerable.Repeat(-1, 6).ToArray();
        for (var i = 0; i < _faces.Length; i++)
        {
            if (i == round.Index)
                continue;
            if (ReadRoundPlane(new(i), frame.Origin, resolution) is not { } plane)
                return null;
            var axis = Array.FindIndex(axes, direction => direction.Cross(plane.Normal).Length <= angularRoundoff);
            if (axis < 0)
                return null;
            var high = axes[axis].Dot(plane.Normal) > 0;
            var side = 2 * axis + (high ? 1 : 0);
            if (owners[side] >= 0)
                return null;
            owners[side] = i;
            levels[side] = high ? plane.Level : -plane.Level;
        }
        return owners.All(owner => owner >= 0) && owners[1] == flank.Index && owners[5] == opening.Index &&
            Math.Abs(levels[1] - radius) <= resolution && Math.Abs(levels[5] - radius) <= resolution &&
            levels[0] < -resolution && levels[4] < -resolution && levels[3] - levels[2] > resolution
            ? (new Bounds3d(levels[0], levels[2], levels[4], radius, levels[3], radius), owners) : null;
    }

    private (SupportOffsetLineage Origins, BrepFaceId Bridge)? ReadRoundedTopCavityLineage(Brep cavity,
        RoundedTopOpening stock, BrepFaceId portal)
    {
        Vector3d[] axes = [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];
        var originalFaces = new int[cavity._faces.Length];
        var found = new HashSet<int>();
        var bridge = -1;
        for (var i = 0; i < originalFaces.Length; i++)
        {
            int source;
            if (cavity.ReadRoundPlane(new(i), default, stock.Resolution) is { } plane)
            {
                var axis = Array.FindIndex(axes, direction => direction.Cross(plane.Normal).Length <= 1e-12);
                if (axis < 0)
                    return null;
                var high = axes[axis].Dot(plane.Normal) > 0;
                if (axis == 0 && high && Math.Abs(plane.Level) <= stock.Resolution)
                {
                    if (bridge >= 0)
                        return null;
                    bridge = i;
                    originalFaces[i] = -1;
                    continue;
                }
                source = stock.Planes[2 * axis + (high ? 1 : 0)];
            }
            else if (cavity._faces[i].Surface.RecognizeAnalyticSupport(0) is CylinderSurface3d)
                source = stock.Round.Index;
            else
                return null;

            if (!found.Add(source))
                return null;
            originalFaces[i] = source;
        }
        if (bridge < 0 || found.Count != _faces.Length || originalFaces[portal.Index] != stock.Planes[5])
            return null;

        var sourceEdges = new Dictionary<(int, int), int>();
        for (var i = 0; i < _edges.Length; i++)
        {
            var uses = GetRadialEdgeUses(new(i));
            if (uses is not [var first, var second] ||
                !sourceEdges.TryAdd(Ordered(first.Face.Index, second.Face.Index), i))
                return null;
        }

        var edgeOrigins = new int[cavity._edges.Length][];
        for (var i = 0; i < edgeOrigins.Length; i++)
        {
            var uses = cavity.GetRadialEdgeUses(new(i));
            if (uses is not [var first, var second])
                return null;
            var a = first.Face.Index;
            var b = second.Face.Index;
            if (a != bridge && b != bridge)
            {
                if (!sourceEdges.TryGetValue(Ordered(originalFaces[a], originalFaces[b]), out var source))
                    return null;
                edgeOrigins[i] = [source];
                continue;
            }

            // The bridge continues the tangent rail at both heights. Its short ends are new joins.
            var other = a == bridge ? b : a;
            if (other == portal.Index || originalFaces[other] == stock.Round.Index)
                edgeOrigins[i] = [stock.OpeningRail.Index];
            else if (originalFaces[other] == stock.Planes[2] || originalFaces[other] == stock.Planes[3])
                edgeOrigins[i] = [];
            else
                return null;
        }

        var faceOrigins = originalFaces.Select((source, index) => index == bridge || index == portal.Index
            ? Array.Empty<int>() : new[] { source }).ToArray();
        return (new(faceOrigins, edgeOrigins), new(bridge));

        static (int, int) Ordered(int first, int second) => first < second ? (first, second) : (second, first);
    }

    private bool HasRoundedTopVertices(Frame3d frame, Bounds3d bounds, double radius, double resolution)
    {
        var profile = new[] { new Point2d(bounds.Min.X, bounds.Min.Z), new Point2d(radius, bounds.Min.Z),
            new Point2d(radius, 0), new Point2d(0, radius), new Point2d(bounds.Min.X, radius) };
        var expected = profile.SelectMany(point => new[] { new Point3d(point.X, bounds.Min.Y, point.Y),
            new Point3d(point.X, bounds.Max.Y, point.Y) }).ToArray();
        var found = new HashSet<int>();
        foreach (var vertex in _vertices)
        {
            var point = frame.ToLocal(vertex.Point);
            var slot = Array.FindIndex(expected, candidate => candidate.OffsetFrom(point).Length <= resolution);
            if (slot < 0 || !found.Add(slot))
                return false;
        }
        return found.Count == expected.Length;
    }

    private bool HasRoundedTopRim(Frame3d frame, Bounds3d bounds, double radius, double resolution, double angularRoundoff,
        BrepEdgeId[] rim, BrepEdgeId[] rails)
    {
        if (_edges.Count(edge => !IsAffineBooleanEdge(edge.Curve)) != 2 ||
            !HasRoundedTopTangentRails(frame, bounds, radius, resolution, rails))
            return false;
        var endMask = 0;
        foreach (var id in rim.Except(rails))
        {
            var edge = GetEdge(id);
            if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } curve ||
                !curve.TryReadOffsetCircle(resolution, out var circle, out var sweep) ||
                Math.Abs(circle.Radius - radius) > resolution || Math.Abs(Math.Abs(sweep) - Math.PI / 2) > angularRoundoff ||
                circle.Frame.ZAxis.Cross(frame.YAxis).Length > angularRoundoff)
                return false;
            var center = frame.ToLocal(circle.Center);
            var middle = frame.ToLocal(curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5)));
            var end = Math.Abs(center.Y - bounds.Min.Y) <= resolution ? 1 :
                Math.Abs(center.Y - bounds.Max.Y) <= resolution ? 2 : 0;
            if (end == 0 || (endMask & end) != 0 || double.Hypot(center.X, center.Z) > resolution ||
                !(middle.X > resolution && middle.Z > resolution))
                return false;
            endMask |= end;
        }
        return endMask == 3;
    }

    private bool HasRoundedTopTangentRails(Frame3d frame, Bounds3d bounds, double radius, double resolution, BrepEdgeId[] rails)
    {
        var mask = 0;
        foreach (var id in rails)
        {
            var edge = GetEdge(id);
            var a = frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Min));
            var b = frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Max));
            if (!Near(Math.Min(a.Y, b.Y), bounds.Min.Y) || !Near(Math.Max(a.Y, b.Y), bounds.Max.Y))
                return false;
            var top = Near(a.X, 0) && Near(b.X, 0) && Near(a.Z, radius) && Near(b.Z, radius);
            var flank = Near(a.X, radius) && Near(b.X, radius) && Near(a.Z, 0) && Near(b.Z, 0);
            var side = top ? 1 : flank ? 2 : 0;
            if (side == 0 || (mask & side) != 0)
                return false;
            mask |= side;
        }
        return mask == 3;

        bool Near(double actual, double expected) => Math.Abs(actual - expected) <= resolution;
    }

    private static Brep BuildRoundedTopCavity(double x, double y, double z, double radius, double openingZ, double height,
        double tolerance)
    {
        if (!Frame3d.TryCreate(new(0, y, 0), new(1, 0, 0), new(0, 0, 1), out var section))
            throw new ArithmeticException("The inset circular section cannot be placed.");
        var round = new CircularArc3d(new Circle3d(section, radius), 0, Math.PI / 2).ToBSplineCurve();
        Point3d a = new(x, y, z), b = new(radius, y, z), c = new(radius, y, 0), d = new(0, y, radius);
        Point3d e = new(0, y, openingZ), f = new(x, y, openingZ);
        return BrepPrimitives.CreateLinearSweep([Line(a, b), Line(b, c), round, Line(d, e), Line(e, f), Line(f, a)],
            new(0, 1, 0), height, tolerance: tolerance);

        static BSplineCurve Line(Point3d first, Point3d last) => new LineSegment3d(first, last).ToBSplineCurve();
    }
}
