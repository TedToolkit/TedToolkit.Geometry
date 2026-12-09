// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded planar split in solidcore-ops/src/split.rs (SolidCraft #4654).

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private (Brep Negative, Brep Positive)? TrySplitCoplanarStep(PlanarSurface3d plane, Bounds2d domain, double tolerance,
        CancellationToken cancellationToken)
    {
        var cutAxis = CardinalAxis(plane.Normal);
        if (cutAxis < 0 || CardinalAxis(plane.AxisU) < 0 || CardinalAxis(plane.AxisV) < 0 ||
            (_faces.Length, _edges.Length, _vertices.Length) != (8, 18, 12) || GetMaterialCensus() != (1, 0) ||
            _vertices.Any(vertex => !vertex.Point.IsFinite || vertex.MassAttribute is not null ||
                !IsNominalZone(vertex.Tolerance)) ||
            _edges.Any(edge => edge is not { CurveLabel: null, MassAttribute: null, RayTraversalIsReversed: false } ||
                !IsNominalZone(edge.Tolerance) || !HasSupportedClock(edge)))
            return null;

        try
        {
            var level = AxisCoordinate(plane.Origin, cutAxis);
            if (ReadStepStock(cutAxis, level, tolerance) is not { } stock)
                return null;
            var size = stock.Whole.MaximumLength;
            var proof = Math.Min(tolerance / 8, size * CertifiedGeometry.Gamma(512));
            if (!(proof > 0 && double.IsFinite(proof)) ||
                stock.Boundary.SelectMany(face => face).Any(point => !Covers(point)) ||
                !HasStepBoundary(this, stock.Boundary, proof, cancellationToken) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;

            // Each slab contains the whole stock strictly along its five other sides.
            // Its only supporting plane in the stock is the finite tool's plane.
            var padding = size / 8;
            if (!(padding > 4 * tolerance && double.IsFinite(padding)))
                return null;
            var padded = stock.Whole.Expand(padding);
            if (!padded.Min.IsFinite || !padded.Max.IsFinite ||
                Enumerable.Range(0, 3).Any(axis =>
                    !(AxisCoordinate(stock.Whole.Min, axis) - AxisCoordinate(padded.Min, axis) > 4 * tolerance) ||
                    !(AxisCoordinate(padded.Max, axis) - AxisCoordinate(stock.Whole.Max, axis) > 4 * tolerance)))
                return null;

            var low = new Bounds3d(padded.Min, WithAxisCoordinate(padded.Max, cutAxis, level));
            var high = new Bounds3d(WithAxisCoordinate(padded.Min, cutAxis, level), padded.Max);
            if (CutPart(low, stock.Lower, proof, cancellationToken) is not { } lower ||
                CutPart(high, stock.Upper, proof, cancellationToken) is not { } upper)
                return null;
            if (!RetainsStepClocks(lower, upper, cutAxis, level, cancellationToken))
                return null;

            cancellationToken.ThrowIfCancellationRequested();
            return AxisCoordinate(plane.Normal, cutAxis) > 0
                ? (lower, upper) : (upper, lower);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        bool IsNominalZone(double zone) => zone == 0 || zone == Tolerance;

        bool Covers(Point3d point)
        {
            // The tool directions are cardinal. Enclose its two authored coordinates directly.
            var delta = new RoundedVector3d(point) - new RoundedVector3d(plane.Origin);
            var u = delta.Dot(new RoundedVector3d(plane.AxisU));
            var v = delta.Dot(new RoundedVector3d(plane.AxisV));
            return u.TightSubtract(domain.Min.X).Low > tolerance && ((Interval)domain.Max.X).TightSubtract(u).Low > tolerance &&
                v.TightSubtract(domain.Min.Y).Low > tolerance && ((Interval)domain.Max.Y).TightSubtract(v).Low > tolerance;
        }

        static bool HasSupportedClock(BrepEdge edge) => edge switch
        {
            { IsNativeBareLine: null, Curve: LineSegment3d, Interval: { Min: 0, Max: 1 } } => true,
            { IsNativeBareLine: true, NativeLineBasis: not null, Curve: BSplineCurve { Degree: 1, ControlPoints.Length: 2 } }
                => true,
            _ => false,
        };
    }

    private (Bounds3d Whole, Bounds3d Lower, Bounds3d Upper, Point3d[][] Boundary)? ReadStepStock(int cutAxis, double level, double tolerance)
    {
        var stations = Enumerable.Range(0, 3).Select(axis =>
            _vertices.Select(vertex => AxisCoordinate(vertex.Point, axis)).Distinct().Order().ToArray()).ToArray();
        if (stations[cutAxis] is not [var left, var shoulder, var right] || shoulder != level)
            return null;
        var other = Enumerable.Range(0, 3).Where(axis => axis != cutAxis).ToArray();
        if (stations[other[0]].Length == 2)
            (other[0], other[1]) = (other[1], other[0]);
        if (stations[other[0]] is not [var floor, var tread, var top] || stations[other[1]] is not [var first, var last])
            return null;

        var clearance = 4 * tolerance;
        if (!(shoulder - left > clearance && right - shoulder > clearance && tread - floor > clearance &&
                top - tread > clearance && last - first > clearance))
            return null;

        var front = ReadEnd(first);
        var back = ReadEnd(last);
        if (!_vertices.Select(vertex => vertex.Point).ToHashSet().SetEquals(front.Concat(back)))
            return null;
        var boundary = new Point3d[8][];
        boundary[0] = front;
        boundary[1] = back;
        for (var i = 0; i < front.Length; i++)
        {
            var next = (i + 1) % front.Length;
            boundary[i + 2] = [front[i], front[next], back[next], back[i]];
        }
        return (new(Site(left, floor, first), Site(right, top, last)),
            new(Site(left, floor, first), Site(shoulder, top, last)),
            new(Site(shoulder, floor, first), Site(right, tread, last)), boundary);

        Point3d[] ReadEnd(double span) =>
        [
            Site(left, floor, span), Site(right, floor, span), Site(right, tread, span),
            Site(shoulder, tread, span), Site(shoulder, top, span), Site(left, top, span),
        ];

        Point3d Site(double along, double height, double span) => WithAxisCoordinate(
            WithAxisCoordinate(WithAxisCoordinate(default, cutAxis, along), other[0], height), other[1], span);
    }

    private Brep? CutPart(Bounds3d slab, Bounds3d expected, double proof, CancellationToken cancellationToken)
    {
        if (!Frame3d.TryCreate(slab.Min, new(1, 0, 0), new(0, 1, 0), out var frame))
            return null;
        var size = slab.Size;
        var tool = BrepPrimitives.CreateBox(frame, size.X, size.Y, size.Z);
        var toolBounds = Bounds3d.Empty;
        foreach (var vertex in tool._vertices)
            toolBounds = toolBounds.Include(vertex.Point);
        if (toolBounds.Min != slab.Min || toolBounds.Max != slab.Max)
            return null;
        var result = Boolean(this, tool, BrepBooleanOperation.Intersection, cancellationToken: cancellationToken);
        if ((result._faces.Length, result._edges.Length, result._vertices.Length) != (6, 12, 8) ||
            result.GetMaterialCensus() != (1, 0))
            return null;

        var a = expected.Min;
        var b = expected.Max;
        Point3d[] bottom = [a, new(b.X, a.Y, a.Z), new(b.X, b.Y, a.Z), new(a.X, b.Y, a.Z)];
        var top = Array.ConvertAll(bottom, point => point with { Z = b.Z });
        Point3d[][] boundary = [bottom, top, [bottom[0], bottom[1], top[1], top[0]],
            [bottom[1], bottom[2], top[2], top[1]], [bottom[2], bottom[3], top[3], top[2]],
            [bottom[3], bottom[0], top[0], top[3]]];

        if (!HasStepBoundary(result, boundary, proof, cancellationToken) ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;
        var check = result.CheckOutwardSolid(cancellationToken: cancellationToken);
        var analytic = ((Interval)b.X).TightSubtract(a.X).TightMultiply(((Interval)b.Y).TightSubtract(a.Y))
            .TightMultiply(((Interval)b.Z).TightSubtract(a.Z));
        return check.IsOutward && check.Volume is { } volume && analytic.IsFinite &&
            volume.Lower <= analytic.High && analytic.Low <= volume.Upper ? result : null;
    }

    private static bool HasStepBoundary(Brep body, Point3d[][] polygons, double proof, CancellationToken cancellationToken)
    {
        var matched = new bool[polygons.Length];
        foreach (var face in body._faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (face is not { Loops.Length: 1, Tolerance: 0, MassAttribute: null, SurfaceLabel: null,
                    ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, NativeScrewProvenance: null,
                    ScrewSweepDefinition: null, OffsetDefinition: null } ||
                (face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0)) is not { } plane ||
                CardinalAxis(plane.Normal) < 0)
                return false;
            var loop = body.GetLoop(face.Loops[0]);
            var points = new Point3d[loop.TrimCount];
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge is not { } id || body.GetEdge(id) is not { StartVertex: { } start, EndVertex: { } end } edge)
                    return false;
                var first = body.GetVertex(start).Point;
                var last = body.GetVertex(end).Point;
                if (!FitsStepLine(edge.Curve, edge.Interval, first, last, proof) ||
                    trim.ParameterCurve.DomainStart != edge.Interval.Min || trim.ParameterCurve.DomainEnd != edge.Interval.Max ||
                    !FitsStepLine(trim.ParameterCurve, edge.Interval, first, last, proof, plane))
                    return false;
                points[i] = trim.IsReversed ? last : first;
            }

            var match = Array.FindIndex(polygons, candidate => MatchesLoop(points, candidate, proof));
            if (match < 0 || matched[match])
                return false;
            matched[match] = true;
        }
        return matched.All(found => found);

        static bool MatchesLoop(Point3d[] actual, Point3d[] expected, double allowance)
        {
            if (actual.Length != expected.Length)
                return false;
            var count = actual.Length;
            var first = Array.FindIndex(expected, point => Near(actual[0], point));
            return first >= 0 && (InDirection(1) || InDirection(-1));

            bool InDirection(int step) => Enumerable.Range(1, count - 1).All(index =>
                Near(actual[index], expected[(first + step * index + count) % count]));
            bool Near(Point3d point, Point3d target) => point == target ||
                CurveGapQueries.TryBoundPointDistance(point, target, out var gap) && gap <= allowance;
        }
    }

    private static bool FitsStepLine(ICurve3d curve, ParameterInterval interval, Point3d first, Point3d last, double proof,
        PlanarSurface3d? plane = null)
    {
        if (!(curve.DomainStart <= interval.Min && interval.Max <= curve.DomainEnd && interval.Length > 0) ||
            !CertifiedCurveSegments.TryRead(curve, interval, reversed: false, subdivisionDepth: 0, out var nets) ||
            nets.Count != 1 || nets[0] is not [var a, var b] || a.Weight != (Interval)1 || b.Weight != (Interval)1)
            return false;
        return Fits(a, first) && Fits(b, last);

        bool Fits(RoundedSplineControl point, Point3d expected)
        {
            var lifted = plane is not { } chart ? new RoundedVector3d(point.X, point.Y, point.Z) :
                new RoundedVector3d(chart.Origin) + new RoundedVector3d(chart.AxisU) * point.X + new RoundedVector3d(chart.AxisV) * point.Y;
            return (lifted - new RoundedVector3d(expected)).Length().High <= proof;
        }
    }

    private bool RetainsStepClocks(Brep lower, Brep upper, int axis, double level, CancellationToken cancellationToken)
    {
        foreach (var edge in _edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = GetVertex(edge.StartVertex!.Value).Point;
            var b = GetVertex(edge.EndVertex!.Value).Point;
            var start = AxisCoordinate(a, axis);
            var end = AxisCoordinate(b, axis);
            if (Math.Min(start, end) < level && level < Math.Max(start, end))
            {
                if (edge.Curve is not LineSegment3d line)
                    return false;
                var lineStart = AxisCoordinate(line.Start, axis);
                var time = (level - lineStart) / (AxisCoordinate(line.End, axis) - lineStart);
                var joint = WithAxisCoordinate(a, axis, level);
                if (!(0 < time && time < 1) ||
                    !HasClock(start < level ? lower : upper, a, joint, new(0, time)) ||
                    !HasClock(start < level ? upper : lower, joint, b, new(time, 1)))
                    return false;
            }
            else if (edge.IsNativeBareLine is true)
            {
                // Both incident supports and the intrinsic clock of a complete native edge
                // survive on one side of the split.
                if (start == level && end == level ||
                    !HasClock(Math.Min(start, end) < level ? lower : upper, a, b, edge.Interval, edge))
                    return false;
            }
        }
        return true;

        static bool HasClock(Brep body, Point3d first, Point3d last, ParameterInterval clock, BrepEdge? source = null)
        {
            var found = false;
            foreach (var edge in body._edges)
            {
                if (body.GetVertex(edge.StartVertex!.Value).Point != first ||
                    body.GetVertex(edge.EndVertex!.Value).Point != last)
                    continue;
                if (found || edge.Interval != clock)
                    return false;
                if (source is { } original && (edge.IsNativeBareLine is not true ||
                        edge.NativeLineBasis != original.NativeLineBasis ||
                        edge.Curve is not BSplineCurve current || original.Curve is not BSplineCurve authored ||
                        !current.Knots.SequenceEqual(authored.Knots) || !current.ControlPoints.SequenceEqual(authored.ControlPoints) ||
                        !current.Weights.SequenceEqual(authored.Weights)))
                    return false;
                found = true;
            }
            return found;
        }
    }

    private static double AxisCoordinate(Vector3d vector, int axis) => axis == 0 ? vector.X : axis == 1 ? vector.Y : vector.Z;

    private static double AxisCoordinate(Point3d point, int axis) => axis == 0 ? point.X : axis == 1 ? point.Y : point.Z;

    private static Point3d WithAxisCoordinate(Point3d point, int axis, double coordinate) => axis switch
    {
        0 => point with { X = coordinate },
        1 => point with { Y = coordinate },
        _ => point with { Z = coordinate },
    };
}
