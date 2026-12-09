// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the held generator case in surface/cone/p3.rs (WR-510) for the overhanging seam in issue #21104.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static Brep? TryUnionLongTangentCylinderPlane(Brep first, Brep second, double tolerance,
        CancellationToken cancellationToken, BrepBooleanTrace? provenance)
    {
        try
        {
            var tracking = provenance is null ? null : new BrepTangentUnionTracking(cylinderIsOther: first._faces.Length == 6);
            var trial = first._faces.Length == 3 && second._faces.Length == 6
                ? BuildLongTangentCylinderPlaneUnion(first, second, tolerance, cancellationToken, tracking)
                : second._faces.Length == 3 && first._faces.Length == 6
                    ? BuildLongTangentCylinderPlaneUnion(second, first, tolerance, cancellationToken, tracking)
                    : null;
            return ValidateTangentUnion(trial, provenance, tracking, cancellationToken);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static Brep? BuildLongTangentCylinderPlaneUnion(Brep cylinder, Brep block, double tolerance,
        CancellationToken cancellationToken, BrepTangentUnionTracking? tracking)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (cylinder._edges.Length != 3 || cylinder._vertices.Length != 2 ||
            block._faces.Length != 6 || block._edges.Length != 12 || block._vertices.Length != 8 ||
            block._faces.Any(face => face.MassAttribute.HasValue || face.SurfaceLabel is not null ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null) ||
            block._edges.Any(edge => edge.MassAttribute.HasValue) || block._vertices.Any(vertex => vertex.MassAttribute.HasValue) ||
            !block.TryCollectSeparatedShellBoxes([], cancellationToken) || block.GetMaterialCensus() != (1, 0) ||
            ReadAxialBody(cylinder, null, tolerance, cancellationToken) is not { Walls: [var wall] } axial ||
            cylinder.GetFace(wall.Face).SurfaceLabel is not CylinderFaceLabel label ||
            cylinder.GetFace(wall.Face).Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d support ||
            ReadLongSeamCardinalDirection(axial.Axis.ZAxis) is not (var axis, _))
            return null;

        var seam = wall.Band.Seam;
        var original = cylinder.GetEdge(seam);
        if (original.Curve is not LineSegment3d generator || original.Interval != new ParameterInterval(0, 1) ||
            original.StartVertex is not { } startVertex || original.EndVertex is not { } endVertex || startVertex == endVertex ||
            cylinder.GetVertex(startVertex).Point != generator.Start || cylinder.GetVertex(endVertex).Point != generator.End)
            return null;

        var scale = Math.Max(LongSeamCoordinateScale(generator.Start), LongSeamCoordinateScale(generator.End));
        foreach (var vertex in block._vertices)
            scale = Math.Max(scale, LongSeamCoordinateScale(vertex.Point));
        var contact = Math.Min(tolerance, DefaultTolerance);
        var roundoff = Math.BitIncrement(CertifiedGeometry.Gamma(64) * Math.Max(label.Radius, scale));
        var first = LongSeamCoordinate(generator.Start, axis);
        var last = LongSeamCoordinate(generator.End, axis);
        var cross = LongSeamAt(generator.Start, axis, LongSeamCoordinate(axial.Axis.Origin, axis));
        var radius = cross.OffsetFrom(axial.Axis.Origin);
        if (!(roundoff <= contact / 128 && tolerance <= Math.Min(label.Radius, Math.Abs(last - first)) / 128) ||
            Math.Abs(label.Radius - support.Radius) > roundoff ||
            !radius.TryNormalizeDirection(out var radialNormal) ||
            ReadLongSeamCardinalDirection(radialNormal) is not (var radial, var radialSign) || axis == radial ||
            Math.Abs(radius.Length - label.Radius) > roundoff ||
            LongSeamAt(generator.End, axis, first) != generator.Start)
            return null;

        var planes = new (BrepFaceId Face, PlanarSurface3d Plane)?[6];
        foreach (var material in ReadMaterialSides(block))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (material is not { } side || block.GetFace(side.Face).Plane is not { } plane ||
                !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal) ||
                ReadLongSeamCardinalDirection(side.IsReversed ? normal : normal.Scale(-1)) is not (var index, var sign))
                return null;
            var slot = 2 * index + (sign + 1) / 2;
            if (planes[slot] is not null)
                return null;
            planes[slot] = (side.Face, plane);
        }
        if (planes.Any(plane => !plane.HasValue))
            return null;

        var corners = new HashSet<Point3d>();
        foreach (var vertex in block._vertices)
        {
            for (var i = 0; i < 3; i++)
                if (LongSeamCoordinate(vertex.Point, i) != Limit(i, false) && LongSeamCoordinate(vertex.Point, i) != Limit(i, true))
                    return null;
            if (!corners.Add(vertex.Point))
                return null;
        }
        if (Enumerable.Range(0, 3).Any(i => !(Limit(i, false) < Limit(i, true))))
            return null;

        var panelIsMaximum = radialSign < 0;
        var panel = planes[2 * radial + (panelIsMaximum ? 1 : 0)]!.Value;
        var panelCoordinate = Limit(radial, panelIsMaximum);
        var normalCoordinate = LongSeamCoordinate(generator.Start, radial);
        var depth = panelIsMaximum ? ((RoundedInterval)panelCoordinate).TightSubtract(normalCoordinate) :
            ((RoundedInterval)normalCoordinate).TightSubtract(panelCoordinate);
        // WR-510 uses an inclusive contact with the roundoff of the two constructions (gamma32).
        var contactScale = Math.Max(LongSeamCoordinateScale(axial.Axis.Origin), LongSeamCoordinateScale(panel.Plane.Origin)) + label.Radius;
        var contactLimit = contact + CertifiedGeometry.Gamma(32) * contactScale;
        if (!(depth.Low >= 0 && depth.High <= contactLimit))
            return null;

        // At inward depth d, the crossing reaches sqrt(2 R d - d^2) from the seam.
        // Bound it using the same certified depth that admitted this contact.
        var clearanceDepth = (RoundedInterval)Math.Max(contact, depth.High);
        var radiusUpper = (RoundedInterval)Math.Max(label.Radius, support.Radius);
        var crossingSquared = radiusUpper.TightMultiply(clearanceDepth).TightMultiply(2);
        var crossingWidth = (RoundedInterval)Math.BitIncrement(Math.Sqrt(crossingSquared.High));
        var margin = crossingWidth.TightAdd(clearanceDepth.TightMultiply(2)).TightAdd(roundoff).High;
        var otherAxis = 3 - axis - radial;
        var crossCoordinate = LongSeamCoordinate(generator.Start, otherAxis);
        var low = Limit(axis, false);
        var high = Limit(axis, true);
        if (!(Math.Min(first, last) < low - margin && high + margin < Math.Max(first, last) && low + 2 * margin < high &&
              Limit(otherAxis, false) + margin < crossCoordinate && crossCoordinate < Limit(otherAxis, true) - margin &&
              Math.Abs(panelCoordinate - Limit(radial, !panelIsMaximum)) > margin))
            return null;

        var a = original.Interval.Evaluate((low - first) / (last - first));
        var b = original.Interval.Evaluate((high - first) / (last - first));
        var middleRange = new ParameterInterval(Math.Min(a, b), Math.Max(a, b));
        if (!(original.Interval.Min < middleRange.Min && middleRange.Min < middleRange.Max && middleRange.Max < original.Interval.Max))
            return null;
        var middleStart = generator.Evaluate(middleRange.Min);
        var middleEnd = generator.Evaluate(middleRange.Max);
        if (LongSeamCoordinate(middleStart, axis) != (first < last ? low : high) ||
            LongSeamCoordinate(middleEnd, axis) != (first < last ? high : low))
            return null;
        var vertices = cylinder._vertices.ToList();
        BrepVertexId cutStart = new(vertices.Count);
        BrepVertexId cutEnd = new(vertices.Count + 1);
        vertices.Add(new(middleStart));
        vertices.Add(new(middleEnd));
        var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>
        {
            [seam] = [(middleRange.Min, cutStart), (middleRange.Max, cutEnd)],
        };
        var (splitCylinder, pieces) = cylinder.ApplyBoundarySplits(vertices.ToArray(), cuts, cancellationToken,
            preserveMatchedTrimParameters: true);
        if (pieces[seam] is not [var leading, var middle, var trailing] ||
            (splitCylinder.Faces.Length, splitCylinder.Edges.Length, splitCylinder.Vertices.Length) != (3, 5, 4) ||
            !MatchesChild(leading, new(original.Interval.Min, middleRange.Min), startVertex, cutStart) ||
            !MatchesChild(middle, middleRange, cutStart, cutEnd) ||
            !MatchesChild(trailing, new(middleRange.Max, original.Interval.Max), cutEnd, endVertex))
            return null;

        var p = LongSeamAt(middleStart, radial, panelCoordinate);
        var q = LongSeamAt(middleEnd, radial, panelCoordinate);
        if (!BrepStitcher.TrySplitFaceByPlanarLines(block, panel.Face, [new LineSegment3d(p, q)],
                Math.Max(block.Tolerance, tolerance), cancellationToken, out var cut, tracking?.Panel) ||
            cut is not { Regions.Length: 2 } split ||
            (split.Body.Faces.Length, split.Body.Edges.Length, split.Body.Vertices.Length) != (7, 15, 10) ||
            FindPanelSeam(split.Body, split.Regions[0].Face, split.Regions[1].Face) is not { } panelSeam)
            return null;
        var follower = split.Body.GetEdge(panelSeam);
        if (BrepCurveGeometry.ReadExactAffineSpline(follower.Curve, follower.Interval) is not { Degree: 1, ControlPoints.Length: 2, Weights.Length: 0 } ||
            follower.StartVertex is not { } followerStart || follower.EndVertex is not { } followerEnd || followerStart == followerEnd)
            return null;
        var m = follower.Curve.Evaluate(follower.Interval.Min);
        var n = follower.Curve.Evaluate(follower.Interval.Max);
        if (split.Body.GetVertex(followerStart).Point != m || split.Body.GetVertex(followerEnd).Point != n)
            return null;
        var reversed = LongSeamGap(m, q) <= roundoff && LongSeamGap(n, p) <= roundoff;
        if (!reversed && !(LongSeamGap(m, p) <= roundoff && LongSeamGap(n, q) <= roundoff))
            return null;

        var firstGap = LongSeamGap(middleStart, reversed ? n : m);
        var lastGap = LongSeamGap(middleEnd, reversed ? m : n);
        // The paired affine spans lie within the larger endpoint gap at every normalized station.
        if (!(Math.Max(firstGap, lastGap) <= contactLimit))
            return null;

        if (tracking is not null)
            BrepImprintEdits.RecordEdgeSplits(tracking.Cylinder.Edges, seam, pieces[seam]);
        var joined = JoinTangentCylinderPlane(splitCylinder, middle, split.Body, panelSeam, reversed,
            firstGap, lastGap, tolerance, roundoff, cancellationToken, contactLimit, tracking);
        return joined is not null && (joined.Faces.Length, joined.Edges.Length, joined.Vertices.Length) == (10, 19, 12)
            ? joined : null;

        double Limit(int i, bool maximum) => LongSeamCoordinate(planes[2 * i + (maximum ? 1 : 0)]!.Value.Plane.Origin, i);

        bool MatchesChild(BrepEdgeId child, ParameterInterval interval, BrepVertexId from, BrepVertexId to)
        {
            var edge = splitCylinder.GetEdge(child);
            return edge.Interval == interval && edge.StartVertex == from && edge.EndVertex == to &&
                HasOpposedLongSeamTrims(splitCylinder, child, wall.Face);
        }
    }

    private static bool HasOpposedLongSeamTrims(Brep cylinder, BrepEdgeId edge, BrepFaceId face)
    {
        var uses = cylinder.GetRadialEdgeUses(edge);
        if (uses is not [var first, var second] || first.Face != face || second.Face != face || first.IsUpper == second.IsUpper)
            return false;
        var interval = cylinder.GetEdge(edge).Interval;
        var loops = cylinder.GetFace(face).Loops;
        var a = cylinder.GetLoop(loops[first.LoopIndex]).GetTrim(first.TrimIndex);
        var b = cylinder.GetLoop(loops[second.LoopIndex]).GetTrim(second.TrimIndex);
        return a.IsReversed != b.IsReversed && Matches(a.ParameterCurve) && Matches(b.ParameterCurve);

        bool Matches(ICurve3d? curve) => curve is not null && interval.HasSameBounds(curve.DomainStart, curve.DomainEnd);
    }

    private static (int Axis, int Sign)? ReadLongSeamCardinalDirection(Vector3d v) => v switch
    {
        { X: -1 or 1, Y: 0, Z: 0 } => (0, Math.Sign(v.X)),
        { X: 0, Y: -1 or 1, Z: 0 } => (1, Math.Sign(v.Y)),
        { X: 0, Y: 0, Z: -1 or 1 } => (2, Math.Sign(v.Z)),
        _ => null,
    };

    private static double LongSeamCoordinate(Point3d p, int axis) => axis switch { 0 => p.X, 1 => p.Y, _ => p.Z };

    private static Point3d LongSeamAt(Point3d p, int axis, double coordinate) => axis switch
    {
        0 => p with { X = coordinate },
        1 => p with { Y = coordinate },
        _ => p with { Z = coordinate },
    };

    private static double LongSeamCoordinateScale(Point3d p) => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)));

    private static double LongSeamGap(Point3d a, Point3d b) => (new RoundedVector3d(a) - new RoundedVector3d(b)).ScaledLength().High;

}
