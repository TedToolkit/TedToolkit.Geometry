// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts boolean/wall_strips.rs for imprinted cylindrical strips with whole or split rims.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const double CylinderStripParallel = 1e-9;
    private const double CylinderStripRelativeReach = 1e-8;

    internal bool TryGetParallelCylinderStripWitness(BrepFaceId face, Brep opposite, out Point3d witness,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        witness = default;
        var source = GetFace(face);
        if (ReadCylinderStripLabel(source) is not { } own || source.Loops.Length != 1)
            return false;
        var boundary = GetLoop(source.Loops[0]);
        if (boundary.TrimCount is not (4 or 6))
            return false;

        // SolidCore's contact and intersection band uses the system zone and twice that zone,
        // independently of the tolerance supplied for an individual intersection or its operands.
        const double contact = DefaultTolerance;
        const double reach = 2 * DefaultTolerance;
        var ownAxis = own.Frame.ZAxis;
        var axes = new List<(BrepFace Face, CylinderFaceLabel Wall, Vector3d Towards, RoundedInterval Distance, double Overlap)>();
        foreach (var candidate in opposite._faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadCylinderStripLabel(candidate) is not { } wall)
                continue;
            var wallAxis = wall.Frame.ZAxis;
            // The same separation and angular window must apply at every height of the strip.
            if (wallAxis != ownAxis && wallAxis != ownAxis.Scale(-1))
                continue;
            var gap = wall.Frame.Origin.OffsetFrom(own.Frame.Origin);
            var transverse = gap.Subtract(ownAxis.Scale(gap.Dot(ownAxis)));
            if (!transverse.TryNormalizeDirection(out var towards))
                continue;
            // The native distance is from the source origin to the opposite axis.
            var oppositeAxis = new RoundedVector3d(wallAxis);
            oppositeAxis /= oppositeAxis.ScaledLength();
            var axisGap = new RoundedVector3d(wall.Frame.Origin) - new RoundedVector3d(own.Frame.Origin);
            var distanceBound = axisGap.Cross(oppositeAxis).ScaledLength();
            var distance = gap.Cross(wallAxis).Length;
            var overlap = own.Radius + wall.Radius - distance;
            if (distanceBound.Low > 0 && distanceBound.IsFinite && overlap > 0 && overlap <= 2 * reach)
                axes.Add((candidate, wall, towards, distanceBound, overlap));
        }
        if (axes.Count == 0)
            return false;

        try
        {
            if (!CertifyCylinderStripCarrier(source, own, reach, cancellationToken))
                return false;
            Span<Point3d> points = stackalloc Point3d[3 * boundary.TrimCount];
            Span<Point3d> rulingEnds = stackalloc Point3d[4];
            if (!ReadParallelCylinderStripBoundary(boundary, own, points, rulingEnds, cancellationToken))
                return false;

            var size = own.Frame.Origin.MaximumMagnitude;
            var bottom = double.PositiveInfinity;
            var top = double.NegativeInfinity;
            foreach (var point in points)
            {
                size = Math.Max(size, point.MaximumMagnitude);
                var height = CylinderStripHeight(own, point);
                bottom = Math.Min(bottom, height);
                top = Math.Max(top, height);
            }

            foreach (var (candidate, wall, towards, distance, overlap) in axes)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var magnitude = Math.Max(size, wall.Frame.Origin.MaximumMagnitude) + Math.Max(own.Radius, wall.Radius);
                if (CoincidenceTolerance.IsWithinContact(overlap, contact, magnitude) ||
                    !CoincidenceTolerance.IsWithinContact(overlap, reach, magnitude))
                    continue;
                var otherAxis = new RoundedVector3d(wall.Frame.ZAxis);
                otherAxis /= otherAxis.ScaledLength();

                var far = ((RoundedInterval)wall.Radius).TightAdd(reach);
                var cosWindow = (distance.Square() + ((RoundedInterval)own.Radius).Square() - far.Square()) /
                    (distance * (2 * own.Radius));
                if (!(cosWindow.Low >= Math.Sqrt(.5)) || !CertifyCylinderStripCarrier(candidate, wall, reach, cancellationToken) ||
                    !opposite.TryGetCylinderStripHeights(candidate, wall, out var heights, cancellationToken))
                    continue;

                // At this window width, a circular rim whose ends and middle fit cannot take the long way around the cylinder.
                var holdsStrip = true;
                var wallOrigin = new RoundedVector3d(wall.Frame.Origin);
                foreach (var point in points)
                {
                    var offset = new RoundedVector3d(point) - wallOrigin;
                    var height = offset.Dot(otherAxis);
                    var distanceToWall = offset.Cross(otherAxis).ScaledLength() - wall.Radius;
                    holdsStrip &= height.Low >= heights.Min - reach && height.High <= heights.Max + reach && distanceToWall.High <= reach;
                }
                foreach (var end in rulingEnds)
                    holdsStrip &= ((new RoundedVector3d(end) - wallOrigin).Cross(otherAxis).ScaledLength() - wall.Radius).Magnitude <= reach;
                if (!holdsStrip)
                    continue;

                var depth = Math.Min(100 * reach, .5 * wall.Radius);
                var middle = own.Frame.Origin.Along(ownAxis, new ParameterInterval(bottom, top).Midpoint);
                var pointInsideWall = middle.Along(towards, own.Radius + depth);
                if (!pointInsideWall.IsFinite)
                    continue;
                witness = pointInsideWall;
                return true;
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            // A failed optional strip proof leaves the face to ordinary classification.
        }
        return false;
    }

    private static CylinderFaceLabel? ReadCylinderStripLabel(BrepFace face) =>
        face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null ||
        face.ScrewSweepDefinition is not null ? null : face.SurfaceLabel switch
        {
            CylinderFaceLabel { Radius: > 0 and < double.PositiveInfinity } cylinder when cylinder.Frame.IsValid() => cylinder,
            ConeFaceLabel { HalfAngleRadians: 0, RadiusAtOrigin: > 0 and < double.PositiveInfinity } cone when cone.Frame.IsValid() =>
                new(cone.Frame, cone.RadiusAtOrigin),
            _ => null,
        };

    private static bool CertifyCylinderStripCarrier(BrepFace face, CylinderFaceLabel cylinder, double reach,
        CancellationToken cancellationToken) =>
        // ReadCylinderChart already requires equal axial weight pairs. Stored spline weights are finite and positive.
        ReadCylinderChart(face.NurbsForm) is { } chart &&
        TryReadSectionCylinder(chart.Surface, chart.Domain.V, cylinder, reach, out _, out _) &&
        chart.Surface.IsWithinStripSupport(chart.Domain, new CylinderSurface3d(cylinder.Frame, cylinder.Radius), 0,
            CylinderStripProofReach(cylinder.Radius), cancellationToken);

    private static double CylinderStripProofReach(double radius) => Math.Min(CylinderStripRelativeReach * radius, DefaultTolerance / 256);

    private bool ReadParallelCylinderStripBoundary(BrepLoop loop, CylinderFaceLabel cylinder, Span<Point3d> points,
        Span<Point3d> rulingEnds, CancellationToken cancellationToken)
    {
        var rulingCount = 0;
        Span<int> rulingIndices = stackalloc int[2];
        Span<bool> rimDirections = stackalloc bool[loop.TrimCount];
        BrepVertexId firstVertex = default, lastVertex = default;
        var proofReach = CylinderStripProofReach(cylinder.Radius);
        for (var i = 0; i < loop.TrimCount; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id)
                return false;
            var edge = GetEdge(id);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
                !(edge.Interval.Length is > 0 and < double.PositiveInfinity) ||
                edge.Curve is not Circle3d && (edge.Interval.Min < edge.Curve.DomainStart || edge.Interval.Max > edge.Curve.DomainEnd))
                return false;
            var (from, to) = trim.IsReversed ? (end, start) : (start, end);
            if (i == 0)
                firstVertex = from;
            else if (from != lastVertex)
                return false;
            lastVertex = to;
            var a = GetVertex(start).Point;
            var b = GetVertex(end).Point;
            var spatialStart = edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right);
            var spatialEnd = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            if (!(a.IsFinite && b.IsFinite &&
                  (new RoundedVector3d(spatialStart) - new RoundedVector3d(a)).ScaledLength().High <= proofReach &&
                  (new RoundedVector3d(spatialEnd) - new RoundedVector3d(b)).ScaledLength().High <= proofReach) ||
                !OnCylinder(a) || !OnCylinder(b))
                return false;

            var form = BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval);
            var ruling = form is not null && IsCylinderStripRuling(form, spatialStart, spatialEnd, cylinder.Frame.ZAxis, proofReach);
            Point3d middle;
            if (ruling)
            {
                if (rulingCount == rulingIndices.Length)
                    return false;
                rulingIndices[rulingCount] = i;
                rulingEnds[2 * rulingCount] = a;
                rulingEnds[2 * rulingCount + 1] = b;
                rulingCount++;
                middle = a.Midpoint(b);
            }
            else
            {
                if (!TryGetCylinderStripRimMiddle(edge, form, spatialStart, cylinder, proofReach, out middle,
                        out var isReversed, cancellationToken))
                    return false;
                rimDirections[i] = isReversed ^ trim.IsReversed;
            }
            if (!middle.IsFinite || !OnCylinder(middle))
                return false;
            (points[i * 3], points[i * 3 + 1], points[i * 3 + 2]) = trim.IsReversed ? (b, a, middle) : (a, b, middle);

            bool OnCylinder(Point3d point) => Math.Abs(CylinderStripRadius(cylinder, point) - cylinder.Radius) <= CylinderStripParallel * cylinder.Radius;
        }
        if (rulingCount != rulingIndices.Length || firstVertex != lastVertex)
            return false;

        var axis = new RoundedVector3d(cylinder.Frame.ZAxis);
        axis /= axis.ScaledLength();
        if (!IsCylinderStripRimChain(points, rimDirections, rulingIndices[0], rulingIndices[1], axis, proofReach, out var first) ||
            !IsCylinderStripRimChain(points, rimDirections, rulingIndices[1], rulingIndices[0], axis, proofReach, out var second))
            return false;
        var heightDifference = (second - first).Dot(axis);
        return heightDifference.Low > proofReach || heightDifference.High < -proofReach;
    }

    private static bool IsCylinderStripRimChain(ReadOnlySpan<Point3d> points, ReadOnlySpan<bool> directions, int before, int after,
        RoundedVector3d axis, double reach, out RoundedVector3d start)
    {
        start = default;
        var first = (before + 1) % directions.Length;
        if (first == after)
            return false;
        start = new(points[first * 3]);
        var reversed = directions[first];
        for (var i = first; i != after; i = (i + 1) % directions.Length)
        {
            if (directions[i] != reversed)
                return false;
            foreach (var point in points.Slice(i * 3, 3))
                if (!((new RoundedVector3d(point) - start).Dot(axis).Magnitude <= reach))
                    return false;
        }
        // A rim must span two different rulings. A chain that returns to its first point is a slit or has wound around the cylinder.
        var last = (after + directions.Length - 1) % directions.Length;
        return (new RoundedVector3d(points[last * 3 + 1]) - start).Cross(axis).ScaledLength().Low > reach;
    }

    private static bool IsCylinderStripRuling(BSplineCurve form, Point3d start, Point3d end, Vector3d axis, double reach)
    {
        var origin = new RoundedVector3d(start);
        var chord = new RoundedVector3d(end) - origin;
        var length = chord.ScaledLength();
        if (!(length.Low > 0 && length.IsFinite) ||
            !(chord.Cross(new RoundedVector3d(axis)).ScaledLength().High <= length.TightMultiply(CylinderStripParallel).Low))
            return false;
        var along = chord / length;
        foreach (var point in form.ControlPoints)
        {
            var offset = new RoundedVector3d(point) - origin;
            var station = offset.Dot(along);
            if (!(offset.Cross(along).ScaledLength().High <= reach && station.Low >= -reach && station.High <= length.Low + reach))
                return false;
        }
        return true;
    }

    private static bool TryGetCylinderStripRimMiddle(BrepEdge edge, BSplineCurve? form, Point3d start, CylinderFaceLabel cylinder,
        double reach, out Point3d middle, out bool isReversed, CancellationToken cancellationToken)
    {
        middle = default;
        isReversed = false;
        var frame = cylinder.Frame;
        var circleFrame = frame.Translate(frame.ZAxis.Scale(CylinderStripHeight(cylinder, start)));
        if (form is not null)
        {
            var rim = new Circle3d(circleFrame, cylinder.Radius);
            if (ConicSectionForm.FromSpline(rim, form) is not { } conic)
                return false;
            var normal = new RoundedVector3d(frame.ZAxis);
            var origin = new RoundedVector3d(circleFrame.Origin);
            foreach (var control in form.ControlPoints)
                if (!((new RoundedVector3d(control) - origin).Dot(normal).Magnitude <= reach))
                    return false;
            // A constant second direction lets the centered Bernstein certificate bound the entire active curve.
            var profile = BSplineSurface.CreateParameterizedExtrusion(form, default, new(0, 1));
            if (!profile.IsWithinStripSupport(profile.ActiveSurfaceBounds,
                    new CylinderSurface3d(cylinder.Frame, cylinder.Radius), 0, reach, cancellationToken))
                return false;
            // The gap proof needs the angular midpoint, even when the active spline runs at uneven speed.
            middle = rim.Evaluate(conic.Angles.Midpoint);
            isReversed = conic.IsReversed;
            return true;
        }
        var circle = edge.Curve switch
        {
            Circle3d direct => direct,
            CircularArc3d arc => arc.Circle,
            _ => (Circle3d?)null,
        };
        if (circle is not { } section || edge.Interval.Length > Math.Tau ||
            !(section.Center.OffsetFrom(circleFrame.Origin).Length + Math.Abs(section.Radius - cylinder.Radius) +
              section.Frame.ZAxis.Cross(frame.ZAxis).Length * cylinder.Radius <= reach))
            return false;
        middle = section.Evaluate(edge.Interval.Midpoint);
        isReversed = section.Frame.ZAxis.Dot(frame.ZAxis) < 0;
        return true;
    }

    private bool TryGetCylinderStripHeights(BrepFace face, CylinderFaceLabel cylinder, out ParameterInterval heights,
        CancellationToken cancellationToken)
    {
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        var origin = new RoundedVector3d(cylinder.Frame.Origin);
        var axis = new RoundedVector3d(cylinder.Frame.ZAxis);
        axis /= axis.ScaledLength();
        foreach (var id in face.Loops)
        foreach (var trim in GetLoop(id).Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(trim.Edge);
            Include(edge.StartVertex);
            Include(edge.EndVertex);
        }
        heights = default;
        if (!(high > low && double.IsFinite(high - low)))
            return false;
        heights = new(low, high);
        return true;

        void Include(BrepVertexId? id)
        {
            if (id is not { } vertex)
                return;
            var height = (new RoundedVector3d(GetVertex(vertex).Point) - origin).Dot(axis);
            low = Math.Min(low, height.High);
            high = Math.Max(high, height.Low);
        }
    }

    private static double CylinderStripHeight(CylinderFaceLabel cylinder, Point3d point) =>
        point.OffsetFrom(cylinder.Frame.Origin).Dot(cylinder.Frame.ZAxis);

    private static double CylinderStripRadius(CylinderFaceLabel cylinder, Point3d point) =>
        point.OffsetFrom(cylinder.Frame.Origin).Cross(cylinder.Frame.ZAxis).Length;
}
