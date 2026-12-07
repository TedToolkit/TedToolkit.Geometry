// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the nested rim contact rule in SolidCore's geom/geom_utility/p1.rs
// and its shared edge placement in topology/proto_topology/p3.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record NestedCircularCap(BrepFaceId Face, BrepEdgeId Rim, BrepVertexId Seam,
        PlanarSurface3d Chart, Circle3d Circle, double Roundoff);

    private sealed record NestedCircularSolid(NestedCircularCap Bottom, NestedCircularCap Top, BrepFaceUse[] Exterior);

    // The result-only route keeps the two rims at their authored positions. A single shared
    // vertex represents the contact instead of cutting both rims around a lens in the tolerance band.
    internal static Brep? TryUnionNestedCircularCapContact(Brep first, Brep second, double tolerance,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (first._faces.Length != 3 || second._faces.Length != 3 || !(tolerance > 0 && double.IsFinite(tolerance)))
            return null;
        var (frustum, boss) = first._faces.Any(face => face.SurfaceLabel is ConeFaceLabel)
            ? (first, second) : (second, first);
        try
        {
            if (ReadNestedCircularSolid(frustum, conical: true, tolerance, cancellationToken) is not { } lower ||
                ReadNestedCircularSolid(boss, conical: false, tolerance, cancellationToken) is not { } upper)
                return null;
            var outer = lower.Top;
            var inner = upper.Bottom;
            if (outer.Circle.Center.Z != inner.Circle.Center.Z || !(inner.Circle.Radius < outer.Circle.Radius) ||
                !inner.Circle.Center.OffsetFrom(outer.Circle.Center).TryGetLengthAndDirection(out var distance, out var radial) ||
                !(distance > 0 && double.IsFinite(distance)))
                return null;
            var radiusDifference = outer.Circle.Radius - inner.Circle.Radius;
            var overlapFromInside = distance - radiusDifference;
            var size = Math.Max(outer.Circle.Center.MaximumMagnitude, inner.Circle.Center.MaximumMagnitude) + outer.Circle.Radius;
            // For positive overlap e and R - r >= r, the common chord is at most 2e
            // from the inner circle's tip, so its transverse reach is at most 2 sqrt(r * e).
            // The general contact rule also covers nearly concentric rims with distant crossings.
            if (!(radiusDifference >= inner.Circle.Radius && size * CertifiedGeometry.Gamma(32) <= tolerance / 64) ||
                !(overlapFromInside < outer.Circle.Radius + inner.Circle.Radius - distance) ||
                CoincidenceTolerance.IsWithinContact(radiusDifference + distance, tolerance, size) ||
                !CoincidenceTolerance.IsWithinContact(Math.Abs(overlapFromInside), tolerance, size))
                return null;

            var outerTouch = outer.Circle.Center.Along(radial, outer.Circle.Radius);
            var innerTouch = inner.Circle.Center.Along(radial, inner.Circle.Radius);
            var seam = frustum.GetVertex(outer.Seam);
            // This route uses a contact at the existing frustum seam. The boss keeps its own seam,
            // and one exact parameter split adds the radial contact to its bottom rim.
            if (seam.Point.OffsetFrom(outerTouch).Length > outer.Roundoff ||
                FindInteriorRimParameter(boss.GetEdge(inner.Rim), innerTouch, inner.Roundoff) is not { } parameter)
                return null;
            var outerRim = frustum.GetEdge(outer.Rim);
            var innerRim = boss.GetEdge(inner.Rim);
            var outerStart = outerRim.Curve.Evaluate(outerRim.Interval.Min);
            var outerEnd = outerRim.Curve.Evaluate(outerRim.Interval.Max, SplineKnotSide.Left);
            var innerPoint = innerRim.Curve.Evaluate(parameter);
            if (outerStart.OffsetFrom(outerTouch).Length > outer.Roundoff ||
                outerEnd.OffsetFrom(outerTouch).Length > outer.Roundoff ||
                innerPoint.OffsetFrom(innerTouch).Length > inner.Roundoff)
                return null;

            var point = outerStart.Midpoint(innerPoint);
            var enclosure = new RoundedVector3d(point);
            var reach = Math.Max((enclosure - new RoundedVector3d(outerStart)).ScaledLength().High,
                Math.Max((enclosure - new RoundedVector3d(outerEnd)).ScaledLength().High,
                    (enclosure - new RoundedVector3d(innerPoint)).ScaledLength().High));
            // The shared angular seam can acquire independent roundoff in the two chart lifts.
            // The endpoint validator uses half the stored vertex tolerance for an exact edge.
            var chartReach = ((RoundedInterval)outer.Roundoff).TightAdd(inner.Roundoff).High;
            var vertexTolerance = Math.BitIncrement(2 * Math.Max(reach, chartReach));
            if (!point.IsFinite || !CoincidenceTolerance.IsWithinContact(vertexTolerance, tolerance, size))
                return null;
            var touchVertex = new BrepVertexId(boss._vertices.Length);
            var (splitBoss, _) = boss.ApplyBoundarySplits([.. boss._vertices, new BrepVertex(innerPoint)],
                new() { [inner.Rim] = [(parameter, touchVertex)] }, cancellationToken, preserveMatchedTrimParameters: true);
            return AssembleNestedCircularCapContact(frustum, lower, splitBoss, upper, touchVertex,
                seam with { Point = point, Tolerance = vertexTolerance }, tolerance, cancellationToken);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static NestedCircularSolid? ReadNestedCircularSolid(Brep body, bool conical, double tolerance,
        CancellationToken cancellationToken)
    {
        if (body._faces.Length != 3 || body._edges.Length != 3 || body._vertices.Length != 2 ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) ||
            body._vertices.Any(vertex => vertex.Tolerance != 0 || vertex.MassAttribute.HasValue) ||
            body._edges.Any(edge => edge.Tolerance != 0 || edge.MassAttribute.HasValue))
            return null;
        var sides = ReadMaterialSides(body);
        if (sides.Any(side => side is null))
            return null;
        var exterior = Array.ConvertAll(sides, side =>
        {
            var material = side.GetValueOrDefault();
            return material with { IsReversed = !material.IsReversed };
        });
        var wallIndex = Array.FindIndex(body._faces, face => face.SurfaceLabel is CylinderFaceLabel or ConeFaceLabel);
        if (wallIndex < 0)
            return null;
        var wallId = new BrepFaceId(wallIndex);
        var wall = body.GetFace(wallId);
        (Frame3d axis, double baseRadius, double slope) = wall.SurfaceLabel switch
        {
            ConeFaceLabel { HalfAngleRadians: < 0 } cone when conical =>
                (cone.Frame, cone.RadiusAtOrigin, Math.Tan(cone.HalfAngleRadians)),
            CylinderFaceLabel cylinder when !conical => (cylinder.Frame, cylinder.Radius, 0d),
            _ => (default, 0d, double.NaN),
        };
        if (!(baseRadius > 0 && double.IsFinite(baseRadius) && double.IsFinite(slope)) ||
            axis.XAxis.Z != 0 || axis.YAxis.Z != 0 || !(axis.ZAxis.Z > 0) ||
            !Frame3d.TryCreateOrthonormal(default, axis.XAxis, axis.YAxis, out var localFrame) ||
            !((new RoundedVector3d(axis.XAxis) - new RoundedVector3d(localFrame.XAxis)).ScaledLength().High <= CertifiedGeometry.Gamma(32)) ||
            !((new RoundedVector3d(axis.YAxis) - new RoundedVector3d(localFrame.YAxis)).ScaledLength().High <= CertifiedGeometry.Gamma(32)) ||
            wall.Loops is not [var wallLoopId] || wall.ProceduralBlend is not null || wall.ProceduralSweep is not null ||
            wall.DraftedSurface is not null || !ReferenceEquals(wall.Surface, wall.NurbsForm) ||
            wall.Surface is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2, Weights.IsEmpty: false } form ||
            form.KnotsV is not [var v0, var v1, var v2, var v3] || v0 != v1 || v2 != v3 || !(v2 > v1))
            return null;
        // The clamped degree-one cross-section interpolates corresponding points of its
        // two certified circular rows. Equal weights make the interpolation affine in space.
        for (var i = 0; i < form.Weights.Length; i += 2)
            if (!(form.Weights[i] > 0) || form.Weights[i] != form.Weights[i + 1])
                return null;
        var wallLoop = body.GetLoop(wallLoopId);
        if (wallLoop.TrimCount != 4 || wallLoop.GetTrim(0).Edge is not { } bottomRim ||
            wallLoop.GetTrim(2).Edge is not { } topRim || topRim == bottomRim ||
            wallLoop.GetTrim(1).Edge is not { } seamEdge || seamEdge == bottomRim || seamEdge == topRim ||
            wallLoop.GetTrim(3).Edge != seamEdge || !IsAffineBooleanEdge(body.GetEdge(seamEdge).Curve))
            return null;

        var domain = form.ActiveSurfaceBounds;
        ReadOnlySpan<Point3d> corners = [new(domain.Min.X, domain.Min.Y, 0), new(domain.Max.X, domain.Min.Y, 0),
            new(domain.Max.X, domain.Max.Y, 0), new(domain.Min.X, domain.Max.Y, 0)];
        for (var i = 0; i < corners.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = wallLoop.GetTrim(i);
            var edge = body.GetEdge(trim.Edge!.Value);
            if (!edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, edge.Interval) is not { } line ||
                !IsAffineBooleanEdge(line) ||
                line.ControlPoints[trim.IsReversed ? 1 : 0] != corners[i] ||
                line.ControlPoints[trim.IsReversed ? 0 : 1] != corners[(i + 1) % corners.Length])
                return null;
        }

        if (ReadEnd(bottomRim, atBottom: true) is not { } bottomCap || ReadEnd(topRim, atBottom: false) is not { } topCap ||
            !(bottomCap.Circle.Center.Z < topCap.Circle.Center.Z) ||
            (conical ? !(bottomCap.Circle.Radius > topCap.Circle.Radius) : bottomCap.Circle.Radius != topCap.Circle.Radius))
            return null;
        var meridian = body.GetEdge(seamEdge);
        if (!(meridian.StartVertex == bottomCap.Seam && meridian.EndVertex == topCap.Seam ||
              meridian.StartVertex == topCap.Seam && meridian.EndVertex == bottomCap.Seam))
            return null;
        var startsAtBottom = meridian.StartVertex == bottomCap.Seam;
        var startCap = startsAtBottom ? bottomCap : topCap;
        var endCap = startsAtBottom ? topCap : bottomCap;
        if (meridian.Curve.Evaluate(meridian.Interval.Min).OffsetFrom(body.GetVertex(startCap.Seam).Point).Length > startCap.Roundoff ||
            meridian.Curve.Evaluate(meridian.Interval.Max, SplineKnotSide.Left).OffsetFrom(body.GetVertex(endCap.Seam).Point).Length > endCap.Roundoff)
            return null;
        return new(bottomCap, topCap, exterior);

        NestedCircularCap? ReadEnd(BrepEdgeId id, bool atBottom)
        {
            var rim = body.GetEdge(id);
            if (rim.StartVertex is not { } vertex || rim.EndVertex != vertex ||
                rim.Curve is not BSplineCurve { Degree: 2, Weights.IsEmpty: false } spatial ||
                !rim.Interval.HasSameBounds(spatial.DomainStart, spatial.DomainEnd) ||
                !rim.Interval.HasSameBounds(form.DomainU.Start, form.DomainU.End))
                return null;
            var radial = body.GetRadialEdgeUses(id);
            if (radial is not [var first, var second] || first.Face == second.Face ||
                first.Face != wallId && second.Face != wallId)
                return null;
            var capUse = first.Face == wallId ? second : first;
            var face = body.GetFace(capUse.Face);
            if (face.Loops is not [var capLoopId] || capUse.LoopIndex != 0 || capUse.TrimIndex != 0 ||
                face.SurfaceLabel is not null || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.DraftedSurface is not null || !ReferenceEquals(face.Surface, face.NurbsForm) ||
                face.Surface is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true })
                return null;
            var capLoop = body.GetLoop(capLoopId);
            var chartDomain = face.Surface.ActiveSurfaceBounds;
            var radius = chartDomain.Max.X;
            if (capLoop.TrimCount != 1 || !(radius > Line3d.EffectiveZero && double.IsFinite(radius)) ||
                chartDomain != new Bounds2d(-radius, -radius, radius, radius))
                return null;
            var ring = form.CreateIsoCurveAtV(atBottom ? domain.Min.Y : domain.Max.Y);
            if (!spatial.Knots.SequenceEqual(ring.Knots) || !spatial.ControlPoints.SequenceEqual(ring.ControlPoints) ||
                !spatial.Weights.SequenceEqual(ring.Weights))
                return null;
            var center = new Point3d(axis.Origin.X, axis.Origin.Y, spatial.ControlPoints[0].Z);
            if (!Frame3d.TryReadOrthonormalAxes(center, localFrame.XAxis, localFrame.YAxis, out var frame))
                return null;
            var circle = new Circle3d(frame, radius);
            var limit = Math.Min(tolerance / 64, radius * CertifiedGeometry.Gamma(256));
            var height = ((RoundedInterval)center.Z).TightSubtract(axis.Origin.Z);
            var predictedRadius = ((RoundedInterval)baseRadius).TightAdd(height.TightMultiply(slope));
            if (!(limit > 0 && double.IsFinite(limit) && predictedRadius.TightSubtract(radius).Magnitude <= limit) ||
                !HasCenteredNestedCapCircle(spatial, circle, limit))
                return null;
            var chart = face.Plane ?? new PlanarSurface3d(center,
                atBottom ? axis.YAxis : axis.XAxis, atBottom ? axis.XAxis : axis.YAxis);
            var normal = chart.AxisU.Cross(chart.AxisV);
            if (normal.X != 0 || normal.Y != 0 || !(atBottom ? normal.Z < 0 : normal.Z > 0) ||
                exterior[capUse.Face.Index].IsReversed || chart.Origin.Z != center.Z ||
                !NestedCapPatchFits(face.Surface, chart, chartDomain, limit))
                return null;
            var capTrim = capLoop.GetTrim(0);
            if (capTrim.Edge != id || !rim.Interval.HasSameBounds(capTrim.ParameterCurve.DomainStart, capTrim.ParameterCurve.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(capTrim.ParameterCurve, rim.Interval) is not { } uv ||
                uv.Degree != spatial.Degree || uv.ControlPoints.Length != spatial.ControlPoints.Length ||
                !uv.Knots.SequenceEqual(spatial.Knots) || !uv.Weights.SequenceEqual(spatial.Weights))
                return null;
            for (var i = 0; i < uv.ControlPoints.Length; i++)
            {
                var point = uv.ControlPoints[i];
                if (point.Z != 0 || !NestedCapControlFits(chart, point.X, point.Y, spatial.ControlPoints[i], limit))
                    return null;
            }
            var seamPoint = body.GetVertex(vertex).Point;
            if ((new RoundedVector3d(seamPoint) - new RoundedVector3d(spatial.ControlPoints[0])).ScaledLength().High > limit ||
                (new RoundedVector3d(seamPoint) - new RoundedVector3d(spatial.ControlPoints[^1])).ScaledLength().High > limit)
                return null;
            return new(capUse.Face, id, vertex, chart, circle, limit);
        }
    }

    private static bool HasCenteredNestedCapCircle(BSplineCurve rim, Circle3d circle, double limit)
    {
        if (rim.Knots is not [var a, var a1, var a2, var b, var b1, var c, var c1, var d, var d1, var e, var e1, var e2] ||
            a != a1 || a != a2 || b != b1 || c != c1 || d != d1 || e != e1 || e != e2 ||
            !(a < b && b < c && c < d && d < e) ||
            rim.ControlPoints[0] != rim.ControlPoints[^1])
            return false;
        var weight = rim.Weights[0];
        if (!(weight > 0 && double.IsFinite(weight)))
            return false;
        var x = circle.Frame.XAxis;
        var y = circle.Frame.YAxis;
        ReadOnlySpan<Vector3d> directions = [x, y, x.Scale(-1), y.Scale(-1)];
        for (var i = 0; i < rim.ControlPoints.Length; i++)
        {
            var quarter = i / 2 % directions.Length;
            var endpoint = (i & 1) == 0;
            var expectedWeight = endpoint ? 1 : Math.Sqrt(.5);
            if (!(((RoundedInterval)rim.Weights[i]).TightDivide(weight).TightSubtract(expectedWeight).Magnitude <= CertifiedGeometry.Gamma(32)))
                return false;
            var point = rim.ControlPoints[i];
            var center = circle.Center;
            var centered = point.OffsetFrom(center);
            if (!centered.IsFinite ||
                !ExactVectorAlignment.HasExactOffset(center.X, point.X, centered.X) ||
                !ExactVectorAlignment.HasExactOffset(center.Y, point.Y, centered.Y) ||
                !ExactVectorAlignment.HasExactOffset(center.Z, point.Z, centered.Z) || centered.Z != 0)
                return false;
            var direction = new RoundedVector3d(directions[quarter]);
            if (!endpoint)
                direction += new RoundedVector3d(directions[(quarter + 1) % directions.Length]);
            // Compare Cartesian quarter controls only after certifying exact centering.
            // The full radial and planar residual depends on the radius, not the world origin.
            if (!((new RoundedVector3d(centered) - direction * circle.Radius).ScaledLength().High <= limit))
                return false;
        }
        return true;
    }

    private static Brep? AssembleNestedCircularCapContact(Brep frustum, NestedCircularSolid lower, Brep boss,
        NestedCircularSolid upper, BrepVertexId bossTouch, BrepVertex touch, double tolerance, CancellationToken cancellationToken)
    {
        var outer = lower.Top;
        var inner = upper.Bottom;
        var cap = frustum.GetFace(outer.Face);
        var capLoopId = cap.Loops[0];
        var outerLoop = frustum.GetLoop(capLoopId);
        var bossLoop = boss.GetLoop(boss.GetFace(inner.Face).Loops[0]);
        if (bossLoop.TrimCount != 2)
            return null;
        var touchStart = -1;
        for (var i = 0; i < bossLoop.TrimCount; i++)
        {
            var trim = bossLoop.GetTrim(i);
            if (trim.Edge is not { } id)
                return null;
            var edge = boss.GetEdge(id);
            if ((trim.IsReversed ? edge.EndVertex : edge.StartVertex) == bossTouch)
                touchStart = i;
        }
        if (touchStart < 0)
            return null;

        var covering = cap.Surface.ActiveSurfaceBounds;
        var outerTrim = outerLoop.GetTrim(0);
        var outerRim = frustum.GetEdge(outer.Rim);
        if (outerRim.Curve is not BSplineCurve exteriorCurve || outerTrim.ParameterCurve is not BSplineCurve exteriorParameters ||
            !IncludeProvedNestedCapTrim(exteriorCurve, exteriorParameters, outer, ref covering))
            return null;

        var connection = new BrepTrim[bossLoop.TrimCount];
        var openingEdges = new BrepEdge[connection.Length];
        for (var i = 0; i < connection.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = bossLoop.GetTrim((touchStart + i) % bossLoop.TrimCount);
            var id = trim.Edge!.Value;
            var edge = openingEdges[i] = boss.GetEdge(id);
            if (SurfaceParameterCurves.OnPlane(outer.Chart, edge.Curve, edge.Interval) is not ICurve3d projection ||
                BrepCurveGeometry.ReadExactAffineSpline(projection, edge.Interval) is not { } parameters)
                return null;
            foreach (var point in parameters.ControlPoints)
                covering = covering.Include(new Point2d(point.X, point.Y));
            connection[i] = trim with { Edge = MapEdge(id), ParameterCurve = parameters };
        }
        if (ReadLoopOrientation(new(connection), FaceUvRegion.ReadResolution(covering), cancellationToken) != BrepLoopOrientation.Clockwise)
            return null;
        var patch = outer.Chart.CreatePatch(covering);
        // The aligned trim controls bound the lift to the affine chart. The four
        // patch corners bound the additional bilinear deviation throughout that chart.
        if (!NestedCapPatchFits(patch, outer.Chart, covering, outer.Roundoff) ||
            !(((RoundedInterval)outer.Roundoff).TightAdd(outer.Roundoff).High <= tolerance))
            return null;
        for (var i = 0; i < openingEdges.Length; i++)
        {
            var edge = openingEdges[i];
            if (!edge.Curve.TryBoundLiftGap(connection[i].ParameterCurve, patch, out var gap, edge.Interval,
                    resolution: tolerance / 4, sufficientBound: tolerance, cancellationToken: cancellationToken) || gap > tolerance)
                return null;
        }

        var vertices = frustum._vertices.ToList();
        vertices[outer.Seam.Index] = touch;
        vertices.AddRange(boss._vertices.AsSpan(0, bossTouch.Index).ToArray());
        var edges = frustum._edges.ToList();
        foreach (var edge in boss._edges)
            edges.Add(edge with { StartVertex = MapVertex(edge.StartVertex), EndVertex = MapVertex(edge.EndVertex) });
        var loops = frustum._loops.ToList();
        loops[capLoopId.Index] = new([outerTrim, .. connection]);
        var faces = frustum._faces.ToList();
        faces[outer.Face.Index] = (cap.Plane is { } plane
            ? new BrepFace(plane, covering, [capLoopId], cap.FirstSideIsReversed, cap.MassAttribute)
            : new BrepFace(patch, [capLoopId], cap.FirstSideIsReversed, cap.MassAttribute, covering)).WithTolerance(cap.Tolerance);
        var exterior = lower.Exterior.ToList();
        foreach (var side in upper.Exterior)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (side.Face == inner.Face)
                continue;
            var face = boss.GetFace(side.Face);
            var mapped = new BrepLoopId[face.Loops.Length];
            for (var i = 0; i < mapped.Length; i++)
            {
                var loop = boss.GetLoop(face.Loops[i]);
                var trims = new BrepTrim[loop.TrimCount];
                for (var j = 0; j < trims.Length; j++)
                {
                    var trim = loop.GetTrim(j);
                    trims[j] = trim with { Edge = trim.Edge is { } id ? MapEdge(id) : null,
                        SingularVertex = MapVertex(trim.SingularVertex) };
                }
                mapped[i] = new(loops.Count);
                loops.Add(new(trims, MapVertex(loop.Vertex)));
            }
            exterior.Add(side with { Face = new(faces.Count) });
            faces.Add(face.WithLoops(mapped));
        }
        var boundary = new Brep([.. vertices], [.. edges], [.. loops], [.. faces],
            [new(new(0), [.. exterior])], [new(true, [new(0)])], tolerance);
        var result = BrepStitcher.AssembleSelectedBoundary(boundary, cancellationToken);
        return result.IsManifoldSolid && result.GetMaterialCensus() == (1, 0) &&
            result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ? result : null;

        BrepEdgeId MapEdge(BrepEdgeId id) => new(frustum._edges.Length + id.Index);
        BrepVertexId? MapVertex(BrepVertexId? id) => id is not { } vertex ? null :
            vertex == bossTouch ? outer.Seam : new BrepVertexId(frustum._vertices.Length + vertex.Index);
    }

    private static bool IncludeProvedNestedCapTrim(BSplineCurve spatial, BSplineCurve parameters, NestedCircularCap cap,
        ref Bounds2d covering)
    {
        if (parameters.Degree != spatial.Degree || parameters.ControlPoints.Length != spatial.ControlPoints.Length ||
            spatial.Weights.IsEmpty || !parameters.Knots.SequenceEqual(spatial.Knots) || !parameters.Weights.SequenceEqual(spatial.Weights))
            return false;
        for (var i = 0; i < parameters.ControlPoints.Length; i++)
        {
            var p = parameters.ControlPoints[i];
            var weight = spatial.Weights[i];
            if (!(weight > 0 && double.IsFinite(weight)) || !p.IsFinite || p.Z != 0 ||
                !NestedCapControlFits(cap.Chart, p.X, p.Y, spatial.ControlPoints[i], cap.Roundoff))
                return false;
            covering = covering.Include(new Point2d(p.X, p.Y));
        }
        // The shared positive rational basis expresses both the UV hull and
        // its lifted residual as convex combinations, including both knot limits.
        return true;
    }

    private static bool NestedCapPatchFits(BSplineSurface patch, PlanarSurface3d chart, Bounds2d domain, double limit)
    {
        for (var i = 0; i < patch.ControlPoints.Length; i++)
        {
            var u = i < 2 ? domain.Min.X : domain.Max.X;
            var v = (i & 1) == 0 ? domain.Min.Y : domain.Max.Y;
            if (!NestedCapControlFits(chart, u, v, patch.ControlPoints[i], limit))
                return false;
        }
        return true;
    }

    private static bool NestedCapControlFits(PlanarSurface3d chart, double u, double v, Point3d point, double limit)
    {
        var local = new RoundedVector3d(((RoundedInterval)point.X).TightSubtract(chart.Origin.X),
            ((RoundedInterval)point.Y).TightSubtract(chart.Origin.Y), ((RoundedInterval)point.Z).TightSubtract(chart.Origin.Z));
        var error = local - new RoundedVector3d(chart.AxisU) * u - new RoundedVector3d(chart.AxisV) * v;
        return error.ScaledLength().High <= limit;
    }
}
