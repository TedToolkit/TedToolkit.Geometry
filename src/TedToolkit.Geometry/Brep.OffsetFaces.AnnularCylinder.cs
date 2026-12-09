// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the local cylindrical support move and inward room check in SolidCore gallery #3283.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryOffsetAnnularCylinderWall(BrepFaceId selected, double distance, double tolerance,
        CancellationToken cancellationToken, SupportOffsetLineage? lineage)
    {
        var reach = Math.Min(Tolerance, tolerance) / 32;
        if (_faces.Length != 4 || _edges.Length != 6 || _vertices.Length != 4 || _loops.Length != 6 ||
            GetFace(selected).SurfaceLabel is not CylinderFaceLabel outer || !(reach > 0))
            return null;
        if (ReadAnnularTube(selected, outer, reach, cancellationToken) is not { } supports)
            return null;

        var (tube, innerRadius) = supports;
        var moving = tube.Walls[0];
        var radius = outer.Radius + distance;
        var room = ((RoundedInterval)radius).TightSubtract(innerRadius).Low;
        if (!(room > 8 * reach))
            throw new InvalidOperationException("The displaced outer wall leaves no certified annular material.");
        if (radius == outer.Radius || !double.IsFinite(radius))
            throw new ArithmeticException("The cylindrical displacement cannot be resolved.");

        var change = CreateRadialScale(outer.Frame, radius / outer.Radius);
        var outerFace = GetFace(selected);
        var moved = outerFace.NurbsForm.Transform(change);
        if (!moved.LiesOnAnalyticSupport(new CylinderSurface3d(outer.Frame, radius)))
            throw new ArithmeticException("The displaced surface no longer agrees with its cylindrical support.");
        var faces = _faces.ToArray();
        faces[selected.Index] = new BrepFace(moved, outerFace.Loops.ToArray(), outerFace.FirstSideIsReversed, outerFace.MassAttribute,
            outerFace.ModeledDomain, outer with { Radius = radius }).WithTolerance(outerFace.Tolerance);
        var edges = _edges.ToArray();
        var vertices = _vertices.ToArray();
        var loops = _loops.ToArray();
        var changed = new[] { moving.Band.Seam, moving.Band.ContactRim.Edge, moving.Band.FarRim.Edge };
        foreach (var edgeId in changed)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var previous = GetEdge(edgeId);
            var curve = MapCurve(previous.Curve, change);
            var label = MapEdgeLabel(previous.CurveLabel, change);
            if (previous.CurveLabel is Circle3d && (label is not Circle3d circle ||
                !HomogeneousBSplineCurve.MatchesConic(curve, circle.Frame, circle.Radius, circle.Radius)))
                throw new NotSupportedException("The displaced circular edge cannot retain its authored support.");
            edges[edgeId.Index] = (previous with { Curve = curve, CurveLabel = label })
                .WithNativeCarrier(previous.IsNativeBareLine, MapNativeLineBasis(previous.NativeLineBasis, change));
        }
        var seam = GetEdge(moving.Band.Seam);
        MoveVertex(seam.StartVertex!.Value);
        MoveVertex(seam.EndVertex!.Value);

        MoveCapRim(tube.Lower.Face, moving.Band.ContactRim.Edge);
        MoveCapRim(tube.Upper.Face, moving.Band.FarRim.Edge);
        var result = new Brep(vertices, edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: tolerance);
        if (!result.ProveAnnularWallLifts(selected, reach, cancellationToken) ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            throw new InvalidOperationException("The displaced annular boundary did not pass its paired trim checks.");

        lineage?.Set(Enumerable.Range(0, _faces.Length).Select(index => new[] { index }).ToArray(),
            Enumerable.Range(0, _edges.Length).Select(index => new[] { index }).ToArray());
        return result;

        void MoveVertex(BrepVertexId id)
        {
            var original = GetVertex(id);
            var point = MapPoint(change, original.Point);
            if (point == original.Point)
                throw new ArithmeticException("The outer rim did not move at the available coordinate precision.");
            vertices[id.Index] = original with { Point = point };
        }

        void MoveCapRim(BrepFaceId cap, BrepEdgeId edge)
        {
            var loop = GetFace(cap).Loops[0];
            var trim = GetLoop(loop).GetTrim(0);
            if (ReadAnnularCapGuide(GetFace(cap), trim, GetEdge(edge), edges[edge.Index], reach) is not { } guide)
                throw new NotSupportedException("The displaced rim cannot be recharted within the stationary cap.");
            loops[loop.Index] = new([trim with { ParameterCurve = guide }], vertex: null);
        }
    }

    private (AxialBody Tube, double InnerRadius)? ReadAnnularTube(BrepFaceId selected, CylinderFaceLabel outer, double reach,
        CancellationToken cancellationToken)
    {
        try
        {
            if (ReadAxialBody(this, null, reach, cancellationToken) is not { Walls: [var moving, var bore] } tube ||
                moving.Face != selected || GetFace(bore.Face).SurfaceLabel is not CylinderFaceLabel held ||
                !ReadAnnularCylinderSupports(tube, outer, held, reach, cancellationToken))
                return null;
            return (tube, held.Radius);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return null;
        }
    }

    private bool ReadAnnularCylinderSupports(AxialBody tube, CylinderFaceLabel outer, CylinderFaceLabel inner, double reach,
        CancellationToken cancellationToken)
    {
        var outside = tube.Walls[0];
        var bore = tube.Walls[1];
        if (!HasAnnularCylinderChart(tube, outside, outer, outward: true) || !HasAnnularCylinderChart(tube, bore, inner, outward: false) ||
            !AxesAgreeForAnnularTube(outer.Frame, inner.Frame, bore.Band.Surface, reach) || !(outer.Radius - inner.Radius > 8 * reach) ||
            GetFace(tube.Lower.Face).Plane is null || GetFace(tube.Upper.Face).Plane is null)
            return false;

        var outerSeam = GetEdge(outside.Band.Seam);
        var innerSeam = GetEdge(bore.Band.Seam);
        BrepVertexId?[] seamEnds = [outerSeam.StartVertex, outerSeam.EndVertex, innerSeam.StartVertex, innerSeam.EndVertex];
        if (seamEnds.Any(id => id is null) || seamEnds.Distinct().Count() != 4 ||
            !UsesAnnularSeamVertices(outside.Band, outerSeam) || !UsesAnnularSeamVertices(bore.Band, innerSeam))
            return false;

        return HoldsCapGuide(tube.Lower.Face, outside.Band.ContactRim.Edge) &&
            HoldsCapGuide(tube.Upper.Face, outside.Band.FarRim.Edge) && ProveAnnularWallLifts(outside.Face, reach, cancellationToken) &&
            CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid;

        bool HoldsCapGuide(BrepFaceId cap, BrepEdgeId rim)
        {
            var face = GetFace(cap);
            var edge = GetEdge(rim);
            return ReadAnnularCapGuide(face, GetLoop(face.Loops[0]).GetTrim(0), edge, edge, reach) is not null;
        }

        bool UsesAnnularSeamVertices(PeriodicBand band, BrepEdge seam)
        {
            var lower = GetEdge(band.ContactRim.Edge).StartVertex;
            var upper = GetEdge(band.FarRim.Edge).StartVertex;
            return lower != upper && (seam.StartVertex == lower && seam.EndVertex == upper ||
                seam.StartVertex == upper && seam.EndVertex == lower);
        }
    }

    private bool HasAnnularCylinderChart(AxialBody tube, AxialBand band, CylinderFaceLabel label, bool outward)
    {
        var face = GetFace(band.Face);
        if (!(label.Radius > 0 && double.IsFinite(label.Radius)) || label.Frame.CheckAxes() != FrameAxisIssues.None ||
            face.DraftedSurface is not null || face.ScrewSweepDefinition is not null || face.NativeScrewProvenance is not null ||
            !face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)) ||
            !IsFullTurn(band.Section(tube.Interval, tube.Interval.Min)) || !IsFullTurn(band.Section(tube.Interval, tube.Interval.Max)))
            return false;

        var bounds = face.Surface.ActiveSurfaceBounds;
        var u = bounds.U.Evaluate(.37);
        var v = bounds.V.Evaluate(.41);
        var radial = face.Surface.Evaluate(u, v).OffsetFrom(label.Frame.Origin);
        radial = radial.Subtract(label.Frame.ZAxis.Scale(radial.Dot(label.Frame.ZAxis)));
        if (!radial.TryNormalizeDirection(out var direction) || !face.Surface.TryEvaluateNormal(u, v, out var normal))
            return false;
        var alignment = normal.Dot(direction) * (ReadOutwardFaceUse(band.Face).IsReversed ? -1 : 1);
        return outward ? alignment > .99 : alignment < -.99;

        bool IsFullTurn(BSplineCurve section)
        {
            var frame = label.Frame;
            var height = section.ControlPoints[0].OffsetFrom(frame.Origin).Dot(frame.ZAxis);
            frame = frame.Translate(frame.ZAxis.Scale(height));
            return ConicSectionForm.FromSpline(new Circle3d(frame, label.Radius), section) is { Angles.Length: >= Math.Tau - 1e-9 };
        }
    }

    private static bool AxesAgreeForAnnularTube(Frame3d outer, Frame3d inner, BSplineSurface bore, double reach)
    {
        var axis = new RoundedVector3d(outer.ZAxis);
        var center = new RoundedVector3d(inner.Origin);
        var originGap = (center - new RoundedVector3d(outer.Origin)).Cross(axis).ScaledLength().High;
        var sine = new RoundedVector3d(inner.ZAxis).Cross(axis).ScaledLength().High;
        var span = 0d;
        foreach (var point in bore.ControlPoints)
            span = Math.Max(span, (new RoundedVector3d(point) - center).ScaledLength().High);
        // The axis separation for the held inner band grows by at most the angular error times its axial reach.
        return ((RoundedInterval)originGap).TightAdd(((RoundedInterval)sine).TightMultiply(span)).High <= reach;
    }

    private static ICurve3d? ReadAnnularCapGuide(BrepFace cap, BrepTrim trim, BrepEdge oldEdge, BrepEdge edge, double reach)
    {
        var interval = edge.Interval;
        if (cap.Plane is not { } plane || cap.ModeledDomain is not { } chart ||
            trim.ParameterCurve is not (BSplineCurve or HomogeneousBSplineCurve2d) ||
            trim.ParameterCurve.DomainStart != interval.Min || trim.ParameterCurve.DomainEnd != interval.Max ||
            BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, interval) is not { } original ||
            BrepCurveGeometry.ReadExactAffineSpline(oldEdge.Curve, interval) is not { } source ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, interval) is not { } displaced ||
            !AnnularBasisMatches(source, original) || !AnnularBasisMatches(source, displaced) ||
            !AnnularHeldKnotsMatch(trim.ParameterCurve, original) || !AnnularHeldKnotsMatch(oldEdge.Curve, source) ||
            !AnnularHeldKnotsMatch(edge.Curve, displaced))
            return null;

        var controls = new HomogeneousPoint2d[source.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var before = AnnularHeldControl(trim.ParameterCurve, original, i);
            var oldSpatial = AnnularHeldControl(oldEdge.Curve, source, i);
            if (before.Z != default || !(AnnularCapControlGap(plane, oldSpatial, before.X, before.Y) <= reach))
                return null;
            var weight = displaced.Weights.IsEmpty ? 1 : displaced.Weights[i];
            var uv = plane.GetParameters(displaced.ControlPoints[i]);
            var numerator = new Vector2d(uv.X * weight, uv.Y * weight);
            var u = ((RoundedInterval)numerator.X).TightDivide(weight);
            var v = ((RoundedInterval)numerator.Y).TightDivide(weight);
            if (!chart.U.Contains(u.Low) || !chart.U.Contains(u.High) || !chart.V.Contains(v.Low) || !chart.V.Contains(v.High) ||
                !(AnnularCapControlGap(plane, AnnularHeldControl(edge.Curve, displaced, i), u, v) <= reach))
                return null;
            controls[i] = new(numerator, weight);
        }
        // On an affine cap, equal positive rational bases enclose the lift gap by the largest control residual.
        return new HomogeneousBSplineCurve2d(original.Degree, controls, original.Knots);
    }

    private static bool AnnularBasisMatches(BSplineCurve first, BSplineCurve second) =>
        first.Degree == second.Degree && first.Knots.SequenceEqual(second.Knots) && first.Weights.SequenceEqual(second.Weights);

    private static bool AnnularHeldKnotsMatch(ICurve3d held, BSplineCurve basis) => held switch
    {
        HomogeneousBSplineCurve spatial => spatial.Knots.SequenceEqual(basis.Knots),
        HomogeneousBSplineCurve2d parameters => parameters.Knots.SequenceEqual(basis.Knots),
        BSplineCurve spline => spline.Knots.SequenceEqual(basis.Knots),
        _ => false,
    };

    private static RoundedVector3d AnnularHeldControl(ICurve3d held, BSplineCurve basis, int index) => held switch
    {
        HomogeneousBSplineCurve spatial => ProjectAnnularControl(spatial.ControlPoints[index]),
        HomogeneousBSplineCurve2d parameters => ProjectAnnularControl(parameters.EmbeddedCurve.ControlPoints[index]),
        _ => new(basis.ControlPoints[index]),
    };

    private static RoundedVector3d ProjectAnnularControl(HomogeneousPoint3d point) => new(
        ((RoundedInterval)point.Numerator.X).TightDivide(point.Weight),
        ((RoundedInterval)point.Numerator.Y).TightDivide(point.Weight),
        ((RoundedInterval)point.Numerator.Z).TightDivide(point.Weight));

    private static double AnnularCapControlGap(PlanarSurface3d cap, RoundedVector3d spatial, RoundedInterval u, RoundedInterval v) =>
        (new RoundedVector3d(cap.Origin) - spatial +
            new RoundedVector3d(cap.AxisU) * u + new RoundedVector3d(cap.AxisV) * v).ScaledLength().High;

    private bool ProveAnnularWallLifts(BrepFaceId wall, double reach, CancellationToken cancellationToken)
    {
        var face = GetFace(wall);
        var surface = face.Surface;
        var bounds = surface.ActiveSurfaceBounds;
        if (surface.KnotsU[0] != bounds.U.Min || surface.KnotsU[^1] != bounds.U.Max ||
            surface.KnotsV[0] != bounds.V.Min || surface.KnotsV[^1] != bounds.V.Max)
            return false;
        var loop = GetLoop(face.Loops[0]);
        for (var i = 0; i < loop.TrimCount; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } edgeId)
                return false;
            var edge = GetEdge(edgeId);
            var interval = edge.Interval;
            if (!TryReadAnnularWallGuide(trim.ParameterCurve, interval, out var start, out var end))
                return false;
            // At a clamped end the fixed basis selects one original row. The other guide coordinate
            // traverses the entire varying axis on the same clock as the held spatial curve.
            BSplineCurve iso;
            bool reverse;
            if (start.X == end.X && (start.X == bounds.U.Min || start.X == bounds.U.Max) && interval == bounds.V &&
                CoversAnnularAxis(start.Y, end.Y, interval))
            {
                iso = surface.CreateIsoCurveAtU(start.X);
                reverse = start.Y > end.Y;
            }
            else if (start.Y == end.Y && (start.Y == bounds.V.Min || start.Y == bounds.V.Max) && interval == bounds.U &&
                CoversAnnularAxis(start.X, end.X, interval))
            {
                iso = surface.CreateIsoCurveAtV(start.Y);
                reverse = start.X > end.X;
            }
            else
                return false;
            if (!BoundAnnularWallPair(edge.Curve, iso, interval, reverse, reach, cancellationToken))
                return false;
        }
        return true;
    }

    private static bool CoversAnnularAxis(double a, double b, ParameterInterval interval) =>
        Math.Min(a, b) == interval.Min && Math.Max(a, b) == interval.Max;

    private static bool TryReadAnnularWallGuide(ICurve3d curve, ParameterInterval interval, out Point2d start, out Point2d end)
    {
        start = end = default;
        if (curve.DomainStart != interval.Min || curve.DomainEnd != interval.Max)
            return false;
        if (curve is BSplineCurve2d { Degree: 1 } guide && guide.ControlPoints is [var first, var last] &&
            guide.Knots[0] == interval.Min && guide.Knots[^1] == interval.Max)
        {
            start = first;
            end = last;
            return true;
        }
        if (curve is not BSplineCurve { Degree: 1, IsClamped: true } spatial || !spatial.Weights.IsEmpty ||
            spatial.ControlPoints is not [var a, var b] || a.Z != 0 || b.Z != 0)
            return false;
        start = new(a.X, a.Y);
        end = new(b.X, b.Y);
        return true;
    }

    private static bool BoundAnnularWallPair(ICurve3d curve, BSplineCurve iso, ParameterInterval interval, bool reverse,
        double reach, CancellationToken cancellationToken)
    {
        if (curve.DomainStart != interval.Min || curve.DomainEnd != interval.Max)
            return false;
        var spatial = curve as BSplineCurve;
        var conversion = 0d;
        if (spatial is null)
        {
            if (curve is not HomogeneousBSplineCurve held || !held.TryToBSplineCurve(out spatial))
                return false;
            for (var i = 0; i < held.ControlPoints.Length; i++)
            {
                var control = held.ControlPoints[i];
                var weight = spatial.Weights.IsEmpty ? 1 : spatial.Weights[i];
                if (!(control.Weight > 0) || control.Weight != weight)
                    return false;
                var error = ProjectAnnularControl(control) - new RoundedVector3d(spatial.ControlPoints[i]);
                conversion = Math.Max(conversion, error.ScaledLength().High);
            }
        }
        // The converted net keeps the same positive basis, so the largest control error bounds its entire curve.
        // Pair the retained knots in their original interval, including exact reflection when the trim decreases.
        return spatial.IsClamped && double.IsFinite(conversion) &&
            spatial.TryBoundCorrespondenceGap(interval, iso, interval, out var gap, reverse, cancellationToken) &&
            ((RoundedInterval)gap).TightAdd(conversion).High <= reach;
    }
}
