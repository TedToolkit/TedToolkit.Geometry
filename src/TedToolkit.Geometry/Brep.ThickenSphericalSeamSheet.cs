// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sphere sheet and kept-rim assembly in SolidCore's offset/offset_executive/p2.rs (#23077).

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryThickenSphericalSeamSheet(double thickness, double? tolerance, CancellationToken cancellationToken)
    {
        var reach = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length, _shells.Length) != (2, 3, 2, 2, 1) ||
            !IsOrientedSheet || !(double.IsFinite(reach) && reach > 0) || !(thickness >= 2 * reach && thickness <= 1e6) ||
            _faces[0].SurfaceLabel is not SphereFaceLabel sphere || _faces[1].SurfaceLabel is not SphereFaceLabel other ||
            sphere != other || !(sphere.Radius > thickness && double.IsFinite(sphere.Radius)) ||
            _faces[0].Plane is not null || _faces[1].Plane is not null ||
            _faces[0].ProceduralBlend is not null || _faces[1].ProceduralBlend is not null ||
            _faces[0].ProceduralSweep is not null || _faces[1].ProceduralSweep is not null ||
            _faces[0].DraftedSurface is not null || _faces[1].DraftedSurface is not null)
            return null;
        cancellationToken.ThrowIfCancellationRequested();

        var form = _faces[0].NurbsForm;
        var otherForm = _faces[1].NurbsForm;
        if (!IsSphericalSeamForm(form) || !IsSphericalSeamForm(otherForm) ||
            !form.ControlPoints.SequenceEqual(otherForm.ControlPoints) || !form.Weights.SequenceEqual(otherForm.Weights) ||
            !form.KnotsU.SequenceEqual(otherForm.KnotsU) || !form.KnotsV.SequenceEqual(otherForm.KnotsV) ||
            !form.LiesOnAnalyticSupport(new SphereSurface3d(sphere.Frame, sphere.Radius)) ||
            _faces[0].ModeledDomain is not { } a || _faces[1].ModeledDomain is not { } b || a.V != b.V ||
            !(form.ActiveSurfaceBounds.V.Min < a.V.Min && a.V.Max < form.ActiveSurfaceBounds.V.Max))
            return null;

        var domain = form.ActiveSurfaceBounds;
        var firstLow = a.U.Min == domain.U.Min;
        var (low, high) = firstLow ? (a.U, b.U) : (b.U, a.U);
        if (!(low.Min == domain.U.Min && high.Max == domain.U.Max &&
              low.Max <= form.KnotsU[3] && form.KnotsU[^4] <= high.Min && low.Max < high.Min))
            return null;

        var sides = _shells[0].AuthoredFaces;
        if (sides.Length < 2 || sides[0].Face == sides[1].Face)
            return null;

        var seamId = default(BrepEdgeId);
        var foundSeam = false;
        for (var i = 0; i < _edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var uses = GetRadialEdgeUses(id);
            if (uses.Length == 1)
                continue;
            if (uses.Length != 2 || uses[0].Face == uses[1].Face || foundSeam)
                return null;
            seamId = id;
            foundSeam = true;
        }
        var seam = GetEdge(seamId);
        var center = new RoundedVector3d(sphere.Frame.Origin);
        var proof = reach / 8;
        if (!foundSeam || seam.CurveLabel is not Circle3d circle ||
            ((RoundedInterval)circle.Radius).TightSubtract(sphere.Radius).Magnitude > proof ||
            (new RoundedVector3d(circle.Frame.Origin) - center).ScaledLength().High > proof ||
            seam.StartVertex is not { } start || seam.EndVertex is not { } end || start == end)
            return null;

        var planeNormal = new RoundedVector3d(circle.Frame.ZAxis);
        var boundary = new BrepEdgeUse[2];
        var (seamA, seamB) = (default(BrepEdgeUse), default(BrepEdgeUse));
        var (sideA, sideB) = (0, 0);
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            var id = new BrepFaceId(i);
            var primary = sides[sides[0].Face == id ? 0 : 1];
            var onLowSide = (i == 0) == firstLow;
            var expectedU = onLowSide ? domain.U.Min : domain.U.Max;
            var modeled = face.ModeledDomain!.Value;
            var location = modeled.Midpoint;
            var radial = face.Surface.Evaluate(location.X, location.Y).OffsetFrom(sphere.Frame.Origin);
            if (primary.Face != id || !primary.IsReversed || face.Loops.Length != 1 ||
                face.Surface.ControlPointCountU != 3 || face.Surface.ControlPointCountV != 3 ||
                !radial.TryNormalizeDirection(out var direction) ||
                !TryGetFaceNormalAtUv(new(id, false), location, out var normal) ||
                normal.Direction.Dot(direction) - normal.ErrorBound <= .9 ||
                !SurfaceIntersections.CertifyInjectiveProjection(face.Surface, modeled, direction))
                return null;

            var loop = GetLoop(face.Loops[0]);
            var uses = loop.Edges;
            if (loop.TrimCount != 2 || uses.Length != 2 || (uses[0].Edge == seamId) == (uses[1].Edge == seamId))
                return null;
            var seamTrim = uses[uses[0].Edge == seamId ? 0 : 1];
            var rimTrim = uses[uses[0].Edge == seamId ? 1 : 0];
            if (seamTrim.ParameterCurve is not { } parameters || parameters.DomainStart != seam.Interval.Min ||
                parameters.DomainEnd != seam.Interval.Max ||
                BrepCurveGeometry.ReadExactAffineSpline(parameters, seam.Interval) is not { Degree: 1, ControlPoints.Length: 2 } line ||
                line.ControlPoints[0] != new Point3d(expectedU, seam.Interval.Min, 0) ||
                line.ControlPoints[1] != new Point3d(expectedU, seam.Interval.Max, 0))
                return null;

            var rim = GetEdge(rimTrim.Edge);
            if (!((rim.StartVertex == start && rim.EndVertex == end) || (rim.StartVertex == end && rim.EndVertex == start)) ||
                rimTrim.ParameterCurve is null ||
                BrepCurveGeometry.ReadExactAffineSpline(rim.Curve, rim.Interval) is not { Degree: 3 } curve ||
                curve.ControlPoints.Length is < 4 or > 256 || !curve.Weights.IsEmpty)
                return null;

            // Positive-weight hulls place the two bounded charts and their corresponding rim
            // sections on opposite sides of the common meridian, to the input seam tolerance.
            var row = onLowSide ? 0 : 2;
            var side = PlaneDistance(face.Surface.ControlPoints[3]).Low > proof ? 1 : -1;
            for (var u = 0; u < 3; u++)
                for (var v = 0; v < 3; v++)
                {
                    var height = PlaneDistance(face.Surface.ControlPoints[3 * u + v]);
                    if (u == row ? height.Magnitude > proof : (side * height).Low <= proof)
                        return null;
                }
            for (var k = 0; k < curve.ControlPoints.Length; k++)
            {
                var height = PlaneDistance(curve.ControlPoints[k]);
                if (k == 0 || k == curve.ControlPoints.Length - 1 ? height.Magnitude > proof : (side * height).Low <= proof)
                    return null;
            }

            boundary[i] = rimTrim;
            if (i == 0)
                (seamA, sideA) = (seamTrim, side);
            else
                (seamB, sideB) = (seamTrim, side);
        }
        if (sideA != -sideB || seamA.IsReversed == seamB.IsReversed || boundary[0].Edge == boundary[1].Edge)
            return null;
        for (var i = 0; i < _edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = GetEdge(id);
            var budget = Math.Max(reach, edge.Tolerance);
            if (TryBoundEdgeTrimGap(id, budget, out _, cancellationToken))
                continue;
            var owner = Array.FindIndex(boundary, trim => trim.Edge == id);
            if (owner < 0 || !TryBoundSphericalRimNearChart(_faces[owner], edge, boundary[owner], budget, cancellationToken))
                return null;
        }

        // Compose in skin order. It holds each original UV chart and edge clock; the
        // meridian is deliberately absent from the boundary list and is copied once per skin.
        var scale = 1 + thickness / sphere.Radius;
        if (!(scale > 1 && double.IsFinite(scale)))
            return null;
        try
        {
            var shifted = ScaleSphericalOffset(this, sphere.Frame.Origin, scale);
            var paired = BrepStitcher.Compose([this, shifted]);
            var solid = BuildOpenSheetWalls(this, shifted, paired, boundary, reverseFirst: true, reach, cancellationToken);
            return solid.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
                solid.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ? solid : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        RoundedInterval PlaneDistance(Point3d point) => (new RoundedVector3d(point) - center).Dot(planeNormal);
    }

    private static bool TryBoundSphericalRimNearChart(BrepFace face, BrepEdge edge, BrepEdgeUse trim,
        double budget, CancellationToken cancellationToken)
    {
        var parameters = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
        if (parameters is not BSplineCurve2d { Degree: 3 } guide ||
            guide.ControlPoints.Length is < 4 or > 256 || edge.Curve is not BSplineCurve spatial ||
            new ParameterInterval(guide.DomainStart, guide.DomainEnd) != edge.Interval ||
            face.ModeledDomain is not { } chart)
            return false;

        var envelope = chart;
        foreach (var control in guide.ControlPoints)
            envelope = envelope.Include(control);
        if (envelope == chart)
            return false;
        var form = face.NurbsForm;
        var active = form.ActiveSurfaceBounds;
        if (!active.Contains(envelope.Min) || !active.Contains(envelope.Max))
            return false;

        var u = ClampWidth(envelope.U, chart.U);
        var v = ClampWidth(envelope.V, chart.V);
        var roundoff = CertifiedGeometry.Gamma(64) * Math.Max(1, chart.MaximumMagnitude);
        if (u > roundoff || v > roundoff)
            return false;

        // The polynomial guide stays in its control hull. Lift the unchanged
        // guide using the extended proof window, and charge the full surface
        // derivative bound for clamping that hull back to the authored chart.
        var repair = new SurfaceDropBoundaryRepair(form, envelope, cancellationToken);
        if (!repair.TryBoundPartials(new(envelope.U.Min, envelope.U.Max), new(envelope.V.Min, envelope.V.Max), out var rates))
            return false;
        var debit = (((RoundedInterval)u).TightMultiply(rates.X) + ((RoundedInterval)v).TightMultiply(rates.Y)).High;
        var room = ((RoundedInterval)budget).TightSubtract(debit).Low;
        return room > 0 && CurveGapQueries.TryBoundLiftGapInDomain(spatial, guide, form, envelope,
            edge.Interval, room, cancellationToken, out var lifted) &&
            ((RoundedInterval)lifted).TightAdd(debit).High <= budget;

        static double ClampWidth(ParameterInterval expanded, ParameterInterval original) =>
            Math.Max(original.Min == expanded.Min ? 0 : ((RoundedInterval)original.Min).TightSubtract(expanded.Min).High,
                original.Max == expanded.Max ? 0 : ((RoundedInterval)expanded.Max).TightSubtract(original.Max).High);
    }

    private static bool IsSphericalSeamForm(BSplineSurface form) =>
        form is { DegreeU: 2, DegreeV: 2, ControlPointCountU: 9, ControlPointCountV: 3 } &&
        form.Weights.Length == form.ControlPoints.Length && form.Weights.ToArray().All(w => w > 0 && double.IsFinite(w));
}
