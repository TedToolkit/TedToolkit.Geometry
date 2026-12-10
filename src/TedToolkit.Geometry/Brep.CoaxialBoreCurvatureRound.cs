// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the order-two equal-area section and the closed-rim assembly of SolidCore's blend operation.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryReadRetainedCurvatureBore(BrepEdgeId selected, double radius, double tolerance,
        CancellationToken cancellationToken, out Circle3d guide)
    {
        guide = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (!(radius > tolerance) || !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            _faces.Length != 7 || _loops.Length != 9 || _edges.Length != 15 || _vertices.Length != 10 ||
            GetEdge(selected) is not { CurveLabel: Circle3d circle, StartVertex: { } vertex, EndVertex: { } end } ||
            vertex != end || GetRadialEdgeUses(selected) is not [var first, var second] || first.Face == second.Face)
            return false;

        var bore = GetFace(first.Face).SurfaceLabel is CylinderFaceLabel ? first : second;
        var cap = bore.Face == first.Face ? second : first;
        var wall = GetFace(bore.Face);
        if (wall.SurfaceLabel is not CylinderFaceLabel cylinder || cylinder.Radius != circle.Radius ||
            circle.Frame.ZAxis.Dot(cylinder.Frame.ZAxis) < 1 - 1e-12 ||
            GetFace(cap.Face) is not { Plane: not null, Loops: [_, _] } || cap.LoopIndex != 1 ||
            ReadPeriodicBand(wall, selected) is not { Swapped: false, ContactRow: 1 } band)
            return false;

        var domain = band.Surface.ActiveSurfaceBounds;
        var reach = Math.Min(1e-9, tolerance / 8);
        if (!(radius < domain.V.Length - tolerance) ||
            !CheckConsumedBoreCylinder(band.Surface, cylinder, domain, reach) ||
            !HasConsumedBoreClearance(bore.Face, cap.Face, band.FarRim.Edge, circle.Radius + radius, reach, cancellationToken))
            return false;

        guide = circle;
        return true;
    }

    internal Brep? TryReplaceCircularBoreSection(BrepFaceId faceId, Circle3d bore, double radius, double tolerance,
        Brep source, BrepEdgeId sourceEdge, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var face = GetFace(faceId);
        if (face.SurfaceLabel is not TorusFaceLabel || face.Loops.Length != 1)
            return null;
        var domain = face.Surface.ActiveSurfaceBounds;
        var firstRail = face.Surface.CreateIsoCurveAtV(domain.V.Min);
        var secondRail = face.Surface.CreateIsoCurveAtV(domain.V.Max);
        var axis = bore.Frame.ZAxis;
        var origin = bore.Center;
        var start = firstRail.Evaluate(domain.U.Min).OffsetFrom(origin);
        var height = start.Dot(axis);
        var radial = start.Subtract(axis.Scale(height));
        var capFirst = Math.Abs(height) <= tolerance;
        var railRadius = capFirst ? bore.Radius + radius : bore.Radius;
        if (Math.Abs(radial.Length - railRadius) > tolerance || !capFirst && Math.Abs(height + radius) > tolerance)
            return null;

        // The support feet move linearly with the radius multiplier in any meridian plane.
        var weight = ExactRoundBuilder.GetEqualAreaThumbweight(2, Math.PI / 2);
        var profile = ExactRoundBuilder.CreateHighOrderSection(new(bore.Radius + radius, 0, 0), [new(radius, 0, 0), default],
            new(bore.Radius, 0, -radius), [new(0, 0, -radius), default], weight);
        if (!capFirst)
            profile = profile.Reverse();
        profile = profile.Reparameterize(domain.V);
        foreach (var control in profile.ControlPoints)
            if (!(control.X >= bore.Radius - tolerance && control.X <= bore.Radius + radius + tolerance &&
                  control.Z >= -radius - tolerance && control.Z <= tolerance))
                return null;

        var form = RevolveCurvatureBoreProfile(firstRail, profile, origin, axis, radial.Length);
        if (!form.CreateIsoCurveAtV(domain.V.Min).FitsAlignedCurve(firstRail, tolerance) ||
            !form.CreateIsoCurveAtV(domain.V.Max).FitsAlignedCurve(secondRail, tolerance))
            return null;

        var boundary = GetFaceEdgeIds(faceId);
        BrepEdgeId? seamId = null;
        foreach (var edge in boundary)
        {
            if (GetRadialEdgeUses(edge) is not [var first, var second] || first.Face != faceId || second.Face != faceId)
                continue;
            if (seamId.HasValue || first.IsUpper == second.IsUpper)
                return null;
            seamId = edge;
        }
        if (boundary.Length != 3 || seamId is not { } id)
            return null;
        var seam = GetEdge(id);
        var firstPoint = seam.Curve.Evaluate(seam.Interval.Min, SplineKnotSide.Right);
        var lastPoint = seam.Curve.Evaluate(seam.Interval.Max, SplineKnotSide.Left);
        var seamForm = form.CreateIsoCurveAtU(domain.U.Min);
        if (seamForm.Evaluate(seamForm.DomainStart).OffsetFrom(firstPoint).Length > tolerance)
            seamForm = seamForm.Reverse();
        seamForm = seamForm.Reparameterize(seam.Interval);
        if (!TryPinCurvatureSeam(seamForm, seam.Interval, firstPoint, lastPoint, out var pinned))
            return null;

        var edges = _edges.ToArray();
        var faces = _faces.ToArray();
        edges[id.Index] = (seam with { Curve = pinned, CurveLabel = null }).WithNativeCarrier(null);
        faces[faceId.Index] = new BrepFace(form, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute, face.ModeledDomain)
            .WithTolerance(face.Tolerance);
        var candidate = new Brep(_vertices, edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        var proofReach = boundary.Min(edge => candidate.GetCircularRimTrimProofReach(edge, tolerance));
        try
        {
            // Keep a separate share of the trim allowance for the form-to-definition deviation.
            var procedural = TryAttachCurvatureBoreDefinition(candidate, faceId, source, sourceEdge, radius, capFirst, proofReach / 4,
                cancellationToken);
            // Full validation checks the procedural carrier separately from the retained spline form.
            if (procedural is not null && form.CheckSurfaceGeometry(Tolerance, cancellationToken) == SplineSurfaceGeometryIssues.None &&
                form.CheckControlNet(cancellationToken) == SplineSurfaceControlNetIssues.None && IsValidResult(procedural))
                return procedural;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            // The retained form can still satisfy the original validation path.
        }
        return IsValidResult(candidate) ? candidate : null;

        bool IsValidResult(Brep result)
        {
            if (!result.IsManifoldSolid || result.GetMaterialCensus() != (1, 0) ||
                !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            foreach (var edge in boundary)
                if (!result.TryBoundEdgeTrimGap(edge, result.GetCircularRimTrimProofReach(edge, tolerance), out _, cancellationToken))
                    return false;
            return true;
        }
    }

    private static Brep? TryAttachCurvatureBoreDefinition(Brep candidate, BrepFaceId face, Brep source, BrepEdgeId sourceEdge,
        double radius, bool capFirst, double bound, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(bound > 0 && double.IsFinite(bound)))
            return null;
        if (!source.TryTraceRollingBallSpine(sourceEdge, radius, out var spine) ||
            !spine.TryCreateCircularRoundSurface(out var traced))
            return null;
        var forward = (source.GetFace(spine.FirstFace).Plane is not null) == capFirst;
        var definition = ExactRoundBuilder.CreateHighOrderRoundSurface(forward ? traced.First : traced.Second,
            forward ? traced.Second : traced.First, traced.Leader,
            forward ? traced.FirstSeed : traced.SecondSeed, forward ? traced.SecondSeed : traced.FirstSeed,
            order: 2, tolerance: traced.Tolerance);
        if (definition.CoaxialRound is null)
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        return candidate.WithProceduralBlend(face, definition, bound);
    }

    internal double GetCircularRimTrimProofReach(BrepEdgeId edge, double maximumReach)
    {
        var reach = Math.Min(maximumReach, Tolerance);
        var edgeTolerance = GetEdge(edge).Tolerance;
        if (edgeTolerance > 0)
            reach = Math.Min(reach, edgeTolerance);
        foreach (var use in GetRadialEdgeUses(edge))
        {
            var faceTolerance = GetFace(use.Face).Tolerance;
            if (faceTolerance > 0)
                reach = Math.Min(reach, faceTolerance);
        }
        return reach;
    }

    private static BSplineSurface RevolveCurvatureBoreProfile(BSplineCurve rail, BSplineCurve profile, Point3d origin,
        Vector3d axis, double railRadius)
    {
        var profileCount = profile.ControlPoints.Length;
        var points = new Point3d[checked(rail.ControlPoints.Length * profileCount)];
        var weights = new double[points.Length];
        for (var u = 0; u < rail.ControlPoints.Length; u++)
        {
            var point = rail.ControlPoints[u].OffsetFrom(origin);
            var radial = point.Subtract(axis.Scale(point.Dot(axis))).Divide(railRadius);
            var railWeight = rail.Weights.IsEmpty ? 1 : rail.Weights[u];
            for (var v = 0; v < profileCount; v++)
            {
                var section = profile.ControlPoints[v];
                var index = u * profileCount + v;
                points[index] = origin.Along(axis, section.Z).Along(radial, section.X);
                weights[index] = railWeight * profile.Weights[v];
            }
        }
        return new(rail.Degree, profile.Degree, points, rail.Knots, profile.Knots, weights);
    }

    private static bool TryPinCurvatureSeam(BSplineCurve curve, ParameterInterval interval, Point3d start, Point3d end,
        [NotNullWhen(true)] out BSplineCurve? pinned)
    {
        pinned = null;
        const double endpointRoundoff = 1e-12;
        if (!curve.IsClamped || curve.ControlPoints[0].OffsetFrom(start).Length > endpointRoundoff ||
            curve.ControlPoints[^1].OffsetFrom(end).Length > endpointRoundoff)
            return false;
        var points = curve.ControlPoints.ToArray();
        points[0] = start;
        points[^1] = end;
        var result = new BSplineCurve(curve.Degree, points, curve.Knots, curve.Weights);
        if (result.Evaluate(interval.Min, SplineKnotSide.Right) != start || result.Evaluate(interval.Max, SplineKnotSide.Left) != end)
            return false;
        pinned = result;
        return true;
    }
}
