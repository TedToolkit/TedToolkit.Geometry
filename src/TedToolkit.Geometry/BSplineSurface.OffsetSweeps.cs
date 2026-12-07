// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the revolution and extrusion paths of N_SrfType and N_SrfOffset in USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private bool TryOffsetSweptProfile(double distance, double tolerance, double classificationTolerance,
        SurfaceOffsetParameterization mode, SplineSurfaceOffsetOptions options, CancellationToken cancellationToken,
        [NotNullWhen(true)] out BSplineSurface? result)
    {
        result = null;
        var hasRevolution = TryReadRevolution(true, classificationTolerance, options.DegreeV, out var revolution) ||
            TryReadRevolution(false, classificationTolerance, options.DegreeU, out revolution);
        if (hasRevolution)
        {
            if (revolution.ProfileNormal == default)
                return false;
            var normal = ReadOffsetStartNormal();
            var plane = AlignProfileOffsetNormal(revolution.Profile, revolution.ProfileNormal, normal);
            var profile = revolution.Profile.CreateSampledPlanarOffset(plane, distance, revolution.FitDegree, mode, tolerance, cancellationToken);
            result = CreateRevolution(profile, revolution.AxisOrigin, revolution.AxisDirection, revolution.Sweep);
            result = AlignOffsetSurface(result, normal, mode);
            return true;
        }

        var ruledU = TryReadExtrusion(true, classificationTolerance, out var baseCurve, out var extrusion) && baseCurve is not null;
        if (!ruledU && !TryReadExtrusion(false, classificationTolerance, out baseCurve, out extrusion))
            return false;
        if (baseCurve is null || !baseCurve.TryReadOffsetPlane(classificationTolerance, out var profileNormal))
            return false;
        var alignment = extrusion;
        if (options.NormalizeExtrusionDirection && !extrusion.TryNormalizeDirection(out alignment))
            return false;
        if (!(alignment.Cross(profileNormal).Length < 1e-7))
            return false;
        var original = ReadOffsetStartNormal();
        var direction = AlignProfileOffsetNormal(baseCurve, profileNormal, original);
        var degree = ruledU ? options.DegreeV : options.DegreeU;
        var fitted = baseCurve.CreateSampledPlanarOffset(direction, distance, degree, mode, tolerance, cancellationToken);
        result = CreateExtrusion(fitted, extrusion, ruledU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V);
        result = AlignOffsetSurface(result, original, mode);
        if (options.NormalizeExtrusionDirection && mode == SurfaceOffsetParameterization.Inherited)
            result = result.Reparameterize(ActiveSurfaceBounds);
        return true;
    }

    private Vector3d ReadOffsetStartNormal()
    {
        EvaluateOffsetNormal(DomainU.Start, DomainV.Start, SplineKnotSide.Right, SplineKnotSide.Right, out var normal);
        return normal;
    }

    private static Vector3d AlignProfileOffsetNormal(BSplineCurve profile, Vector3d plane, Vector3d normal)
    {
        var derivative = profile.EvaluateWithDerivative(profile.DomainStart).Derivative;
        if (!derivative.TryNormalizeDirection(out var tangent))
        {
            var span = profile.Knots[profile.Degree + 1] - profile.DomainStart;
            derivative = profile.EvaluateWithDerivative(profile.DomainStart + .01 * span).Derivative;
            if (!derivative.TryNormalizeDirection(out tangent))
                throw new ArithmeticException("The offset profile has no start tangent.");
        }
        return normal.Dot(plane.Cross(tangent)) < 0 ? plane.Scale(-1) : plane;
    }

    private BSplineSurface AlignOffsetSurface(BSplineSurface result, Vector3d original, SurfaceOffsetParameterization mode)
    {
        if (original.Dot(result.ReadOffsetStartNormal()) < 0)
            result = result.SwapUV();
        return mode == SurfaceOffsetParameterization.Inherited ? result : result.Reparameterize(ActiveSurfaceBounds);
    }

    private bool TryReadRevolution(bool angularU, double tolerance, int profileDegree, out RevolutionProfile data)
    {
        data = default;
        var knots = angularU ? KnotsV : KnotsU;
        var degree = angularU ? DegreeV : DegreeU;
        var sites = SplineKnots.SampleActiveSpans(knots, degree, 2 * degree);
        var sections = new List<(Point3d Center, Vector3d Normal, double Sweep)>();
        foreach (var site in sites)
        {
            var ring = angularU ? CreateIsoCurveAtV(site) : CreateIsoCurveAtU(site);
            var collapsed = true;
            foreach (var control in ring.ControlPoints[1..])
                collapsed &= control.OffsetFrom(ring.ControlPoints[0]).Length <= 1e-7;
            if (collapsed)
                continue;
            if (ring.TryReadOffsetLine(tolerance, out _) || !ring.TryReadOffsetCircle(tolerance, out var circle, out var angle))
                return false;
            sections.Add((circle.Center, circle.Frame.ZAxis, angle));
        }
        if (sections.Count == 0)
            return false;
        var anchor = sections[0].Center;
        var average = default(Vector3d);
        var meanAxis = default(Vector3d);
        var sweep = 0d;
        foreach (var (center, normal, angle) in sections)
        {
            average = average.Add(center.OffsetFrom(anchor).Divide(sections.Count));
            meanAxis = meanAxis.Add(normal.Divide(sections.Count));
            sweep += angle / sections.Count;
        }
        var origin = anchor.Along(average, 1);
        if (!meanAxis.TryNormalizeDirection(out var axis) || meanAxis.Length < tolerance || !origin.IsFinite)
            return false;
        foreach (var (center, normal, angle) in sections)
        {
            var offset = center.OffsetFrom(origin);
            if (offset.Subtract(axis.Scale(offset.Dot(axis))).Length > tolerance ||
                normal.Subtract(meanAxis).Length > tolerance || Math.Abs(angle - sweep) > tolerance * (Math.PI / 180))
                return false;
        }
        sweep = Math.Min(sweep, Math.Tau);
        var profile = angularU ? CreateIsoCurveAtU(DomainU.Start) : CreateIsoCurveAtV(DomainV.Start);
        Vector3d planeNormal;
        var fitDegree = profileDegree;
        if (profile.TryReadOffsetLine(tolerance, out _))
        {
            var start = profile.ControlPoints[0];
            var end = profile.ControlPoints[^1];
            var first = RadialAt(start);
            var last = RadialAt(end);
            var radial = first.Length > last.Length ? first : last;
            axis.Cross(radial).TryNormalizeDirection(out planeNormal);
            origin = start.Along(first, -1);
            fitDegree = 1;
        }
        else if (profile.TryReadOffsetCircle(tolerance, out var arc, out _))
        {
            planeNormal = arc.Frame.ZAxis;
        }
        else
        {
            if (!profile.TryReadOffsetPlane(tolerance, out planeNormal))
                planeNormal = default;
        }
        data = new(profile, origin, axis, planeNormal, sweep, fitDegree);
        return true;

        Vector3d RadialAt(Point3d point)
        {
            var delta = point.OffsetFrom(origin);
            return delta.Subtract(axis.Scale(delta.Dot(axis)));
        }
    }

    private bool TryReadExtrusion(bool alongU, double tolerance, out BSplineCurve? profile, out Vector3d displacement)
    {
        profile = null;
        displacement = default;
        var knots = alongU ? KnotsV : KnotsU;
        var degree = alongU ? DegreeV : DegreeU;
        var sites = SplineKnots.SampleActiveSpans(knots, degree, 2 * degree);
        foreach (var t in sites)
        {
            var ruling = alongU ? CreateIsoCurveAtV(t) : CreateIsoCurveAtU(t);
            if (!ruling.TryReadOffsetLine(tolerance, out var chord))
                return false;
            displacement = displacement.Add(chord.Divide(sites.Length));
        }
        var start = alongU ? CreateIsoCurveAtU(DomainU.Start) : CreateIsoCurveAtV(DomainV.Start);
        var end = alongU ? CreateIsoCurveAtU(DomainU.End) : CreateIsoCurveAtV(DomainV.End);
        var matches = true;
        foreach (var t in sites)
            matches &= start.Evaluate(t).Along(displacement, 1).OffsetFrom(end.Evaluate(t)).Length <= tolerance;
        if (!matches)
        {
            var options = new CurvePointSearchOptions(SingleResult: true);
            foreach (var t in sites)
            {
                var startMatches = end.SolvePoint(start.Evaluate(t).Along(displacement, 1), options)
                    .Any(point => point.Distance <= tolerance);
                var endMatches = start.SolvePoint(end.Evaluate(t).Along(displacement, -1), options)
                    .Any(point => point.Distance <= tolerance);
                if (!startMatches || !endMatches)
                    return true; // A ruled surface whose two profiles are not translates.
            }
        }
        profile = start;
        return true;
    }

    private readonly record struct RevolutionProfile(BSplineCurve Profile, Point3d AxisOrigin,
        Vector3d AxisDirection, Vector3d ProfileNormal, double Sweep, int FitDegree);
}
