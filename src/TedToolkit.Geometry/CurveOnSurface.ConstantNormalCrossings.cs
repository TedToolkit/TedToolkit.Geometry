// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the constant-normal case of SolidCore's SurfaceProjectedIntersect.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    private bool TryIntersectAlongConstantNormal(ICurve3d spatialCurve, ParameterInterval spatial, ParameterInterval embedded,
        [NotNullWhen(true)] out SurfaceProjectedCrossing[]? crossings)
    {
        crossings = null;
        if (spatial.Length == 0 || embedded.Length == 0 || _continueEndSpans || _useStoredUv)
            return false;

        var source = spatialCurve switch
        {
            BSplineCurve spline => spline,
            Line3d or LineSegment3d => new BSplineCurve(1,
                [spatialCurve.Evaluate(spatial.Min), spatialCurve.Evaluate(spatial.Max)],
                [spatial.Min, spatial.Min, spatial.Max, spatial.Max]),
            HermiteCurve3d hermite => hermite.ToBSplineCurve(),
            Parabola3d parabola => parabola.ToBSplineCurve(spatial),
            _ => null,
        };
        if (source is null || ReadConstantNormalSection(embedded) is not { } section)
            return false;
        var (lifted, normal) = section;
        if (ReferenceEquals(source, lifted))
            lifted = BSplineCurve.FromControlNet(lifted.Degree, lifted.ControlPoints, lifted.Knots, lifted.Weights);
        ProjectedCurveIntersections intersection;
        try
        {
            intersection = source.IntersectProjectedCurve(lifted, PlaneProjection3d.Parallel(lifted.ControlPoints[0], normal),
                0, spatial, embedded);
        }
        catch (ArithmeticException)
        {
            return false;
        }

        var measure = new SurfaceCrossingProblem(this, spatialCurve, spatial, embedded, 1);
        var hits = new List<SurfaceProjectedCrossing>(intersection.Points.Length + intersection.Overlaps.Length);
        foreach (var point in intersection.Points)
        {
            if (!measure.TryMeasure(point.Witness.FirstParameter, point.Witness.SecondParameter, 0, out var crossing))
                return false;
            // The lifted curve preserves source parameters, including either side of a full knot.
            var witness = point.Witness;
            if (crossing.Witness.FirstSide != witness.FirstSide || crossing.Witness.SecondSide != witness.SecondSide)
                return false;
            hits.Add(crossing);
        }
        foreach (var span in intersection.Overlaps)
        {
            var t = span.FirstParameters.Midpoint;
            var s = span.SecondParameters.Midpoint;
            if (!measure.TryMeasure(t, s, 0, out var crossing))
            {
                var scale = span.Start.FirstPoint.OffsetFrom(span.Start.SecondPoint).Length;
                var refine = new SurfaceCrossingProblem(this, spatialCurve, new(t), span.SecondParameters,
                    Math.Max(1, scale));
                if (!refine.TrySolve(t, s, 0, out crossing))
                    return false;
            }
            hits.Add(crossing);
        }

        crossings = hits.OrderBy(hit => hit.Witness.FirstParameter).ThenBy(hit => hit.Witness.SecondParameter).ToArray();
        return true;
    }

    private (BSplineCurve Curve, Vector3d Normal)? ReadConstantNormalSection(ParameterInterval interval)
    {
        if (SurfaceParameterCurves.TryReadAffinePatch(Surface, relativeTolerance: 0) is { } plane &&
            plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var planeNormal))
        {
            var uv = ParameterCurve.Extract(interval);
            foreach (var point in uv.ControlPoints)
                if (!SurfaceDomain.Contains(new(point.X, point.Y)))
                    return null;
            var map = new Transform3d(plane.Origin, plane.AxisU, plane.AxisV, planeNormal);
            return uv.TryTransformAffineCertified(map, out var lifted, out _) ? (lifted, planeNormal) : null;
        }

        if (!TryExtractExactIsoparametricCurve(interval, out var section) ||
            section.Degree != 1 || section.ControlPoints.Length != 2 || section.ControlPoints[0] == section.ControlPoints[1])
            return null;
        var support = Surface.RecognizeAnalyticSupport(0);
        if (support is ConeSurface3d cone)
        {
            // On one side of the cone apex a nonconstant straight section is a ruling.
            // Check both ends because the radius is affine along that section.
            foreach (var point in section.ControlPoints)
            {
                var offset = point.OffsetFrom(cone.Frame.Origin);
                var change = offset.Dot(cone.Frame.ZAxis) * cone.Slope;
                if (!(cone.RadiusAtOrigin + change > CrossingRoundoff * (cone.RadiusAtOrigin + Math.Abs(change))))
                    return null;
            }
        }
        else if (support is not CylinderSurface3d)
            return null;
        return TryEvaluateSurfaceNormal(interval.Midpoint, out var normal) ? (section, normal) : null;
    }
}
