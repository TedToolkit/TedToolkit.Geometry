// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact equatorial section used by the drilled half torus in solidcore-ops/src/offset/tests.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static (SplineSurfaceIntersectionCurve Section, ConicSectionForm Conic)[]? IntersectLabeledTorusEquator(
        BrepFace face, Bounds2d faceDomain, PlanarSurface3d plane, Bounds2d planeDomain, double tolerance, bool torusFirst)
    {
        var support = face.Surface;
        if (face.SurfaceLabel is not TorusFaceLabel { MinorRadius: > 0, TubeStartRadians: 0 } label ||
            !(label.MajorRadius > label.MinorRadius && double.IsFinite(label.MajorRadius + label.MinorRadius)) ||
            face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
            support is not { DegreeU: 2, DegreeV: 2, ControlPointCountU: 9, ControlPointCountV: 9 } ||
            support.Weights.IsEmpty || faceDomain != support.ActiveSurfaceBounds ||
            faceDomain != new Bounds2d(0, 0, 1, 1) && faceDomain != new Bounds2d(0, 0, 4, 4) ||
            !plane.TryGetCertifiedNormal(default, out var normal))
            return null;

        var reach = tolerance / 8;
        var axis = new RoundedVector3d(label.Frame.ZAxis);
        var planeNormal = new RoundedVector3d(normal.Direction);
        var offset = new RoundedVector3d(plane.Origin) - new RoundedVector3d(label.Frame.Origin);
        var tilt = axis.Cross(planeNormal).ScaledLength().TightAdd(axis.ScaledLength().TightMultiply(normal.ErrorBound));
        var distance = ((RoundedInterval)offset.Dot(planeNormal).Magnitude)
            .TightAdd(offset.ScaledLength().TightMultiply(normal.ErrorBound));
        var radius = ((RoundedInterval)label.MajorRadius).TightAdd(label.MinorRadius);
        if (!(reach > 0 && tilt.High <= AngularRoundoff && distance.High < label.MinorRadius / 2 &&
            distance.TightAdd(tilt.TightMultiply(radius)).High <= reach / 8))
            return null;

        try
        {
            var hit = IntersectTorusPlane(label, new(0, 0, Math.Tau, Math.Tau), plane, planeDomain, reach);
            if (!hit.Points.IsEmpty || hit.Curves.Length != 2)
                return null;

            var chart = hit.Torus.Spline;
            var source = chart.ActiveSurfaceBounds;
            var mapped = chart.Reparameterize(faceDomain);
            if (!mapped.KnotsU.SequenceEqual(support.KnotsU) || !mapped.KnotsV.SequenceEqual(support.KnotsV) ||
                !mapped.Weights.SequenceEqual(support.Weights))
                return null;

            // The corresponding controls enclose pointwise differences under the same positive rational basis.
            var gap = 0d;
            for (var i = 0; i < mapped.ControlPoints.Length; i++)
                gap = Math.Max(gap, (new RoundedVector3d(mapped.ControlPoints[i]) -
                    new RoundedVector3d(support.ControlPoints[i])).ScaledLength().High);
            if (!(gap <= reach / 8))
                return null;

            var result = new (SplineSurfaceIntersectionCurve, ConicSectionForm)[2];
            var hasOuter = false;
            var hasInner = false;
            for (var i = 0; i < result.Length; i++)
            {
                var part = hit.Curves[i];
                if (part.IsTangent)
                    return null;
                var first = part.Curve.ControlPoints[0].OffsetFrom(label.Frame.Origin);
                var height = first.Dot(label.Frame.ZAxis);
                var radial = first.Subtract(label.Frame.ZAxis.Scale(height)).Length;
                if (!(Math.Abs(height) < label.MinorRadius && double.IsFinite(radial)))
                    return null;
                var halfChord = CircularLineIntersection.HalfChordLength(label.MinorRadius, Math.Abs(height));
                var outer = radial > label.MajorRadius;
                if (outer ? hasOuter : hasInner)
                    return null;
                hasOuter |= outer;
                hasInner |= !outer;
                var frame = label.Frame.Translate(label.Frame.ZAxis.Scale(height));
                var circle = new Circle3d(frame, outer ? label.MajorRadius + halfChord : label.MajorRadius - halfChord);
                if (ConicSectionForm.FromSpline(circle, part.Curve) is not { Angles.Length: >= Math.Tau - 1e-9 } conic)
                    return null;

                var controls = part.TorusParameters.ControlPoints.ToArray();
                for (var j = 0; j < controls.Length; j++)
                {
                    var uv = controls[j];
                    controls[j] = new(faceDomain.U.Evaluate((uv.X - source.Min.X) / source.Width),
                        faceDomain.V.Evaluate((uv.Y - source.Min.Y) / source.Height), 0);
                }
                var trim = BSplineCurve.FromControlNet(part.TorusParameters.Degree, controls,
                    part.TorusParameters.Knots, part.TorusParameters.Weights);
                var torusGap = ((RoundedInterval)part.TorusLiftDeviationBound).TightAdd(gap).High;
                if (!(torusGap <= reach && part.PlaneLiftDeviationBound <= reach))
                    return null;

                result[i] = (torusFirst
                    ? new(part.Curve, trim, part.PlaneParameters, torusGap, part.PlaneLiftDeviationBound, SplineSectionKind.Crossing)
                    : new(part.Curve, part.PlaneParameters, trim, part.PlaneLiftDeviationBound, torusGap, SplineSectionKind.Crossing), conic);
            }
            return result;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }
}
