// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the extrusion point and normal certificates in SolidCore's query/normal.rs
// and the parametric extrusion in surface/surf_of_extrusion/p1.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceCertification
{
    private static bool TryEncloseExtrusion(LinearExtrusionSurface3d extrusion, Point2d uv, bool firstPartial,
        out RoundedVector3d position, out RoundedVector3d tangent)
    {
        position = tangent = default;
        var profile = extrusion.Profile;
        if (!(uv.X >= profile.DomainStart && uv.X <= profile.DomainEnd))
            return false;

        if (profile is Polyline3d polyline)
        {
            var index = polyline.GetSegment(uv.X, SplineKnotSide.Left);
            profile = new LineSegment3d(polyline.Points[index], polyline.Points[index + 1]);
            uv = new(uv.X - index, uv.Y);
        }

        if (profile is Line3d or LineSegment3d)
        {
            if (firstPartial)
                return AffineCurveBounds.TryGetJet(profile, new(uv.X), out _, out tangent);
            if (!AffineCurveBounds.TryGetPoint(profile, uv.X, out position))
                return false;
        }
        else if (profile is Parabola3d { FocalDistance: > 0 } parabola)
        {
            var t = (RoundedInterval)uv.X;
            var x = new RoundedVector3d(parabola.Frame.XAxis);
            var y = new RoundedVector3d(parabola.Frame.YAxis);
            var f = (RoundedInterval)parabola.FocalDistance;
            if (firstPartial)
            {
                tangent = (x * t + y) * (f * 2);
                return tangent.IsFinite;
            }
            position = new RoundedVector3d(parabola.Frame.Origin) + x * (f * t * t) + y * (f * t * 2);
        }
        else
        {
            var success = profile switch
            {
                BSplineCurve spline => TryReadProfile(spline.Knots, spline.Degree, spline.ControlPoints, spline.Weights, [],
                    uv.X, firstPartial, out position, out tangent),
                HomogeneousBSplineCurve spline => TryReadProfile(spline.Knots, spline.Degree, [], [], spline.ControlPoints,
                    uv.X, firstPartial, out position, out tangent),
                _ => false,
            };
            if (!success)
                return false;
            if (firstPartial)
                return true;
        }
        position += new RoundedVector3d(extrusion.TranslationPerUnit) * uv.Y;
        return position.IsFinite;
    }

    private static bool TryReadProfile(ReadOnlySpan<double> knots, int degree, ReadOnlySpan<Point3d> points,
        ReadOnlySpan<double> weights, ReadOnlySpan<HomogeneousPoint3d> homogeneous, double parameter, bool firstPartial,
        out RoundedVector3d position, out RoundedVector3d tangent)
    {
        position = tangent = default;
        var count = degree + 1;
        Span<RoundedInterval> work = count <= 32 ? stackalloc RoundedInterval[2 * count] : new RoundedInterval[2 * count];
        var basis = work[..count];
        var derivatives = firstPartial ? work[count..] : [];
        derivatives.Clear();
        if (!TryReadBasis(knots, parameter, basis, derivatives, out var first))
            return false;
        var rational = !weights.IsEmpty || !homogeneous.IsEmpty;
        var origin = homogeneous.IsEmpty ? new RoundedVector3d(points[first]) : default;
        var point = default(RoundedSplineControl);
        var partial = default(RoundedSplineControl);
        for (var i = 0; i < count; i++)
        {
            var control = ReadControl(points, weights, homogeneous, first + i, origin);
            point = RoundedSplineControl.Add(point, RoundedSplineControl.Scale(control, basis[i]));
            if (firstPartial)
                partial = RoundedSplineControl.Add(partial, RoundedSplineControl.Scale(control, derivatives[i]));
        }
        if (rational && !(point.Weight.Low > 0 && double.IsFinite(point.Weight.High)))
            return false;
        if (firstPartial)
        {
            // Only the tangent direction matters. The positive W² can be omitted.
            tangent = rational ? ReadVector(partial) * point.Weight - ReadVector(point) * partial.Weight : ReadVector(partial);
            return tangent.IsFinite;
        }
        position = origin + (rational ? ReadVector(point) / point.Weight : ReadVector(point));
        return position.IsFinite;
    }

    private static RoundedSplineControl ReadControl(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights,
        ReadOnlySpan<HomogeneousPoint3d> homogeneous, int index, RoundedVector3d origin)
    {
        var weight = homogeneous.IsEmpty ? (weights.IsEmpty ? 1d : weights[index]) : homogeneous[index].Weight;
        var numerator = homogeneous.IsEmpty
            ? (new RoundedVector3d(points[index]) - origin) * weight
            : new RoundedVector3d(homogeneous[index].Numerator);
        return new(numerator.X, numerator.Y, numerator.Z, weight);
    }
}
