// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the common-frame natural continuation in surface/extend/local_iso.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal BSplineSurface InBallFrame(Point3d origin)
    {
        if (origin == default)
            return this;
        var points = new Point3d[_controlPoints.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = _controlPoints[i].OffsetFrom(origin).AsPoint();
        return CreateUnclamped(DegreeU, DegreeV, points, _knotsU, _knotsV, _weights);
    }

    internal (double Boundary, double FirstInside, double Direction, double Minimum, double Range) BallStep(
        bool alongU, bool low)
    {
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var boundary = low ? knots[0] : knots[^1];
        var inside = low ? knots[degree + 1] : knots[^(degree + 2)];
        var other = low ? knots[^1] : knots[0];
        var sign = low ? -1 : 1;
        return (boundary, inside, sign, FindMinimumKnotStep(boundary, other, Math.Abs(inside - boundary), sign),
            Math.Abs(boundary - other));
    }

    internal (BSplineSurface? Surface, double Error, bool WeightLimited) BuildBallBoundary(bool alongU, bool low,
        double boundary, double inside, double target) => double.IsFinite(target)
        ? BuildCertifiedContinuation(alongU, low, target, boundary, inside, CertifiedSurfaceContinuation.Natural)
        : default;

    internal RoundedVector3d EncloseBallPoint(Point2d uv, Point3d origin)
    {
        var u = SplineBasis.FindSpan(_knotsU, DegreeU, uv.X);
        var v = SplineBasis.FindSpan(_knotsV, DegreeV, uv.Y);
        var controls = ExtractSectionControls(this, new Bounds2d(uv), u, v, origin, 1);
        var point = controls[0];
        return new RoundedVector3d(point.X, point.Y, point.Z) / point.Weight;
    }
}
