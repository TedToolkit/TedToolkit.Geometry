// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the clipped control hulls in SolidCore's nurbs/nurbs_srf.rs and nurbs/nurbs_crv.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal static class CertifiedSplinePieceBounds
{
    internal static bool CanClip(ReadOnlySpan<double> knots, int degree, ParameterInterval domain)
    {
        var first = knots[degree];
        var last = knots[^(degree + 1)];
        if (!(knots[0] == first && knots[^1] == last &&
            first <= domain.Min && domain.Min < domain.Max && domain.Max <= last))
            return false;
        // A cut keeps the interior limit. A full knot break at the upper boundary
        // can have a different value on the original spline's default side.
        return domain.Max == last || SplineKnots.CountCopiesEndingAt(knots, domain.Max,
            SplineBasis.FindSpan(knots, degree, domain.Max)) <= degree;
    }

    internal static RoundedSplineControl[] ReadControls(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights, out double scale)
    {
        scale = 1;
        foreach (var point in points)
            scale = Math.Max(scale, point.MaximumMagnitude);
        var coordinateScale = scale;
        var weightScale = weights.IsEmpty ? 1d : 0d;
        foreach (var weight in weights)
            weightScale = Math.Max(weightScale, weight);

        var controls = new RoundedSplineControl[points.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var w = weights.IsEmpty ? (Interval)1 : ((Interval)weights[i]).TightDivide(weightScale);
            var point = points[i];
            controls[i] = new(Scale(point.X), Scale(point.Y), Scale(point.Z), w);

            Interval Scale(double value) => ((Interval)value).TightDivide(coordinateScale).TightMultiply(w);
        }
        return controls;
    }

    internal static bool TryReadControls(ReadOnlySpan<HomogeneousPoint3d> points, out RoundedSplineControl[] controls)
    {
        controls = [];
        var common = 0d;
        foreach (var point in points)
        {
            if (!(point.Weight > 0))
                return false;
            common = Math.Max(common, Math.Max(point.Weight, point.Numerator.MaximumMagnitude));
        }

        controls = new RoundedSplineControl[points.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var p = points[i];
            controls[i] = new(((Interval)p.Numerator.X).TightDivide(common), ((Interval)p.Numerator.Y).TightDivide(common),
                ((Interval)p.Numerator.Z).TightDivide(common), ((Interval)p.Weight).TightDivide(common));
        }
        return true;
    }

    // Net rows run in the axis being clipped. Each row holds all coordinates across it.
    internal static RoundedSplineControl[] Clip(RoundedSplineControl[] controls, ReadOnlySpan<double> knots,
        int degree, int columns, ParameterInterval domain)
    {
        if (domain.Min > knots[degree])
            (controls, knots) = Cut(controls, knots, degree, columns, domain.Min, keepUpper: true);
        if (domain.Max < knots[^(degree + 1)])
            (controls, _) = Cut(controls, knots, degree, columns, domain.Max, keepUpper: false);
        return controls;
    }

    private static (RoundedSplineControl[] Controls, double[] Knots) Cut(RoundedSplineControl[] controls,
        ReadOnlySpan<double> knots, int degree, int columns, double parameter, bool keepUpper)
    {
        var (_, insertions, leftCount, rightStart, leftKnots, rightKnots) =
            SplineKnots.PrepareCurveSplit(knots, degree, parameter, 0);
        if (insertions != 0)
        {
            var refined = new RoundedSplineControl[checked(controls.Length + insertions * columns)];
            Span<double> copies = insertions <= 64 ? stackalloc double[insertions] : new double[insertions];
            copies.Fill(parameter);
            SplineKnots.RefineCurve(knots, degree, copies, new IntervalControlRows(controls, refined, columns));
            controls = refined;
        }
        return keepUpper ? (controls[(rightStart * columns)..], rightKnots) :
            (controls[..(leftCount * columns)], leftKnots);
    }

    internal static RoundedSplineControl[] ClipSurface(RoundedSplineControl[] controls, ReadOnlySpan<double> knotsU,
        ReadOnlySpan<double> knotsV, int degreeU, int degreeV, Bounds2d domain)
    {
        var columns = knotsV.Length - degreeV - 1;
        controls = Clip(controls, knotsU, degreeU, columns, domain.U);
        if (domain.V.Min == knotsV[degreeV] && domain.V.Max == knotsV[^(degreeV + 1)])
            return controls;

        var rows = controls.Length / columns;
        var transposed = new RoundedSplineControl[controls.Length];
        for (var u = 0; u < rows; u++)
        for (var v = 0; v < columns; v++)
            transposed[v * rows + u] = controls[u * columns + v];
        return Clip(transposed, knotsV, degreeV, rows, domain.V);
    }

    internal static bool TryEnclose(ReadOnlySpan<RoundedSplineControl> controls, double scale, out Bounds3d bounds)
    {
        bounds = default;
        if (controls.IsEmpty)
            return false;
        var nx = new Interval(double.PositiveInfinity, double.NegativeInfinity);
        var ny = nx;
        var nz = nx;
        foreach (var control in controls)
        {
            if (!(control.Weight.Low > 0) || !control.Weight.IsFinite)
                return false;
            var p = new RoundedVector3d(control.X.TightDivide(control.Weight), control.Y.TightDivide(control.Weight),
                control.Z.TightDivide(control.Weight));
            if (!p.IsFinite)
                return false;
            nx = nx.Hull(p.X);
            ny = ny.Hull(p.Y);
            nz = nz.Hull(p.Z);
        }
        return TryMakeBounds(nx.TightMultiply(scale), ny.TightMultiply(scale), nz.TightMultiply(scale), out bounds);
    }

    internal static bool TryMakeBounds(Interval x, Interval y, Interval z, out Bounds3d bounds)
    {
        bounds = default;
        if (!(x.IsFinite && y.IsFinite && z.IsFinite))
            return false;
        var volume = new Bounds3d(x.Low, y.Low, z.Low, x.High, y.High, z.High);
        if (!(volume.IsDefined && volume.IsBounded))
            return false;
        bounds = volume;
        return true;
    }

    private readonly struct IntervalControlRows(RoundedSplineControl[] source, RoundedSplineControl[] target, int columns)
        : SplineKnots.IRefinementControls
    {
        public void CopyFromSource(int from, int to, int count) =>
            source.AsSpan(from * columns, count * columns).CopyTo(target.AsSpan(to * columns));

        public void CopyWithinTarget(int from, int to) =>
            target.AsSpan(from * columns, columns).CopyTo(target.AsSpan(to * columns, columns));

        public void Blend(int index, double leftDistance, double rightDistance, double width)
        {
            if (rightDistance == 0)
                return;
            if (leftDistance == 0)
            {
                CopyWithinTarget(index + 1, index);
                return;
            }
            // These distances were formed by a rounded subtraction of stored knots.
            var fraction = Interval.Outward(rightDistance, rightDistance).TightDivide(Interval.Outward(width, width));
            fraction = new(Math.Max(0, fraction.Low), Math.Min(1, fraction.High));
            var first = index * columns;
            for (var column = 0; column < columns; column++)
            {
                var row = first + column;
                target[row] = RoundedSplineControl.Blend(target[row], target[row + columns], fraction);
            }
        }
    }
}
