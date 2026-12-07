// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts hausdorff_about_circle in solidcore/src/nurbs/circle_deviation.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Bounds the bidirectional Hausdorff distance of two spline arcs using a shared reference circle.</summary>
    /// <param name="other">The second continuous polynomial or positive-weight rational spline.</param>
    /// <param name="interval">The finite increasing interval on this spline.</param>
    /// <param name="otherInterval">The finite increasing interval on the second spline.</param>
    /// <param name="reference">The circle the two arcs run along, with a positive radius.</param>
    /// <param name="bound">The outward model-space distance on success.</param>
    /// <returns>True when both curves fit a common open half-turn and the distance can be enclosed.</returns>
    /// <remarks>The curves may run in either direction and use different parameterizations. Degrees 1 through 17 are supported.</remarks>
    /// <exception cref="ArgumentNullException">The second spline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval is empty or outside the spline's chart.</exception>
    public bool TryGetCircularHausdorffBound(BSplineCurve other, ParameterInterval interval, ParameterInterval otherInterval,
        Circle3d reference, out double bound)
    {
        ArgumentNullException.ThrowIfNull(other);
        RequireCircularRange(this, interval, nameof(interval));
        RequireCircularRange(other, otherInterval, nameof(otherInterval));
        bound = 0;
        if (!TryMakeCircleCoordinates(reference, out var coordinates) ||
            !TryEncloseCircularArc(this, interval, coordinates, out var a) ||
            !TryEncloseCircularArc(other, otherInterval, coordinates, out var b))
            return false;

        var middle = a.Start + a.End;
        if (!(middle.Dot(b.Start).Low > 0 && middle.Dot(b.End).Low > 0))
            return false;
        var chords = Math.Max((a.Start - b.Start).ScaledLength().High, (a.End - b.End).ScaledLength().High);
        var result = (((Interval)a.Distance + b.Distance + chords) * coordinates.Stretch * reference.Radius).High;
        if (!double.IsFinite(result))
            return false;
        bound = result;
        return true;
    }

    private static void RequireCircularRange(BSplineCurve curve, ParameterInterval range, string name)
    {
        if (!(curve.DomainStart <= range.Min && range.Min < range.Max && range.Max <= curve.DomainEnd && double.IsFinite(range.Length)))
            throw new ArgumentOutOfRangeException(name);
    }

    private static bool TryMakeCircleCoordinates(Circle3d circle, out CircularCoordinates coordinates)
    {
        coordinates = default;
        if (!(circle.Radius >= 1e-90 && double.IsFinite(circle.Radius)))
            return false;
        var x = new RoundedVector3d(circle.Frame.XAxis);
        var y = new RoundedVector3d(circle.Frame.YAxis);
        var z = new RoundedVector3d(circle.Frame.ZAxis);
        var yz = y.Cross(z);
        var zy = z.Cross(x);
        var xy = x.Cross(y);
        var determinant = x.Dot(yz);
        if (!(determinant.Low > 0))
            return false;
        var defect = Math.Max((x.Dot(x) - 1).Magnitude, Math.Max((y.Dot(y) - 1).Magnitude, (z.Dot(z) - 1).Magnitude));
        defect = Math.Max(defect, Math.Max(x.Dot(y).Magnitude, Math.Max(y.Dot(z).Magnitude, z.Dot(x).Magnitude)));
        if (!(defect <= 1d / 6))
            return false;
        var stretch = Math.BitIncrement(Math.Sqrt((1 + 3 * (Interval)defect).High));
        var divisor = determinant * circle.Radius;
        coordinates = new(new(circle.Center), yz / divisor, zy / divisor, xy / divisor, stretch);
        return true;
    }

    private static bool TryEncloseCircularArc(BSplineCurve curve, ParameterInterval range, CircularCoordinates coordinates,
        out CircularArcEnvelope arc)
    {
        arc = default;
        if (curve.Degree is < 1 or > MaximumDeviationDegree)
            return false;
        for (var i = curve.Degree + 1; i < curve.ControlPoints.Length; i++)
            if (curve.Knots[i] == curve.Knots[i - curve.Degree] && range.Contains(curve.Knots[i]))
                return false;
        if (!CertifiedCurveSegments.TryRead(curve, range, reversed: false, subdivisionDepth: 0, out var parts))
            return false;

        var start = Planar(coordinates.Map(parts[0][0]));
        var end = Planar(coordinates.Map(parts[^1][^1]));
        if (!TryUnit(start, out start) || !TryUnit(end, out end))
            return false;
        var sense = start.Cross(end).Z;
        if (sense.High < 0)
            (start, end) = (end, start);
        else if (!(sense.Low > 0))
            return false;
        var middle = start + end;
        var outOfPlane = 0d;
        var overshoot = 0d;
        Interval? residual = null;
        var budget = 8192;
        foreach (var part in parts)
        {
            var x = new Interval[part.Length];
            var y = new Interval[part.Length];
            var weights = new Interval[part.Length];
            var scale = part.Max(control => control.Weight.High);
            if (!(scale > 0 && double.IsFinite(scale)))
                return false;
            for (var i = 0; i < part.Length; i++)
            {
                var mapped = coordinates.Map(part[i]);
                var weight = part[i].Weight;
                if (!(weight.Low > 0) || !mapped.IsFinite)
                    return false;
                var position = mapped / weight;
                var projected = Planar(position);
                if (!(middle.Dot(projected).Low > 0))
                    return false;
                outOfPlane = Math.Max(outOfPlane, position.Z.Magnitude);
                overshoot = Math.Max(overshoot, Math.Max(end.Cross(projected).Z.High, projected.Cross(start).Z.High));
                x[i] = mapped.X.TightDivide(scale);
                y[i] = mapped.Y.TightDivide(scale);
                weights[i] = weight.TightDivide(scale);
            }

            var xx = RoundedBernstein.Product(x, x);
            var yy = RoundedBernstein.Product(y, y);
            var ww = RoundedBernstein.Product(weights, weights);
            for (var i = 0; i < xx.Length; i++)
                xx[i] = xx[i].TightAdd(yy[i]).TightSubtract(ww[i]);
            if (!TryBoundCircleResidual(xx, ww, ref budget, out var span))
                return false;
            residual = residual is { } preceding ? preceding.Hull(span) : span;
        }

        if (residual is not { } enclosure)
            return false;
        var square = (1 + enclosure).Low;
        if (!(square > 0))
            return false;
        var minimumRadius = Math.BitDecrement(Math.Sqrt(square));
        if (!(minimumRadius > 0))
            return false;
        var radialError = (Interval)enclosure.Magnitude / (1 + (Interval)minimumRadius);
        // Outside either endpoint's angle, the end chord contributes lateral
        // distance and an extra radial sag of at most overshoot² / minimumRadius.
        var corner = radialError + ((Interval)overshoot).Square() / minimumRadius;
        var bound = new RoundedVector3d(corner, overshoot, outOfPlane).ScaledLength().High;
        if (!double.IsFinite(bound))
            return false;
        arc = new(start, end, bound);
        return true;
    }

    private static bool TryBoundCircleResidual(Interval[] numerator, Interval[] denominator, ref int budget, out Interval bound)
    {
        bound = default;
        Interval? accepted = null;
        var pending = new Stack<(Interval[] Numerator, Interval[] Denominator, int Depth)>();
        pending.Push((numerator, denominator, 0));
        while (pending.TryPop(out var item))
        {
            var span = item.Numerator[0].TightDivide(item.Denominator[0]);
            var ends = span.Hull(item.Numerator[^1].TightDivide(item.Denominator[^1]));
            for (var i = 1; i < item.Numerator.Length; i++)
                span = span.Hull(item.Numerator[i].TightDivide(item.Denominator[i]));
            if (!span.IsFinite)
                return false;
            if (budget > 0 && item.Depth < 20 && span.Magnitude > 1.001 * ends.Magnitude + 1e-12)
            {
                budget--;
                var (a, b) = Bisect(item.Numerator);
                var (c, d) = Bisect(item.Denominator);
                pending.Push((a, c, item.Depth + 1));
                pending.Push((b, d, item.Depth + 1));
            }
            else
                accepted = accepted is { } preceding ? preceding.Hull(span) : span;
        }
        bound = accepted.GetValueOrDefault();
        return accepted.HasValue;

        static (Interval[] Left, Interval[] Right) Bisect(Interval[] coefficients)
        {
            var work = coefficients.ToArray();
            var left = new Interval[work.Length];
            var right = new Interval[work.Length];
            left[0] = work[0];
            right[^1] = work[^1];
            for (var row = 1; row < work.Length; row++)
            {
                for (var i = 0; i < work.Length - row; i++)
                    work[i] = .5 * work[i] + .5 * work[i + 1];
                left[row] = work[0];
                right[work.Length - row - 1] = work[work.Length - row - 1];
            }
            return (left, right);
        }
    }

    private static RoundedVector3d Planar(RoundedVector3d value) => new(value.X, value.Y, default);

    private static bool TryUnit(RoundedVector3d value, out RoundedVector3d unit)
    {
        var length = value.ScaledLength();
        unit = length.Low > 0 ? value / length : default;
        return length.Low > 0 && unit.IsFinite;
    }

    private readonly record struct CircularArcEnvelope(RoundedVector3d Start, RoundedVector3d End, double Distance);

    private readonly record struct CircularCoordinates(RoundedVector3d Center,
        RoundedVector3d X, RoundedVector3d Y, RoundedVector3d Z, double Stretch)
    {
        internal RoundedVector3d Map(RoundedSplineControl control)
        {
            var relative = new RoundedVector3d(control.X, control.Y, control.Z) - Center * control.Weight;
            return new(relative.Dot(X), relative.Dot(Y), relative.Dot(Z));
        }
    }
}
