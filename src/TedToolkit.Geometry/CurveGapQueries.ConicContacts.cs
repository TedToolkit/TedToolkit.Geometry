// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts conic_parts and conic_coefficients in curve/curve/p8.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    private static bool ConicSeparatesContacts(ICurve3d conic, ParameterInterval conicRange,
        ICurve3d other, ParameterInterval otherRange)
    {
        const int maximumPieces = 64;
        if (!TryGetConicContactForms(conic, out var forms) || !IsInside(conic, conicRange) ||
            !CertifiedCurveSegments.TryRead(conic, conicRange, reversed: false, subdivisionDepth: 0, out var conicNets))
            return false;
        if (!TryReadContactSpans(other, otherRange, out var pieces, out _) &&
            (!TryGetConicContactForms(other, out _) || !IsInside(other, otherRange) ||
             !CertifiedCurveSegments.TryRead(other, otherRange, reversed: false, subdivisionDepth: 0, out pieces)))
            return false;
        if (pieces.Exists(piece => piece.Length < 2))
            return false;

        var bound = 0d;
        var minimumWeight = double.PositiveInfinity;
        foreach (var piece in conicNets)
        {
            foreach (var value in ImplicitNumerator(piece, forms))
                bound = Math.Max(bound, value.Magnitude);
            foreach (var control in piece)
                minimumWeight = Math.Min(minimumWeight, control.Weight.Low);
        }
        if (!(minimumWeight > 0) ||
            !((Interval)bound).TightDivide(((Interval)minimumWeight).Square()).IsFinite)
            return false;

        while (pieces.Count <= maximumPieces)
        {
            // An encounter with the conic lies in its implicit residual band.
            // A strictly monotone numerator passes through that band at most once.
            if (HasMonotoneImplicitNumerator(pieces, forms))
                return true;
            if (pieces.Count > maximumPieces / 2)
                break;
            var next = new List<RoundedSplineControl[]>(2 * pieces.Count);
            foreach (var piece in pieces)
            {
                var (left, right) = BSplineSurface.BisectControlGrid(piece, piece.Length - 1, 0, alongU: true);
                next.Add(left);
                next.Add(right);
            }
            pieces = next;
        }
        return false;

        static bool IsInside(ICurve3d curve, ParameterInterval range) =>
            curve.DomainStart <= range.Min && range.Length > 0 && double.IsFinite(range.Length) && range.Max <= curve.DomainEnd;
    }

    private static bool TryGetConicContactForms(ICurve3d curve, out ConicContactForms forms)
    {
        forms = default;
        var projected = curve as ProjectedCurve3d;
        var source = projected?.SourceCurve ?? curve;
        while (source is MappedParameterCurve3d mapped)
            source = mapped.Source;
        var (frame, a, b) = source switch
        {
            Circle3d circle => (circle.Frame, circle.Radius, circle.Radius),
            CircularArc3d arc => (arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius),
            Ellipse3d ellipse => (ellipse.Frame, ellipse.XRadius, ellipse.YRadius),
            EllipticalArc3d arc => (arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius),
            _ => (default, 0d, 0d),
        };
        if (!(a > 0 && b > 0))
            return false;
        var center = new RoundedVector3d(frame.Origin);
        var x = new RoundedVector3d(frame.XAxis);
        var y = new RoundedVector3d(frame.YAxis);
        var normal = x.Cross(y);
        if (projected is not null)
        {
            if (!projected.Projection.TryGetParallelDirections(out _, out var direction, out _))
                return false;
            var ray = new RoundedVector3d(direction);
            var alignment = normal.Dot(ray);
            var threshold = normal.Length() * ray.Length() * .001;
            if (!(Math.Max(alignment.Low, -alignment.High) > threshold.High))
                return false;
            center = MapProjected(projected, center, 1);
            x = MapProjected(projected, x, 0);
            y = MapProjected(projected, y, 0);
            normal = x.Cross(y);
        }
        var determinant = normal.LengthSquared();
        if (!(determinant.IsFinite && determinant.Low > 0))
            return false;
        // Dual axes recover the authored frame coefficients after a projection skews the basis.
        forms = new(center, y.Cross(normal) / (determinant * a), normal.Cross(x) / (determinant * b));
        return forms.Center.IsFinite && forms.First.IsFinite && forms.Second.IsFinite;
    }

    private static RoundedVector3d MapProjected(ProjectedCurve3d curve, RoundedVector3d vector, double weight)
    {
        var control = curve.ProjectControl(new(vector.X, vector.Y, vector.Z, weight));
        return new(control.X, control.Y, control.Z);
    }

    private static bool HasMonotoneImplicitNumerator(List<RoundedSplineControl[]> pieces, ConicContactForms forms)
    {
        var direction = 0;
        foreach (var piece in pieces)
        {
            var coefficients = ImplicitNumerator(piece, forms);
            for (var i = 1; i < coefficients.Length; i++)
            {
                var step = coefficients[i].TightSubtract(coefficients[i - 1]);
                var sign = step.Low > 0 ? 1 : step.High < 0 ? -1 : 0;
                if (sign == 0 || direction != 0 && sign != direction)
                    return false;
                direction = sign;
            }
        }
        return direction != 0;
    }

    private static Interval[] ImplicitNumerator(RoundedSplineControl[] controls, ConicContactForms forms)
    {
        var x = new Interval[controls.Length];
        var y = new Interval[controls.Length];
        var weight = new Interval[controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            var centered = TightDifference(new(control.X, control.Y, control.Z), forms.Center * control.Weight);
            x[i] = centered.Dot(forms.First);
            y[i] = centered.Dot(forms.Second);
            weight[i] = control.Weight;
        }

        var numerator = RoundedBernstein.Product(x, x);
        var second = RoundedBernstein.Product(y, y);
        var denominator = RoundedBernstein.Product(weight, weight);
        for (var i = 0; i < numerator.Length; i++)
            numerator[i] = numerator[i].TightAdd(second[i]).TightSubtract(denominator[i]);
        return numerator;
    }

    private readonly record struct ConicContactForms(RoundedVector3d Center, RoundedVector3d First, RoundedVector3d Second);
}
