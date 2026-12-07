// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edgeuse/p2.rs::has_dog_leg_near_pole and geom/geom_utility/p1.rs::is_dog_leg.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static int? FindPoleTrimTurn(BSplineCurve curve, bool isPolynomial, SurfaceBoundarySides poles, Bounds2d domain,
        CancellationToken cancellationToken)
    {
        var points = curve.ControlPoints;
        if (isPolynomial && IsPiecewiseCubic(curve))
        {
            var last = points.Length - 4;
            if (IsNearPole(points[0]) && HasCubicTurn(points[..4]))
                return 1;
            if (IsNearPole(points[^1]) && HasCubicTurn(points[last..]))
                return last + 1;
            return null;
        }

        const double radians = Math.PI / 180;
        var axis = new Vector3d(1, 0, 0);
        for (var i = 1; i < points.Length - 1; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!IsNearPole(points[i]) || !TryDirection(points[i - 1], points[i], out var incoming) ||
                !TryDirection(points[i], points[i + 1], out var outgoing) || incoming.AngleTo(outgoing) <= 50 * radians)
                continue;

            // The native interior check compares with the U direction at both U and V poles.
            var a = axis.AngleTo(incoming) / radians;
            var b = axis.AngleTo(outgoing) / radians;
            if ((Math.Min(a, 180 - a) <= 10 && b is >= 35 and <= 145) ||
                (Math.Min(b, 180 - b) <= 10 && a is >= 35 and <= 145))
                return i;
        }
        return null;

        bool IsNearPole(Point3d p) =>
            ((poles & SurfaceBoundarySides.MinimumU) != 0 && Math.Abs(p.X - domain.Min.X) < domain.Width / 50) ||
            ((poles & SurfaceBoundarySides.MaximumU) != 0 && Math.Abs(p.X - domain.Max.X) < domain.Width / 50) ||
            ((poles & SurfaceBoundarySides.MinimumV) != 0 && Math.Abs(p.Y - domain.Min.Y) < domain.Height / 50) ||
            ((poles & SurfaceBoundarySides.MaximumV) != 0 && Math.Abs(p.Y - domain.Max.Y) < domain.Height / 50);

        static bool HasCubicTurn(ReadOnlySpan<Point3d> controls)
        {
            const double perpendicularSlack = 35 * Math.PI / 180;
            const double parallelSlack = Math.PI / 4;
            if (!TryDirection(controls[0], controls[1], out var first) ||
                !TryDirection(controls[1], controls[2], out var middle) ||
                !TryDirection(controls[2], controls[3], out var last) ||
                !TryDirection(controls[0], controls[3], out var chord))
                return false;
            var chordAngle = middle.AngleTo(chord);
            return first.AngleTo(last) < parallelSlack && Math.Min(chordAngle, Math.PI - chordAngle) < parallelSlack &&
                Math.Abs(first.AngleTo(middle) - Math.PI / 2) < perpendicularSlack &&
                Math.Abs(last.AngleTo(middle) - Math.PI / 2) < perpendicularSlack;
        }

        static bool TryDirection(Point3d start, Point3d end, out Vector3d direction) =>
            new Vector3d(end.X - start.X, end.Y - start.Y, 0).TryGetLengthAndDirection(out var length, out direction) &&
            length > EdgeValidationZero;
    }

    private static bool IsPiecewiseCubic(BSplineCurve curve)
    {
        if (curve.Degree != 3)
            return false;
        var knots = curve.Knots;
        var start = 0;
        while (start < knots.Length)
        {
            var end = start + 1;
            while (end < knots.Length && knots[end] == knots[start])
                end++;
            var expected = start == 0 || end == knots.Length ? 4 : 3;
            if (end - start != expected)
                return false;
            start = end;
        }
        return true;
    }

    private static bool HasPolynomialTrimControls(ICurve3d curve) => curve switch
    {
        BoundedUvCurve bounded => HasPolynomialTrimControls(bounded.Source),
        BSplineCurve2d => true,
        BSplineCurve spline => spline.Weights.IsEmpty,
        _ => false,
    };
}
