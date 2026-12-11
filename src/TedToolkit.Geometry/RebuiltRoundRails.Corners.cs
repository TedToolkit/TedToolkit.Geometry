// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fillet_curve_corners and corner_angle in blend/fillet_standard_solver/touch_circle.rs.

namespace TedToolkit.Geometry;

public sealed partial record RebuiltRoundRails
{
    /// <summary>Finds interior knots of the first contact rail where the centerline or either rail turns.</summary>
    /// <param name="angularTolerance">The requested tangent-angle threshold in radians, limited to half a degree.</param>
    /// <param name="cancellationToken">Cancels the knot scan.</param>
    /// <returns>Distinct parameters in increasing order, excluding the endpoint tolerance zones.</returns>
    public double[] GetCornerParameters(double angularTolerance = Math.PI / 360, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        double threshold = Math.Min(angularTolerance, Math.PI / 360);
        var start = FirstRail.DomainStart;
        var end = FirstRail.DomainEnd;
        var margin = 1e-6 * (1 + Math.Abs(start) + Math.Abs(end));
        List<double> corners = [];
        double previous = double.NaN;
        foreach (var t in FirstRail.Knots)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (t == previous)
                continue;
            previous = t;
            if (t < start + margin || t > end - margin)
                continue;
            if (Turns(Centerline, t, threshold) || Turns(FirstRail, t, threshold) || Turns(SecondRail, t, threshold))
                corners.Add(t);
        }
        return [.. corners];
    }

    private static bool Turns(BSplineCurve curve, double t, double threshold)
    {
        if (t < curve.DomainStart || t > curve.DomainEnd)
            return false;
        var right = curve.EvaluateWithDerivative(t, SplineKnotSide.Right).Derivative;
        var left = curve.EvaluateWithDerivative(t, SplineKnotSide.Left).Derivative;
        var rr = right.LengthSquared;
        var ll = left.LengthSquared;
        if (rr < 1e-24 || ll < 1e-24)
            return false;
        // The source's first guard is strict; Vec3::angle_between then rejects equality.
        if (rr == 1e-24 || ll == 1e-24)
            throw new ArithmeticException("A tangent at the turning knot has zero length at the model scale.");
        var dot = right.Dot(left);
        double cosineSquared = dot * dot / rr / ll;
        double cosine = (dot < 0 ? -1 : 1) * Math.Sqrt(cosineSquared);
        double angle;
        if (cosineSquared < .81)
            angle = Math.Acos(Math.Clamp(cosine, -1, 1));
        else
        {
            double sine = Math.Sqrt(right.Cross(left).LengthSquared / rr / ll);
            double acute = Math.Asin(Math.Clamp(sine, -1, 1));
            angle = cosine < 0 ? Math.PI - acute : acute;
        }
        return angle > threshold;
    }
}
