// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts solidcore/src/query/curve_surface_gap/cone_residual.rs::cone_curve_gap_bound.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    private static bool TryCertifyRadialBezier(ICurve3d curve, Frame3d frame, double radius, double slope,
        Bounds2d domain, double tolerance)
    {
        if (curve is not BSplineCurve { Degree: >= 1 and <= 8, IsClamped: true } spline ||
            spline.ControlPoints.Length != spline.Degree + 1 || !double.IsNormal(spline.DomainEnd - spline.DomainStart))
            return false;

        var origin = Vector.From(frame.Origin);
        var x = Vector.From(frame.XAxis);
        var y = Vector.From(frame.YAxis);
        // Use the rounded cross product actually used by RadialSurfaceEvaluation as the third stored axis.
        var z = Vector.From(frame.XAxis.Cross(frame.YAxis));
        var cross = x.Cross(y);
        var determinant = z.Dot(cross);
        if (!(determinant.Low > 0 && determinant.IsFinite))
            return false;
        var dualX = y.Cross(z) / determinant;
        var dualY = z.Cross(x) / determinant;
        var dualZ = cross / determinant;

        var controls = spline.ControlPoints;
        var weights = spline.Weights;
        var weightScale = 1d;
        if (!weights.IsEmpty)
        {
            weightScale = 0;
            foreach (var weight in weights)
                weightScale = Math.Max(weightScale, weight);
        }
        Span<Interval> w = stackalloc Interval[controls.Length];
        Span<Interval> hx = stackalloc Interval[controls.Length];
        Span<Interval> hy = stackalloc Interval[controls.Length];
        Span<Interval> hr = stackalloc Interval[controls.Length];
        Span<Point2Interval> directions = stackalloc Point2Interval[controls.Length];
        var height = default(Interval);
        var leastWeight = 1d;
        var worldMagnitude = 0d;
        for (var i = 0; i < controls.Length; i++)
        {
            var control = Vector.From(controls[i]);
            var offset = control - origin;
            var local = new Vector(offset.Dot(dualX), offset.Dot(dualY), offset.Dot(dualZ));
            w[i] = weights.IsEmpty ? 1 : ((Interval)weights[i]).TightDivide(weightScale);
            if (!(local.IsFinite && w[i].Low > 0 && double.IsNormal(w[i].Low)))
                return false;
            leastWeight = Math.Min(leastWeight, w[i].Low);
            worldMagnitude = Math.Max(worldMagnitude, RadialComponentSum(control).High);
            directions[i] = new(local.X, local.Y);
            height = i == 0 ? local.Z : height.Hull(local.Z);
            hx[i] = local.X.TightMultiply(w[i]);
            hy[i] = local.Y.TightMultiply(w[i]);
            hr[i] = ((Interval)radius).TightAdd(local.Z.TightMultiply(slope)).TightMultiply(w[i]);
        }

        if (!TryEncloseRadialSector(directions, domain.U, out var sector))
            return false;
        var radii = ((Interval)radius).TightAdd(height.TightMultiply(slope));
        if (!(radii.Low > 0 && radii.IsFinite))
            return false;

        // For a positive denominator the quotient lies in the hull of its Bernstein coefficient ratios.
        var xx = RoundedBernstein.Product(hx, hx);
        var yy = RoundedBernstein.Product(hy, hy);
        var rr = RoundedBernstein.Product(hr, hr);
        var ww = RoundedBernstein.Product(w, w);
        var residual = default(Interval);
        for (var i = 0; i < ww.Length; i++)
        {
            if (!(ww[i].Low > 0))
                return false;
            var entry = xx[i].TightAdd(yy[i]).TightSubtract(rr[i]).TightDivide(ww[i]);
            if (!entry.IsFinite)
                return false;
            residual = i == 0 ? entry : residual.Hull(entry);
        }
        // Convert the difference of squared radii back to a distance, keeping the same-height witness.
        var minimumRadius = (Interval)radii.Low;
        var rhoSquared = minimumRadius.Square().TightAdd(residual.Low);
        var minimumRho = rhoSquared.Low > 0 ? Vector.SquareRoot(rhoSquared).Low : 0;
        var radialGap = ((Interval)residual.Magnitude).TightDivide(minimumRadius.TightAdd(minimumRho));
        var angularClamp = SupportOutside(sector, domain.U);
        var axialClamp = SupportOutside(height, domain.V);
        var projectedGap = radialGap.TightAdd(((Interval)radii.High).TightMultiply(angularClamp))
            .TightAdd(((Interval)1).TightAdd(Math.Abs(slope)).TightMultiply(axialClamp));

        // The dual coordinates reconstruct the point exactly. Enclose the frame's operator norm by its Gram defect.
        var gram = (x.Dot(x) - 1).Square() + (y.Dot(y) - 1).Square() + (z.Dot(z) - 1).Square() +
            2 * (x.Dot(y).Square() + x.Dot(z).Square() + y.Dot(z).Square());
        var frameScale = Vector.SquareRoot(1 + Vector.SquareRoot(gram));
        var witnessHeight = ((Interval)height.Magnitude).TightAdd(axialClamp);
        var witnessAngle = ((Interval)sector.Magnitude).TightAdd(angularClamp);
        var rounding = BoundRadialBezierEvaluation(spline.Degree, worldMagnitude, leastWeight, origin, x, y, z,
            radius, slope, witnessHeight, witnessAngle);
        return frameScale.TightMultiply(projectedGap).TightAdd(rounding).High <= tolerance;
    }

    private static bool TryEncloseRadialSector(ReadOnlySpan<Point2Interval> directions, ParameterInterval domain, out Interval sector)
    {
        sector = default;
        var anchor = Direction(directions[0]);
        var lo = anchor;
        var hi = anchor;
        foreach (var direction in directions[1..])
        {
            var angle = anchor + Math.IEEERemainder(Direction(direction) - anchor, Math.Tau);
            lo = Math.Min(lo, angle);
            hi = Math.Max(hi, angle);
        }
        var shift = Math.Round((domain.Midpoint - (.5 * lo + .5 * hi)) / Math.Tau) * Math.Tau;
        lo += shift;
        hi += shift;

        // The angles above propose a branch only. Both certified determinant signs prove that each
        // radial control lies inside the same convex wedge, including on a shifted angular chart.
        var padding = Math.BitIncrement(128 * (double.BitIncrement(1d) - 1) * Math.Max(1, Math.Max(Math.Abs(lo), Math.Abs(hi))));
        lo = Math.BitDecrement(lo - padding);
        hi = Math.BitIncrement(hi + padding);
        if (!(lo < hi && ((Interval)hi - lo).High < Math.PI) ||
            !CertifiedCurveSegments.TrySinCos(lo, out var lower) || !CertifiedCurveSegments.TrySinCos(hi, out var upper))
            return false;
        foreach (var direction in directions)
            if (!((lower.Cos * direction.Y - lower.Sin * direction.X).Low > 0 &&
                  (upper.Sin * direction.X - upper.Cos * direction.Y).Low > 0))
                return false;
        sector = new(lo, hi);
        return true;

        static double Direction(Point2Interval v) => Math.Atan2(Vector.Middle(v.Y), Vector.Middle(v.X));
    }

    private static Interval BoundRadialBezierEvaluation(int degree, double worldMagnitude, double leastWeight,
        Vector origin, Vector x, Vector y, Vector z, double radius, double slope, Interval height, Interval angle)
    {
        // The clamped span has nonnegative basis recurrences. Include their rounding, weight
        // normalization, the denominator's lower bound and the Cartesian weighted sum.
        var sourceError = (RadialGamma(64 * (degree + 1)) * worldMagnitude + (64 * (degree + 1)) * double.Epsilon) /
            leastWeight;
        var radialAxes = (Interval)SupportNorm(x) + SupportNorm(y);
        var axialAxis = (Interval)SupportNorm(z);
        var radiusMagnitude = (Interval)radius + Math.Abs(slope) * height;
        var positionMagnitude = RadialComponentSum(origin) + axialAxis * height + radialAxes * radiusMagnitude;
        var heightSpeed = axialAxis + radialAxes * Math.Abs(slope);
        var angleSpeed = radialAxes * radiusMagnitude;
        var formulaError = RadialGamma(16) * positionMagnitude;
        // Rounding the witness parameters cannot move a clamped coordinate by more than one ulp.
        // Allow two ulps for each libm circular value, as in the pinned radial certificate.
        var heightError = RadialGamma(1) * height + double.Epsilon;
        var angleError = RadialGamma(1) * angle + 4 * (double.BitIncrement(1d) - 1);
        if (!(((Interval)worldMagnitude + sourceError).IsFinite && (positionMagnitude + formulaError).IsFinite &&
              ((heightSpeed + angleSpeed) * (1 + RadialGamma(16))).IsFinite))
            return Interval.Whole;
        return sourceError + formulaError + heightSpeed * heightError + angleSpeed * angleError;
    }

    private static Interval RadialGamma(int count) => Math.BitIncrement(CertifiedGeometry.Gamma(count));

    private static Interval RadialComponentSum(Vector value) => (Interval)value.X.Magnitude + value.Y.Magnitude + value.Z.Magnitude;

    private readonly record struct Point2Interval(Interval X, Interval Y);
}
