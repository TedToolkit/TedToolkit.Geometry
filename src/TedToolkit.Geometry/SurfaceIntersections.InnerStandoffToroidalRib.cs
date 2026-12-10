// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the compensated tangent-end section of SolidCore's blend/fillet_geom/tangent_end_rib.rs (#20421).

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static InnerStandoffTorusRib? TryCreateInnerStandoffTorusRib(TorusFaceLabel torus, Bounds2d angles,
        PlanarSurface3d cap, double tolerance, double allowance)
    {
        if (!(double.IsFinite(tolerance) && tolerance > 0 && double.IsFinite(allowance) && allowance > tolerance &&
              torus.MajorRadius > torus.MinorRadius && torus.MinorRadius > 0) || torus.TubeStartRadians != Math.PI ||
            angles.Min != default || angles.V.Max != Math.PI / 2 ||
            !cap.AxisU.TryNormalizeDirection(out var planeU) || !cap.AxisV.TryNormalizeDirection(out var planeV) ||
            !planeU.Cross(planeV).TryNormalizeDirection(out var planeNormal))
            return null;

        // This branch grows inward from the first U boundary of a single clamped quarter tube.
        // The cap may have either normal sense, but its outward radial direction must align with that boundary.
        var axis = torus.Frame.XAxis;
        if (planeNormal.Dot(axis) < 0)
            planeNormal = planeNormal.Scale(-1);
        var radial = new RoundedVector3d(axis);
        var fromCenter = new RoundedVector3d(cap.Origin) - new RoundedVector3d(torus.Frame.Origin);
        var directionGap = (new RoundedVector3d(planeNormal) - radial).ScaledLength();
        var radius = ((Interval)torus.MajorRadius).TightSubtract(torus.MinorRadius);
        var directionDebit = directionGap.TightMultiply(fromCenter.ScaledLength().TightAdd(torus.MajorRadius).TightAdd(torus.MinorRadius));
        if (!directionDebit.IsFinite || directionDebit.High > tolerance / 8)
            return null;
        var depth = radius.TightSubtract(fromCenter.Dot(radial));
        var magnitude = depth.Magnitude;
        var minimumDepth = depth.Low > 0 ? depth.Low : -depth.High;
        var separation = ((Interval)minimumDepth).TightSubtract(directionDebit).Low;
        var cornerScale = Math.Max(cap.Origin.MaximumMagnitude, Math.Max(torus.Frame.Origin.MaximumMagnitude, torus.MajorRadius));
        if (CoincidenceTolerance.IsWithinContact(separation, 0, cornerScale) ||
            !(magnitude < torus.MinorRadius / 1024 && ((Interval)magnitude).TightAdd(directionDebit).High < allowance))
            return null;
        if (depth.High < 0)
        {
            // Bound the outside section's angular derivative away from reversal. With
            // b = 2(1 - sqrt(.5)), its sufficient condition is |depth|(2R + rb) < rR(2 - b).
            var b = ((Interval)2).TightSubtract(InnerStandoffTorusRib.QuarterWeight.TightMultiply(2));
            var added = ((Interval)magnitude).TightMultiply(radius.TightMultiply(2).TightAdd(b.TightMultiply(torus.MinorRadius)));
            var available = radius.TightMultiply(torus.MinorRadius).TightMultiply(((Interval)2).TightSubtract(b));
            if (!(added.High < available.Low))
                return null;
        }

        var chart = SurfaceSplineForm.Create(torus, angles);
        if (chart.ModeledDomain.Min != default || chart.ModeledDomain.V.Max != 1)
            return null;
        var result = new InnerStandoffTorusRib(chart.ModeledDomain, radius, torus.MinorRadius, depth);
        return result.TryEncloseParameters(new(1, 1), out var far, out _) &&
            far.High < Math.Min(1, chart.ModeledDomain.U.Max) ? result : null;
    }

    internal sealed class InnerStandoffTorusRib(Bounds2d domain, Interval innerRadius, double minorRadius, Interval depth)
    {
        internal static readonly Interval QuarterWeight = EncloseSquareRoot(.5);
        internal static readonly Interval HalfAngleTangent = EncloseSquareRoot(2).TightSubtract(1);

        internal Interval InnerRadius => innerRadius;
        internal double MinorRadius => minorRadius;
        internal Interval Standoff => depth;

        internal bool TryReadParameters(double t, out Point2d uv, out Vector2d derivative)
        {
            uv = default;
            derivative = default;
            if (!TryEncloseParameters(t, out var u, out var rate))
                return false;
            uv = new(t == 0 ? 0 : Midpoint(u), t);
            derivative = new(Midpoint(rate), 1);
            return domain.Contains(uv);
        }

        // Encloses U(t) and its derivative with respect to the retained rational tube clock V=t.
        // Absolute translation never enters the parameter derivatives.
        internal bool TryEncloseParameters(Interval t, out Interval u, out Interval derivative)
        {
            u = derivative = default;
            if (!t.IsFinite || !(0 <= t.Low && t.High <= 1 && t.Low <= t.High))
                return false;

            // With rational quarter weight w, rho = R + r*t^2 / W, W = 1 + 2(w-1)t(1-t).
            // The compensated planar coordinate is N = R - d*t^2, and the radial
            // difference rho-N = t^2 Q is factored before taking the half-angle.
            var wCorrection = QuarterWeight.TightSubtract(1).TightMultiply(2);
            var weight = ((Interval)1).TightAdd(wCorrection.TightMultiply(t).TightMultiply(((Interval)1).TightSubtract(t)));
            var weightRate = wCorrection.TightMultiply(((Interval)1).TightSubtract(t.TightMultiply(2)));
            var rise = ((Interval)minorRadius).TightDivide(weight);
            var riseRate = ((Interval)0).TightSubtract(rise.TightMultiply(weightRate).TightDivide(weight));
            var q = rise.TightAdd(depth);
            var m = innerRadius.TightMultiply(2).TightAdd(t.Square().TightMultiply(rise.TightSubtract(depth)));
            var mRate = t.TightMultiply(2).TightMultiply(rise.TightSubtract(depth)).TightAdd(t.Square().TightMultiply(riseRate));
            if (!(weight.Low > 0 && q.Low > 0 && m.Low > 0))
                return false;

            // For T=tan(beta/2)=t*sqrt(Q/M), the conic's rational quarter parameter is
            // U=(1+h^2)T/(2h(1+hT)), h=tan(pi/8)=sqrt(2)-1. This keeps U'(0) finite
            // and avoids subtracting nearly equal trigonometric function values at the seam.
            var root = EncloseSquareRoot(q.TightDivide(m));
            var half = t.TightMultiply(root);
            var rootRate = root.TightMultiply(.5).TightMultiply(riseRate.TightDivide(q).TightSubtract(mRate.TightDivide(m)));
            var halfRate = root.TightAdd(t.TightMultiply(rootRate));
            var h = HalfAngleTangent;
            var scale = ((Interval)1).TightAdd(h.Square()).TightDivide(h.TightMultiply(2));
            var denominator = ((Interval)1).TightAdd(h.TightMultiply(half));
            u = scale.TightMultiply(half).TightDivide(denominator);
            derivative = scale.TightMultiply(halfRate).TightDivide(denominator.Square());
            return u.IsFinite && derivative.IsFinite;
        }

        private static Interval EncloseSquareRoot(Interval value) => value.Low >= 0 && value.IsFinite
            ? new(value.Low == 0 ? 0 : Math.BitDecrement(Math.Sqrt(value.Low)), Math.BitIncrement(Math.Sqrt(value.High)))
            : Interval.Whole;

        private static double Midpoint(Interval value) => value.Low + (value.High - value.Low) / 2;
    }

}
