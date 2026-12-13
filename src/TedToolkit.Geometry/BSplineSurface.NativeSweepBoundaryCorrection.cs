// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular parallel branch of intersect/surface_silhouette.rs::local_point_solve.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const double SweepEffectiveZero = 1e-12;
    private const double SweepSquareRootEffectiveZero = 1e-6;

    // The starting clock comes from the boundary iso curve's property analysis.
    // It may be far from the normal-field zero on the surface at that same clock.
    private bool TryRefineNativeSweepBoundarySeed(Point2d guess, Bounds2d domain, double approximateTolerance,
        out Point2d refined, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        refined = default;
        var origin = domain.Clamp(guess);
        var jet = ReadNativeSweepPolynomialJet(origin);
        var du = jet.DerivativeU;
        var dv = jet.DerivativeV;
        if (!TryUnitNativeSweepVector(du.Cross(dv), out var normal))
            return false;
        if (Math.Abs(normal.Z) < 100 * SweepEffectiveZero)
        {
            refined = origin;
            return true;
        }

        var normalU = jet.DerivativeUU.Cross(dv).Add(du.Cross(jet.DerivativeUV));
        var normalV = jet.DerivativeUV.Cross(dv).Add(du.Cross(jet.DerivativeVV));
        var tangent = du.Scale(normalV.Z).Add(dv.Scale(-normalU.Z));
        if (tangent.LengthSquared < SweepEffectiveZero * SweepEffectiveZero)
            return false;
        var plane = tangent.Cross(normal);
        if (!jet.TryGetNormalSection(plane, out var section) || !TryUnitNativeSweepVector(plane, out var sectionDirection))
            return false;
        var curvature = section.Curvature;
        if (Math.Abs(curvature) < SweepEffectiveZero)
            curvature = curvature > 0 ? SweepEffectiveZero : -SweepEffectiveZero;
        var center = jet.Position.Along(normal.Divide(curvature), 1);
        var radius = Math.Abs(1 / curvature);
        var circleNormal = section.Tangent.Cross(normal);
        if (!TryUnitNativeSweepVector(circleNormal.Cross(new(0, 0, 1)), out var perpendicular))
            return false;

        var first = center.Along(perpendicular, radius).OffsetFrom(jet.Position);
        var second = center.Along(perpendicular, -radius).OffsetFrom(jet.Position);
        var toward = first.LengthSquared > second.LengthSquared ? second : first;
        var step3 = sectionDirection.Scale(Math.Sqrt(toward.LengthSquared));
        var squared = step3.LengthSquared;
        var minimum = approximateTolerance / 10000;
        if (squared < minimum * minimum)
        {
            refined = origin;
            return true;
        }
        if (squared > approximateTolerance * approximateTolerance)
        {
            if (!TryUnitNativeSweepVector(step3, out step3))
                return false;
            step3 = step3.Scale(approximateTolerance);
        }
        if (!TryDropNativeSweepVector(du, dv, step3, out var step))
            return false;

        if (SweepParametersAreSame(origin.X, domain.U.Min) || SweepParametersAreSame(origin.X, domain.U.Max))
            step = new(0, step.Y);
        if (SweepParametersAreSame(origin.Y, domain.V.Min) || SweepParametersAreSame(origin.Y, domain.V.Max))
            step = new(step.X, 0);
        if (Math.Abs(step.X) > domain.Width / 100)
        {
            var scaled = step * (domain.Width / 100);
            step = new(scaled.X / step.X, scaled.Y / step.X);
        }
        if (Math.Abs(step.Y) > domain.Height / 100)
        {
            var scaled = step * (domain.Height / 100);
            step = new(scaled.X / step.Y, scaled.Y / step.Y);
        }

        return TrySolveNativeSweepBoundaryNormal(origin, step, normal.Z, domain, out refined, cancellationToken);
    }

    private bool TrySolveNativeSweepBoundaryNormal(Point2d origin, Vector2d step, double fa, Bounds2d domain,
        out Point2d refined, CancellationToken cancellationToken)
    {
        refined = default;
        double a = 0, b = 1, c = 2;
        var first = origin.Along(step, b);
        var second = origin.Along(step, c);
        if (!NativeSweepContains(domain, first, SweepEffectiveZero))
        {
            c = ClipNativeSweepStep(domain, origin, step, 1);
            if (!double.IsFinite(c) || Math.Abs(c) < SweepEffectiveZero)
                return false;
            b = c / 2;
            first = origin.Along(step, b);
            second = origin.Along(step, c);
        }
        else if (!NativeSweepContains(domain, second, SweepEffectiveZero))
        {
            c = ClipNativeSweepStep(domain, origin, step, 2);
            if (!double.IsFinite(c) || Math.Abs(c) < SweepEffectiveZero)
                return false;
            second = origin.Along(step, c);
        }
        first = domain.Clamp(first);
        second = domain.Clamp(second);
        if (!TryReadNativeSweepNormalZ(first, out var fb) || !TryReadNativeSweepNormalZ(second, out var fc))
            return false;
        if (Math.Abs(fb) < SweepEffectiveZero || Math.Abs(fa) < SweepEffectiveZero || Math.Abs(fc) < SweepEffectiveZero)
        {
            refined = Math.Abs(fb) < SweepEffectiveZero ? first : Math.Abs(fa) < SweepEffectiveZero ? origin : second;
            return true;
        }

        for (var count = 1; ; count++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var r = fb / fc;
            var s = fb / fa;
            var t = fa / fc;
            var p = s * (t * (r - t) * (c - b) - (1 - r) * (b - a));
            var q = (t - 1) * (r - 1) * (s - 1);
            if (q == 0 || Math.Abs(fb - fc) < SweepEffectiveZero * SweepEffectiveZero)
            {
                if (Math.Abs(fc) >= SweepSquareRootEffectiveZero)
                    return false;
                refined = origin.Along(step, c);
                return true;
            }
            var x = b + p / q;
            if (step.X > domain.Width / 30)
                step *= (domain.Width / 30) / step.X;
            if (step.Y > domain.Height / 30)
                step *= (domain.Height / 30) / step.Y;
            var next = origin.Along(step, x);
            if (!NativeSweepContains(domain, next, SweepEffectiveZero))
            {
                x = ClipNativeSweepStep(domain, origin, step, 1);
                next = origin.Along(step, x);
            }
            if (!double.IsFinite(x))
                return false;
            next = domain.Clamp(next);
            if (!TryReadNativeSweepNormalZ(next, out var fx))
                return false;
            if (Math.Abs(fx) < SweepEffectiveZero)
            {
                refined = next;
                return true;
            }
            if (count > 100 || Math.Abs(b - c) < SweepEffectiveZero)
            {
                if (Math.Abs(fx) >= SweepSquareRootEffectiveZero)
                    return false;
                refined = next;
                return true;
            }
            (a, b, c) = (b, c, x);
            (fa, fb, fc) = (fb, fc, fx);
        }
    }

    private bool TryReadNativeSweepNormalZ(Point2d uv, out double result)
    {
        var jet = ReadNativeSweepPolynomialJet(uv);
        var cross = jet.DerivativeU.Cross(jet.DerivativeV);
        var length = Math.Sqrt(cross.LengthSquared);
        result = cross.Z / length;
        return length > 1e-8 && double.IsFinite(result);
    }

    // surface/from_parameters.rs represents polynomial record controls with NOW.
    // The silhouette and the step-off normal use the absolute N_SrfDerivs order.
    private SurfaceDerivatives3d ReadNativeSweepPolynomialJet(Point2d uv) =>
        ReadNativeStepProviderSecondJet(uv, SplineKnotSide.Left, SplineKnotSide.Left, authoredHasNonUnitWeights: false);

    private static bool TryUnitNativeSweepVector(Vector3d vector, out Vector3d unit)
    {
        unit = default;
        var squared = vector.LengthSquared;
        if (!(squared >= SweepEffectiveZero * SweepEffectiveZero && double.IsFinite(squared)))
            return false;
        unit = Math.Abs(squared - 1) <= SweepEffectiveZero * SweepEffectiveZero ? vector : vector.Divide(Math.Sqrt(squared));
        return true;
    }

    private static bool TryDropNativeSweepVector(Vector3d du, Vector3d dv, Vector3d vector, out Vector2d rate)
    {
        var uu = du.Dot(du);
        var uv = du.Dot(dv);
        var vv = dv.Dot(dv);
        var determinant = uu * vv - uv * uv;
        var dotU = du.Dot(vector);
        var dotV = dv.Dot(vector);
        var u = dotU * vv - dotV * uv;
        var v = uu * dotV - uv * dotU;
        rate = default;
        if (determinant == 0 || Math.Abs(determinant) < Math.Abs(u) * SweepEffectiveZero ||
            Math.Abs(determinant) < Math.Abs(v) * SweepEffectiveZero)
            return false;
        rate = new(u / determinant, v / determinant);
        return double.IsFinite(rate.X) && double.IsFinite(rate.Y);
    }

    private static bool NativeSweepContains(Bounds2d bounds, Point2d point, double tolerance) =>
        point.X >= bounds.U.Min - tolerance && point.X <= bounds.U.Max + tolerance &&
        point.Y >= bounds.V.Min - tolerance && point.Y <= bounds.V.Max + tolerance;

    private static bool SweepParametersAreSame(double a, double b) =>
        Math.Abs(a - b) <= SweepEffectiveZero * (1 + Math.Max(Math.Abs(a), Math.Abs(b)));

    private static double ClipNativeSweepStep(Bounds2d bounds, Point2d origin, Vector2d direction, double limit)
    {
        const double outwardTolerance = 100 * SweepEffectiveZero;
        const double sideTolerance = SweepSquareRootEffectiveZero / 10000;
        if (SweepParametersAreSame(bounds.U.Min, origin.X) && direction.X < -outwardTolerance ||
            SweepParametersAreSame(bounds.V.Min, origin.Y) && direction.Y < -outwardTolerance ||
            SweepParametersAreSame(bounds.U.Max, origin.X) && direction.X > outwardTolerance ||
            SweepParametersAreSame(bounds.V.Max, origin.Y) && direction.Y > outwardTolerance)
            return 0;

        var end = origin.Along(direction, limit);
        if (end.X < bounds.U.Min - sideTolerance || end.X > bounds.U.Max + sideTolerance)
        {
            limit = ClipCoordinate(origin.X, end.X, end.X < bounds.U.Min ? bounds.U.Min : bounds.U.Max, limit);
            end = origin.Along(direction, limit);
        }
        if (end.Y < bounds.V.Min - sideTolerance || end.Y > bounds.V.Max + sideTolerance)
            limit = ClipCoordinate(origin.Y, end.Y, end.Y < bounds.V.Min ? bounds.V.Min : bounds.V.Max, limit);
        return limit;

        static double ClipCoordinate(double start, double stop, double side, double parameter) =>
            Math.Abs(stop - start) < SweepEffectiveZero * Math.Abs(side - start)
                ? double.PositiveInfinity : parameter * (side - start) / (stop - start);
    }
}
