// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the singly-closed spline projection in solidcore/src/eval/uv.rs for the authored STEP seam.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Projects the authored seam midpoint onto this closed U spline before the provider builds its temporary net.</summary>
    internal bool TryProjectNativeStepSeamMidpoint(BSplineCurve seam, ParameterInterval interval, out double u)
    {
        u = 0;
        if (DegreeU > 17 || DegreeV > 17 || seam.Degree > 17)
            return false;
        var midpoint = .5 * (interval.Min + interval.Max);
        if (!double.IsFinite(midpoint) || !TryReadNativeStepSeamCurvePoint(seam, midpoint, out var target))
            return false;

        var domain = ActiveSurfaceBounds;
        // eval/spline.rs::rational treats authored unit weights as a polynomial net.
        // The later Smlib temporary provider explicitly constructs a weighted net.
        var authoredHasNonUnitWeights = _weights.AsSpan().IndexOfAnyExcept(1d) >= 0;
        var us = ReadNativeStepProjectionStations(domain.U, _knotsU);
        var vs = ReadNativeStepProjectionStations(domain.V, _knotsV);
        while ((long)us.Length * vs.Length > 1 << 14)
        {
            if (us.Length >= vs.Length)
                us = ThinProjectionStations(us);
            else
                vs = ThinProjectionStations(vs);
        }

        var starts = new List<(Point2d Uv, double DistanceSquared)>(us.Length * vs.Length);
        foreach (var a in us)
        foreach (var b in vs)
        {
            var uv = new Point2d(a, b);
            if (TryReadProjectionJet(uv, out var jet))
                starts.Add((uv, jet.Position.OffsetFrom(target).LengthSquared));
        }

        var best = double.PositiveInfinity;
        foreach (var start in starts.OrderBy(candidate => candidate.DistanceSquared).Take(32))
        {
            if (!TryRefine(start.Uv, out var uv, out var distance) || !(distance < best))
                continue;
            u = uv.X;
            best = distance;
        }
        return double.IsFinite(best);

        bool TryReadProjectionJet(Point2d uv, out SurfaceDerivatives3d jet)
        {
            jet = default;
            if (!uv.IsFinite)
                return false;
            // `eval/spline.rs::EvalSurface::derivs` reads the opening side of each span.
            jet = ReadNativeStepProviderSecondJet(new(WrapNativeStepProjection(uv.X, domain.U), uv.Y),
                SplineKnotSide.Right, SplineKnotSide.Right, authoredHasNonUnitWeights);
            return jet.Position.IsFinite && jet.DerivativeU.IsFinite && jet.DerivativeV.IsFinite;
        }

        bool TryRefine(Point2d start, out Point2d uv, out double distance)
        {
            uv = new(start.X, domain.V.Clamp(start.Y));
            distance = double.PositiveInfinity;
            if (!TryReadProjectionJet(uv, out var jet))
                return false;
            distance = Math.Sqrt(jet.Position.OffsetFrom(target).LengthSquared);
            var damping = 1e-6;
            for (var i = 0; i < 60; i++)
            {
                var du = jet.DerivativeU;
                var dv = jet.DerivativeV;
                var gap = target.OffsetFrom(jet.Position);
                var a = du.LengthSquared;
                var b = du.Dot(dv);
                var c = dv.LengthSquared;
                var g0 = du.Dot(gap);
                var g1 = dv.Dot(gap);
                var scale = a + c;
                if (!(scale > 0 && double.IsFinite(scale)))
                    break;
                var a2 = a + damping * scale;
                var c2 = c + damping * scale;
                var det = a2 * c2 - b * b;
                if (!(Math.Abs(det) > 0))
                    break;
                var next = new Point2d(uv.X + (c2 * g0 - b * g1) / det,
                    domain.V.Clamp(uv.Y + (a2 * g1 - b * g0) / det));
                if (!TryReadProjectionJet(next, out var movedJet))
                    break;
                var movedDistance = Math.Sqrt(movedJet.Position.OffsetFrom(target).LengthSquared);
                if (movedDistance <= distance)
                {
                    var moved = Math.Abs(next.X - uv.X) + Math.Abs(next.Y - uv.Y);
                    (uv, jet, distance) = (next, movedJet, movedDistance);
                    damping = Math.Max(damping * .1, 1e-12);
                    if (moved <= 1e-15 * (1 + Math.Abs(uv.X) + Math.Abs(uv.Y)))
                        break;
                }
                else
                {
                    damping *= 10;
                    if (damping > 1e8)
                        break;
                }
            }
            return true;
        }
    }

    private static double[] ReadNativeStepProjectionStations(ParameterInterval domain, ReadOnlySpan<double> knots)
    {
        var stations = new SortedSet<double>();
        for (var i = 0; i <= 16; i++)
            stations.Add(domain.Min + domain.Length * i / 16);
        var start = domain.Min;
        var count = 0;
        foreach (var end in knots)
        {
            if (end <= start || end >= domain.Max)
                continue;
            AddSpan(end);
            if (++count == 1 << 14)
                return [.. stations];
        }
        AddSpan(domain.Max);
        return [.. stations];

        void AddSpan(double end)
        {
            stations.Add(start + (end - start) * .5 / 2);
            stations.Add(start + (end - start) * 1.5 / 2);
            stations.Add(start);
            start = end;
        }
    }

    private static double[] ThinProjectionStations(double[] stations)
    {
        var thinned = new List<double>((stations.Length + 2) / 2);
        for (var i = 0; i < stations.Length; i += 2)
            thinned.Add(stations[i]);
        if (thinned[^1] != stations[^1])
            thinned.Add(stations[^1]);
        return [.. thinned];
    }

    private static double WrapNativeStepProjection(double value, ParameterInterval domain)
    {
        if (domain.Min <= value && value <= domain.Max)
            return value;
        var period = domain.Length;
        var slack = 1e-12 * Math.Max(period, Math.Max(Math.Abs(domain.Min), Math.Abs(domain.Max)));
        if (value > domain.Max && value - domain.Max <= slack)
            return domain.Max;
        if (value < domain.Min && domain.Min - value <= slack)
            return domain.Min;
        return domain.Clamp(value - Math.Floor((value - domain.Min) / period) * period);
    }

    // The order-zero row of nurbs/nurbs_crv.rs::basis_derivs_into uses a different
    // quotient order from the surface. Evaluate the authored midpoint with that row.
    private static bool TryReadNativeStepSeamCurvePoint(BSplineCurve curve, double t, out Point3d point)
    {
        point = default;
        if (t < curve.DomainStart || t > curve.DomainEnd)
            return false;
        var knots = curve.Knots;
        var degree = curve.Degree;
        var span = SplineBasis.FindSpan(knots, degree, t, SplineKnotSide.Right);
        if (t >= curve.DomainEnd)
            while (span > degree && knots[span + 1] < knots[span] + SurfaceEffectiveZero)
                span--;
        if (t <= curve.DomainStart)
            while (span < curve.ControlPoints.Length - 1 && knots[span + 1] < knots[span] + SurfaceEffectiveZero)
                span++;
        Span<double> basis = stackalloc double[degree + 1];
        basis[0] = 1;
        for (var j = 1; j <= degree; j++)
        {
            var saved = 0d;
            for (var r = 0; r < j; r++)
            {
                var right = knots[span + r + 1] - t;
                var left = t - knots[span + 1 - (j - r)];
                var sum = right + left;
                if (Math.Abs(sum) <= SurfaceEffectiveZero * SurfaceEffectiveZero)
                    return false;
                var previous = basis[r];
                basis[r] = saved + previous * (right / sum);
                saved = previous * (left / sum);
            }
            basis[j] = saved;
        }

        var first = span - degree;
        var weights = curve.Weights;
        var hasWeights = weights.IndexOfAnyExcept(1d) >= 0;
        var weightSum = 0d;
        if (hasWeights)
            for (var i = 0; i <= degree; i++)
                weightSum += weights[first + i] * basis[i];
        var sumPoint = default(Vector3d);
        for (var i = 0; i <= degree; i++)
        {
            var p = curve.ControlPoints[first + i];
            var control = new Vector3d(p.X, p.Y, p.Z);
            var factor = basis[i];
            if (hasWeights)
            {
                var weight = weights[first + i];
                control = control.Scale(weight).Scale(1 / weight);
                factor = weight * factor / weightSum;
            }
            sumPoint = sumPoint.Add(control.Scale(factor));
        }
        point = sumPoint.AsPoint();
        return point.IsFinite;
    }
}
