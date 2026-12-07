// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SM_SO_SURFACE_PROJECTED_INTERSECT in SmCurve.cpp, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A pair of curve positions aligned along a supporting surface's normal.</summary>
/// <param name="Witness">The spatial curve first and the curve on the surface second.</param>
/// <param name="SignedNormalDistance">The surface-to-spatial displacement along the oriented unit normal.</param>
/// <param name="TangentialResidual">The length of the displacement component in the tangent plane.</param>
public readonly record struct SurfaceProjectedCrossing(CurvePairWitness Witness, double SignedNormalDistance, double TangentialResidual);

public sealed partial class CurveOnSurface
{
    private const double CrossingRoundoff = 128 * 2.2204460492503131e-16;

    /// <summary>Refines a pair of curve parameters to a crossing along the supporting surface's normal.</summary>
    /// <param name="spatialCurve">The first curve, evaluated in model space.</param>
    /// <param name="spatialSeed">A finite starting parameter on the spatial curve inside its search interval.</param>
    /// <param name="traceSeed">A finite starting parameter on this trace inside its search interval.</param>
    /// <param name="crossing">The two spatial witnesses and the normal and tangential components of their displacement.</param>
    /// <param name="tolerance">A finite nonnegative model-space tolerance for the tangential residual.</param>
    /// <param name="spatialInterval">The closed spatial search interval, or null for its finite natural domain.</param>
    /// <param name="traceInterval">The closed trace search interval, or null for its natural domain.</param>
    /// <returns>Whether the bounded local search found a pair meeting the tangential tolerance, with a roundoff allowance.</returns>
    /// <remarks>The normal distance can have either sign. The match requires two independent surface tangent directions.</remarks>
    /// <exception cref="ArgumentNullException">The spatial curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, interval, or seed is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be evaluated in finite double precision.</exception>
    public bool TryIntersectAlongSurfaceNormal(ICurve3d spatialCurve, double spatialSeed, double traceSeed,
        out SurfaceProjectedCrossing crossing, double tolerance = 1e-8, ParameterInterval? spatialInterval = null,
        ParameterInterval? traceInterval = null)
    {
        ArgumentNullException.ThrowIfNull(spatialCurve);
        ValidateCrossingTolerance(tolerance);
        var spatial = CurveGapQueries.ValidateInterval(spatialCurve, spatialInterval, nameof(spatialInterval));
        var trace = CurveGapQueries.ValidateInterval(this, traceInterval, nameof(traceInterval));
        if (!(spatial.Min <= spatialSeed && spatialSeed <= spatial.Max))
            throw new ArgumentOutOfRangeException(nameof(spatialSeed));
        if (!(trace.Min <= traceSeed && traceSeed <= trace.Max))
            throw new ArgumentOutOfRangeException(nameof(traceSeed));
        var a = spatialCurve.EvaluateJet(spatialSeed, CurveGapQueries.SampleSide(spatialCurve, spatial, spatialSeed));
        var b = ReadCrossingFrame(traceSeed, CurveGapQueries.SampleSide(this, trace, traceSeed));
        var scale = a.Position.OffsetFrom(b.Position).MaximumMagnitude;
        if (!double.IsFinite(scale))
            throw new ArithmeticException("The local crossing domain exceeds the finite coordinate range.");
        var speedT = a.FirstDerivative.MaximumMagnitude;
        var speedS = b.Derivative.MaximumMagnitude;
        var changeT = speedT * spatial.Length;
        var changeS = speedS * trace.Length;
        scale = Math.Max(scale, Math.Max(double.IsFinite(changeT) ? changeT : speedT,
            double.IsFinite(changeS) ? changeS : speedS));
        var search = new SurfaceCrossingProblem(this, spatialCurve, spatial, trace, scale == 0 ? 1 : scale);
        return search.TrySolve(spatialSeed, traceSeed, tolerance, out crossing);
    }

    private static void ValidateCrossingTolerance(double tolerance)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private CrossingFrame ReadCrossingFrame(double parameter, SplineKnotSide side)
    {
        var limit = TryGetBreakSite(parameter, out var site)
            ? side == SplineKnotSide.Left ? site.Left : site.Right : default;
        var location = EvaluateSurfaceLocation(parameter, side, limit);
        Span<Vector3d> partials = stackalloc Vector3d[5];
        var (position, rateU, rateV) = ReadSurfaceTangentRates(location, partials);
        var uRate = ScaledNumber.From(location.U.First);
        var vRate = ScaledNumber.From(location.V.First);
        var derivative = ToFinite(Term(partials[2], uRate).Add(Term(partials[0], vRate)));
        return new(position, derivative, partials[2], partials[0], rateU, rateV);
    }

    private readonly record struct CrossingFrame(Point3d Position, Vector3d Derivative,
        Vector3d U, Vector3d V, Vector3d RateU, Vector3d RateV);

    private sealed class SurfaceCrossingProblem(CurveOnSurface trace, ICurve3d spatialCurve, ParameterInterval spatial,
        ParameterInterval embedded, double scale, Point3d? normalOrigin = null)
    {
        private static readonly ParameterInterval Unit = new(0, 1);

        public bool TrySolve(double spatialSeed, double traceSeed, double tolerance, out SurfaceProjectedCrossing crossing,
            bool acceptWithinTolerance = true)
        {
            crossing = default;
            if (spatial.Length == 0 && embedded.Length == 0)
                return TryMeasure(spatial.Min, embedded.Min, tolerance, out crossing);

            var firstUnit = spatial.Length > 0 ? Unit : new(0);
            var secondUnit = embedded.Length > 0 ? Unit : new(0);
            var solver = new LocalSolverNd(Equations, new([firstUnit, secondUnit]), new()
            {
                DesiredAccuracy = 2e-15,
                BoundaryPolicy = LocalSystemBoundaryPolicy.Ignore,
                MaximumIterations = 64,
                StepCuttingEnabled = true,
            });
            Span<double> answer = stackalloc double[2];
            var result = solver.Solve([Fraction(spatialSeed, spatial), Fraction(traceSeed, embedded)], 2e-14, answer);
            if (result.Outcome is LocalSolveOutcome.InvalidInput or LocalSolveOutcome.EvaluationFailed)
                return false;
            var t = spatial.Evaluate(answer[0]);
            var s = embedded.Evaluate(answer[1]);
            var tEndpoint = Endpoint(t, answer[0], spatial);
            var sEndpoint = Endpoint(s, answer[1], embedded);
            if ((t != tEndpoint || s != sEndpoint) && TryMeasure(tEndpoint, sEndpoint, 0, out crossing))
                return true;
            var limit = acceptWithinTolerance ? tolerance : Math.Min(tolerance, CrossingRoundoff * scale);
            return TryMeasure(t, s, limit, out crossing);
        }

        public bool TryMeasure(double t, double s, double tolerance, out SurfaceProjectedCrossing crossing)
        {
            crossing = default;
            var firstSide = CurveGapQueries.SampleSide(spatialCurve, spatial, t);
            var secondSide = CurveGapQueries.SampleSide(trace, embedded, s);
            var first = spatialCurve.Evaluate(t, firstSide);
            var second = ReadNormalFrame(s, secondSide);
            if (!second.U.TryNormalizeDirection(out var u) || !second.V.TryNormalizeDirection(out var v) ||
                !u.Cross(v).TryNormalizeDirection(out var normal))
                return false;
            var gap = first.OffsetFrom(second.Position);
            var depth = gap.Dot(normal);
            var residual = gap.Cross(normal).Length;
            if (!double.IsFinite(depth) || !double.IsFinite(residual))
                throw new ArithmeticException("The projected crossing displacement exceeds the finite coordinate range.");
            var allowance = CrossingRoundoff * Math.Max(first.MaximumMagnitude, second.Position.MaximumMagnitude);
            if (residual > Math.Max(tolerance, allowance))
                return false;
            crossing = new(new(t, s, firstSide, secondSide, first, second.Position), depth, residual);
            return true;
        }

        private bool Equations(ReadOnlySpan<double> parameters, Span<double> equations, DenseMatrix? jacobian,
            ParameterDomain? _, out LocalSystemEvaluation evaluation)
        {
            evaluation = default;
            var t = spatial.Evaluate(parameters[0]);
            var s = embedded.Evaluate(parameters[1]);
            var a = spatialCurve.EvaluateJet(t, CurveGapQueries.SampleSide(spatialCurve, spatial, t));
            var b = ReadNormalFrame(s, CurveGapQueries.SampleSide(trace, embedded, s));
            if (!b.U.TryNormalizeDirection(out var u) || !b.V.TryNormalizeDirection(out var v))
                return false;
            var gap = a.Position.OffsetFrom(b.Position).Divide(scale);
            var f = gap.Dot(u);
            var g = gap.Dot(v);
            var dt = a.FirstDerivative.Divide(scale).Scale(spatial.Length);
            var ds = b.Derivative.Divide(scale).Scale(embedded.Length);
            var fT = dt.Dot(u);
            var gT = dt.Dot(v);
            var fS = gap.Dot(UnitRate(b.U, b.RateU, u, embedded.Length)) - ds.Dot(u);
            var gS = gap.Dot(UnitRate(b.V, b.RateV, v, embedded.Length)) - ds.Dot(v);
            if (spatial.Length > 0 && embedded.Length > 0)
            {
                equations[0] = f;
                equations[1] = g;
                if (jacobian is not null)
                {
                    jacobian[0, 0] = fT;
                    jacobian[0, 1] = fS;
                    jacobian[1, 0] = gT;
                    jacobian[1, 1] = gS;
                }
            }
            else
            {
                // With one fixed parameter, use the tangential residual's squared-distance derivative.
                var free = spatial.Length > 0 ? 0 : 1;
                var (df, dg) = free == 0 ? (fT, gT) : (fS, gS);
                equations[free] = f * df + g * dg;
                equations[1 - free] = 0;
                if (jacobian is not null)
                {
                    jacobian[free, free] = df * df + dg * dg;
                    jacobian[0, 1] = jacobian[1, 0] = 0;
                    jacobian[1 - free, 1 - free] = 1;
                }
            }
            return double.IsFinite(equations[0]) && double.IsFinite(equations[1]);
        }

        private CrossingFrame ReadNormalFrame(double parameter, SplineKnotSide side)
        {
            var frame = trace.ReadCrossingFrame(parameter, side);
            return normalOrigin is { } center ? frame with { Position = center, Derivative = default } : frame;
        }

        private static double Fraction(double parameter, ParameterInterval domain) =>
            domain.Length == 0 ? 0 : (parameter - domain.Min) / domain.Length;

        private static double Endpoint(double parameter, double fraction, ParameterInterval domain) =>
            fraction <= CrossingRoundoff ? domain.Min : fraction >= 1 - CrossingRoundoff ? domain.Max : parameter;

        private static Vector3d UnitRate(Vector3d tangent, Vector3d rate, Vector3d unit, double width)
        {
            if (width == 0)
                return default;
            var magnitude = tangent.MaximumMagnitude;
            var scaled = rate.Divide(magnitude).Scale(width);
            return scaled.Subtract(unit.Scale(scaled.Dot(unit))).Divide(tangent.Divide(magnitude).Length);
        }
    }
}
