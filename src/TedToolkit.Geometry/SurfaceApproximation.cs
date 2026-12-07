// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surface/approximate.rs, including WR-573 and WR-726.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Approximates surfaces by bicubic splines in their original parameter coordinates.</summary>
public static class SurfaceApproximation
{
    private const int Degree = 3;
    private const int MaximumControls = 1_048_576;
    private const double DifferenceStep = 6e-6;

    /// <summary>Constructs one bicubic Hermite patch from the corner positions, tangents and mixed partials.</summary>
    /// <param name="surface">The surface to evaluate over the patch.</param>
    /// <param name="domain">The finite, increasing rectangle in the source UV coordinates.</param>
    /// <returns>A polynomial B-spline with one span in each direction.</returns>
    /// <remarks>When a surface exposes only first partials, the mixed partial is estimated from nearby tangents.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle has a nonfinite or nonpositive width.</exception>
    /// <exception cref="ArithmeticException">The evaluation or control net exceeds the finite range.</exception>
    public static BSplineSurface CreateBicubicApproximation(this ISurface3d surface, Bounds2d domain)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ValidateDomain(domain);
        Span<Point3d> controls = stackalloc Point3d[16];
        FillPatch(surface, domain, controls, 4);
        return new(Degree, Degree, controls, MakeKnots([domain.U.Min, domain.U.Max]), MakeKnots([domain.V.Min, domain.V.Max]));
    }

    /// <summary>Tries to fit a spline that meets the sampled model-space tolerance.</summary>
    /// <param name="surface">The surface to approximate over the supplied rectangle.</param>
    /// <param name="domain">A finite, increasing rectangle in the surface's UV coordinates.</param>
    /// <param name="tolerance">A finite positive maximum sampled distance at corresponding UV coordinates.</param>
    /// <param name="approximation">The retained spline on success, or null when the sampled tolerance cannot be met.</param>
    /// <param name="maximumSampledDeviation">The maximum distance in the last sampled grid, zero for an exact reused spline,
    /// or positive infinity when the control grid limit prevents the first pass.</param>
    /// <param name="subdivisionLevel">The number of extra U/V refinement passes beyond the initial pair.</param>
    /// <param name="reuseExactSpline">Whether an existing spline or planar patch can be returned directly.</param>
    /// <param name="cancellationToken">Cancels the fitting and sampling passes.</param>
    /// <returns>True when an approximation meets the sampled tolerance.</returns>
    /// <remarks>The approximation checks the quarter, center and three-quarter samples in both axes of every patch.
    /// The returned deviation applies to the sampled sites. The rectangle defines the fitted support of a trimmed surface.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle, tolerance or subdivision level is invalid.</exception>
    /// <exception cref="ArithmeticException">An evaluation or control coordinate exceeds the finite range.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryApproximateAsSpline(this ISurface3d surface, Bounds2d domain, double tolerance,
        [NotNullWhen(true)] out BSplineSurface? approximation, out double maximumSampledDeviation,
        int subdivisionLevel = 3, bool reuseExactSpline = true, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ValidateDomain(domain);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        ArgumentOutOfRangeException.ThrowIfNegative(subdivisionLevel);
        cancellationToken.ThrowIfCancellationRequested();
        approximation = null;
        maximumSampledDeviation = double.PositiveInfinity;

        if (reuseExactSpline && surface is BSplineSurface exact && domain.IsContainedBy(exact.ActiveSurfaceBounds))
        {
            approximation = domain == exact.ActiveSurfaceBounds ? exact : exact.Extract(domain);
            maximumSampledDeviation = 0;
            return true;
        }
        if (reuseExactSpline && surface is PlanarSurface3d plane)
        {
            approximation = plane.CreatePatch(domain);
            maximumSampledDeviation = 0;
            return true;
        }

        var seed = ReadStarterSpline(surface);
        var u = seed is { DegreeU: <= Degree, DegreeV: <= Degree } ? ReadBreaks(domain.U, seed.KnotsU) : [domain.U.Min, domain.U.Max];
        var v = seed is { DegreeU: <= Degree, DegreeV: <= Degree } ? ReadBreaks(domain.V, seed.KnotsV) : [domain.V.Min, domain.V.Max];
        var passCount = 2L * (subdivisionLevel + 1L);
        var consecutiveUnsplitPasses = 0;
        for (var pass = 0L; pass < passCount; pass++)
        {
            var countU = Degree * (u.Length - 1L) + 1;
            var countV = Degree * (v.Length - 1L) + 1;
            if (countU > MaximumControls || countV > MaximumControls || countU * countV > MaximumControls)
                return false;

            var controls = new Point3d[(int)(countU * countV)];
            for (var i = 0; i < u.Length - 1; i++)
                for (var j = 0; j < v.Length - 1; j++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var first = (int)(Degree * (i * countV + j));
                    FillPatch(surface, Region(u, v, i, j), controls.AsSpan(first), (int)countV);
                }

            var candidate = new BSplineSurface(Degree, Degree, controls, MakeKnots(u), MakeKnots(v));
            var refineU = (pass & 1) == 0;
            var splits = new bool[(refineU ? u : v).Length - 1];
            maximumSampledDeviation = Observe(surface, candidate, u, v, splits, refineU, tolerance, cancellationToken);
            if (maximumSampledDeviation <= tolerance)
            {
                approximation = candidate;
                var remaining = tolerance - maximumSampledDeviation;
                if (remaining > 0 && (u.Length > 2 || v.Length > 2))
                {
                    var reduced = candidate.RemoveKnots(remaining).Surface;
                    var measured = Observe(surface, reduced, u, v, splits, refineU, tolerance, cancellationToken);
                    if (measured <= tolerance)
                    {
                        approximation = reduced;
                        maximumSampledDeviation = measured;
                    }
                }
                return true;
            }

            ref var axis = ref (refineU ? ref u : ref v);
            var refined = Split(axis, splits);
            consecutiveUnsplitPasses = refined.Length == axis.Length ? consecutiveUnsplitPasses + 1 : 0;
            if (consecutiveUnsplitPasses == 2)
                break;
            axis = refined;
        }
        return false;
    }

    private static void FillPatch(ISurface3d surface, Bounds2d domain, Span<Point3d> controls, int stride)
    {
        for (var i = 0; i < 2; i++)
            for (var j = 0; j < 2; j++)
            {
                var u = i == 0 ? domain.Min.X : domain.Max.X;
                var v = j == 0 ? domain.Min.Y : domain.Max.Y;
                var jet = ReadCorner(surface, domain, new(u, v), i == 0, j == 0);
                var uScale = ScaledNumber.From(domain.Width).Multiply(ScaledNumber.From(i == 0 ? 1d / 3 : -1d / 3));
                var vScale = ScaledNumber.From(domain.Height).Multiply(ScaledNumber.From(j == 0 ? 1d / 3 : -1d / 3));
                var du = ScaledVector3d.From(jet.DerivativeU).Scale(uScale);
                var dv = ScaledVector3d.From(jet.DerivativeV).Scale(vScale);
                var twist = ScaledVector3d.From(jet.DerivativeUV).Scale(uScale.Multiply(vScale));
                var cornerU = i * Degree;
                var cornerV = j * Degree;
                var innerU = i + 1;
                var innerV = j + 1;
                controls[cornerU * stride + cornerV] = jet.Position;
                controls[innerU * stride + cornerV] = Shift(jet.Position, du);
                controls[cornerU * stride + innerV] = Shift(jet.Position, dv);
                controls[innerU * stride + innerV] = Shift(jet.Position, du.Add(dv).Add(twist));
            }
    }

    private static SurfaceDerivatives3d ReadCorner(ISurface3d surface, Bounds2d domain, Point2d uv, bool lowerU, bool lowerV)
    {
        var sideU = lowerU ? SplineKnotSide.Right : SplineKnotSide.Left;
        var sideV = lowerV ? SplineKnotSide.Right : SplineKnotSide.Left;
        try
        {
            return SurfaceDifferentials.EvaluateJet(surface, uv, sideU, sideV);
        }
        catch (NotSupportedException)
        {
            // Take the derivative of the V tangent on the interior side of this U span.
            var (point, du, dv) = ReadTangents(uv.X, sideU);
            var next = StepFromCorner(domain.U, uv.X, lowerU, DifferenceStep);
            var further = StepFromCorner(domain.U, uv.X, lowerU, 2 * DifferenceStep);
            var dNext = ReadTangents(next, lowerU ? SplineKnotSide.Right : SplineKnotSide.Left).DerivativeV;
            var first = dNext.Subtract(dv).Divide(next - uv.X);
            var mixed = first;
            if (further != next)
            {
                var dFurther = ReadTangents(further, lowerU ? SplineKnotSide.Right : SplineKnotSide.Left).DerivativeV;
                var second = dFurther.Subtract(dNext).Divide(further - next);
                mixed = first.Add(first.Subtract(second).Scale((next - uv.X) / (further - uv.X)));
            }
            return new(point, du, dv, default, mixed, default);
        }

        (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) ReadTangents(double u, SplineKnotSide side) =>
            surface is OffsetSurface3d { Basis: BSplineSurface basis, BasisExtension: null } offset &&
            basis.ActiveSurfaceBounds.Contains(new Point2d(u, uv.Y)) && offset.Distance != 0
                ? OffsetSurface3d.EvaluateOffset(basis.EvaluateJet(u, uv.Y, side, sideV), offset.Distance)
                : surface.EvaluateWithDerivatives(u, uv.Y);
    }

    private static double StepFromCorner(ParameterInterval span, double parameter, bool lower, double fraction)
    {
        var next = span.Evaluate(lower ? fraction : 1 - fraction);
        return next != parameter ? next : lower ? double.BitIncrement(parameter) : double.BitDecrement(parameter);
    }

    private static Point3d Shift(Point3d anchor, ScaledVector3d displacement)
    {
        var point = ScaledVector3d.From(anchor.OffsetFrom(default)).Add(displacement).ToVector().AsPoint();
        return point.IsFinite ? point : throw new ArithmeticException("A bicubic control point exceeds the finite range.");
    }

    private static double Observe(ISurface3d surface, BSplineSurface fit, double[] u, double[] v, bool[] splits,
        bool refineU, double tolerance, CancellationToken cancellationToken)
    {
        var maximum = 0d;
        for (var i = 0; i < u.Length - 1; i++)
            for (var j = 0; j < v.Length - 1; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var domain = Region(u, v, i, j);
                for (var a = 1; a <= 3; a++)
                    for (var b = 1; b <= 3; b++)
                    {
                        var (x, y) = (domain.U.Evaluate(a * .25), domain.V.Evaluate(b * .25));
                        var point = surface.Evaluate(x, y);
                        if (!point.IsFinite)
                            throw new ArithmeticException("A surface evaluation returned a nonfinite point.");
                        var deviation = point.OffsetFrom(fit.Evaluate(x, y)).Length;
                        maximum = Math.Max(maximum, deviation);
                        splits[refineU ? i : j] |= deviation > tolerance;
                    }
            }
        return maximum;
    }

    private static Bounds2d Region(double[] u, double[] v, int i, int j) => new(u[i], v[j], u[i + 1], v[j + 1]);

    private static BSplineSurface? ReadStarterSpline(ISurface3d surface)
    {
        for (var i = 0; i <= 32; i++)
        {
            if (surface is BSplineSurface spline)
                return spline;
            surface = surface switch
            {
                OffsetSurface3d offset => offset.ExtendedBasis ?? offset.Basis,
                SurfaceInVolume3d embedded => embedded.Source,
                CurveBoundedSurface3d bounded => bounded.BasisSurface,
                _ => surface,
            };
            if (surface is not (BSplineSurface or OffsetSurface3d or SurfaceInVolume3d or CurveBoundedSurface3d))
                return null;
        }
        throw new ArgumentException("The surface wrapper depth exceeds the supported limit.", nameof(surface));
    }

    private static double[] ReadBreaks(ParameterInterval domain, ReadOnlySpan<double> knots)
    {
        var breaks = new List<double> { domain.Min };
        foreach (var knot in knots)
            if (knot > breaks[^1] && knot < domain.Max)
                breaks.Add(knot);
        breaks.Add(domain.Max);
        return breaks.ToArray();
    }

    private static double[] Split(double[] breaks, bool[] splits)
    {
        var result = new List<double> { breaks[0] };
        for (var i = 0; i < splits.Length; i++)
        {
            var mid = double.Lerp(breaks[i], breaks[i + 1], .5);
            if (splits[i] && mid > breaks[i] && mid < breaks[i + 1])
                result.Add(mid);
            result.Add(breaks[i + 1]);
        }
        return result.Count == breaks.Length ? breaks : result.ToArray();
    }

    private static double[] MakeKnots(double[] breaks)
    {
        var result = new double[Degree * breaks.Length + 2];
        result[0] = breaks[0];
        for (var i = 0; i < breaks.Length; i++)
            result.AsSpan(1 + Degree * i, Degree).Fill(breaks[i]);
        result[^1] = breaks[^1];
        return result;
    }

    private static void ValidateDomain(Bounds2d domain)
    {
        if (!(domain.IsBounded && domain.Width > 0 && double.IsFinite(domain.Width) &&
            domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain), "The UV rectangle must have finite positive dimensions.");
    }
}
