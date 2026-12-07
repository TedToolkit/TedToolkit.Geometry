// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface's knot continuity sampling and continuous-domain queries in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private ContinuityProfile? _uContinuity;
    private ContinuityProfile? _vContinuity;

    /// <summary>Measures continuity at the distinct active knots of one axis.</summary>
    /// <param name="axis">The parameter that varies along the sampled isocurves.</param>
    /// <returns>The lowest interior level and the knots with their multiplicities, guaranteed orders, and measured continuity.</returns>
    /// <remarks>
    /// The endpoints are marked discontinuous. A regular single span has unlimited interior continuity.
    /// When every sampled section is point-sized, the estimated interior level defaults to G1.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The axis is invalid.</exception>
    /// <exception cref="ArithmeticException">A sampled evaluation exceeds the supported numeric range.</exception>
    public (SurfaceContinuityLevel MinimumInterior, SurfaceKnotContinuity[] Knots) GetKnotContinuities(SurfaceParameterAxis axis)
    {
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        var profile = GetContinuityProfile(axis == SurfaceParameterAxis.U);
        return (profile.Minimum, (SurfaceKnotContinuity[])profile.Knots.Clone());
    }

    /// <summary>Finds the interior knots that meet a maximum or exact continuity level.</summary>
    /// <param name="maximum">The highest continuity to include.</param>
    /// <param name="exact">Whether to select only the specified level.</param>
    /// <returns>The matching U and V knots, each in ascending order.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The level is invalid.</exception>
    /// <exception cref="ArithmeticException">A sampled evaluation exceeds the supported numeric range.</exception>
    public (double[] U, double[] V) FindKnotsByMaxContinuity(SurfaceContinuityLevel maximum, bool exact = false)
    {
        ValidateContinuityLevel(maximum, nameof(maximum));
        return (FindContinuityKnots(GetContinuityProfile(alongU: true).Knots, maximum, exact),
            FindContinuityKnots(GetContinuityProfile(alongU: false).Knots, maximum, exact));
    }

    /// <summary>Finds the active rectangle bounded by knot lines below the requested continuity.</summary>
    /// <param name="minimum">The lowest acceptable continuity inside the rectangle.</param>
    /// <param name="parameters">A finite point in the active parameter rectangle.</param>
    /// <param name="toward">A finite UV direction for selecting sides at nearby limiting knots.</param>
    /// <returns>The continuous rectangle containing the selected parameter or its nearby knot.</returns>
    /// <remarks>
    /// Each axis considers the nearest limiting interior knot within 1e-6 parameter units.
    /// A direction component of at least 1e-9 selects its increasing side. Other directions select its decreasing side.
    /// An active endpoint uses its interior.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter, direction, or continuity level is invalid.</exception>
    /// <exception cref="ArithmeticException">A sampled evaluation exceeds the supported numeric range.</exception>
    public Bounds2d GetDomainWithContinuity(SurfaceContinuityLevel minimum, Point2d parameters, Vector2d toward = default)
    {
        ValidateContinuityLevel(minimum, nameof(minimum));
        if (!(DomainU.Start <= parameters.X && parameters.X <= DomainU.End &&
              DomainV.Start <= parameters.Y && parameters.Y <= DomainV.End))
            throw new ArgumentOutOfRangeException(nameof(parameters));
        if (!double.IsFinite(toward.X) || !double.IsFinite(toward.Y))
            throw new ArgumentOutOfRangeException(nameof(toward));
        if (minimum == SurfaceContinuityLevel.Discontinuous)
            return new(DomainU.Start, DomainV.Start, DomainU.End, DomainV.End);

        var u = SelectContinuousInterval(GetContinuityProfile(alongU: true).Knots, minimum, parameters.X, toward.X);
        var v = SelectContinuousInterval(GetContinuityProfile(alongU: false).Knots, minimum, parameters.Y, toward.Y);
        return new(u, v);
    }

    private ContinuityProfile GetContinuityProfile(bool alongU, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ref var cache = ref (alongU ? ref _uContinuity : ref _vContinuity);
        return Volatile.Read(ref cache) ?? LazyInitializer.EnsureInitialized(ref cache, () => CalculateKnotContinuities(alongU, cancellationToken));
    }

    private ContinuityProfile CalculateKnotContinuities(bool alongU, CancellationToken cancellationToken)
    {
        var knots = ReadActiveContinuityKnots(alongU, cancellationToken);
        var transverse = ReadActiveContinuityKnots(!alongU, cancellationToken);
        var interval = new ParameterInterval(transverse[0].Parameter, transverse[^1].Parameter);
        var samples = transverse.Length switch
        {
            2 => new[] { interval.Min, interval.Max, interval.Evaluate(.5) },
            > 5 => new[] { interval.Min, interval.Evaluate(.345), interval.Evaluate(.5), interval.Evaluate(.845), interval.Max },
            _ => Array.ConvertAll(transverse, knot => knot.Parameter),
        };

        var hasSection = false;
        for (var index = 0; index < samples.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var fixedParameter = samples[index];
            var section = ReadContinuitySection(alongU, fixedParameter);
            if (IsPointSized(section))
            {
                if (hasSection || index == 0)
                    continue;
                fixedParameter = new ParameterInterval(samples[index - 1], fixedParameter).Evaluate(.5);
                section = ReadContinuitySection(alongU, fixedParameter);
                if (IsPointSized(section))
                    continue;
            }

            for (var i = 1; i < knots.Length - 1; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var knot = knots[i];
                var level = ToSurfaceContinuityLevel(CurveContinuity.Evaluate(section, knot.Parameter));
                if (level == SurfaceContinuityLevel.C0 && NormalDirectionsAgree(alongU, knot.Parameter, fixedParameter))
                    level = SurfaceContinuityLevel.G1;
                if (!hasSection || level < knot.Level)
                    knots[i] = knot with { Level = level };
            }

            hasSection = true;
            if (knots.Length == 2)
                break;
        }

        var minimum = hasSection ? SurfaceContinuityLevel.Unlimited : SurfaceContinuityLevel.G1;
        for (var i = 1; i < knots.Length - 1; i++)
            if (knots[i].Level < minimum)
                minimum = knots[i].Level;
        return new(minimum, knots);
    }

    private SurfaceKnotContinuity[] ReadActiveContinuityKnots(bool alongU, CancellationToken cancellationToken)
    {
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var domain = alongU ? DomainU : DomainV;
        var entries = new List<SurfaceKnotContinuity>();
        for (var i = 0; i < knots.Length;)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var parameter = knots[i];
            var last = i + 1;
            while (last < knots.Length && knots[last] == parameter)
                last++;
            if (domain.Start <= parameter && parameter <= domain.End)
            {
                var endpoint = parameter == domain.Start || parameter == domain.End;
                entries.Add(new(parameter, last - i, endpoint ? null : degree - (last - i),
                    endpoint ? SurfaceContinuityLevel.Discontinuous : SurfaceContinuityLevel.G1));
            }
            i = last;
        }
        return entries.ToArray();
    }

    private BSplineCurve ReadContinuitySection(bool alongU, double parameter) =>
        alongU ? CreateIsoCurveAtV(parameter) : CreateIsoCurveAtU(parameter);

    private static bool IsPointSized(BSplineCurve section)
    {
        var bounds = new Bounds3d(section.ControlPoints[0]);
        foreach (var point in section.ControlPoints)
            bounds = bounds.Include(point);
        return bounds.MaximumLength <= 1e-12 * (1 + bounds.MaximumMagnitude);
    }

    private bool NormalDirectionsAgree(bool alongU, double parameter, double transverse)
    {
        var u = alongU ? parameter : transverse;
        var v = alongU ? transverse : parameter;
        // A transverse crease can change the normal too. Compare across the
        // requested axis with the transverse side held fixed at each test.
        return Compare(SplineKnotSide.Left) && Compare(SplineKnotSide.Right);

        bool Compare(SplineKnotSide fixedSide) =>
            TryEvaluateNormal(u, v, out var left, alongU ? SplineKnotSide.Left : fixedSide,
                alongU ? fixedSide : SplineKnotSide.Left) &&
            TryEvaluateNormal(u, v, out var right, alongU ? SplineKnotSide.Right : fixedSide,
                alongU ? fixedSide : SplineKnotSide.Right) &&
            left.Dot(right) > 0.9998476951563913;
    }

    private static SurfaceContinuityLevel ToSurfaceContinuityLevel(CurveContinuity continuity) => continuity switch
    {
        (CurveContinuityOrder.Discontinuous, _) => SurfaceContinuityLevel.Discontinuous,
        (_, CurveContinuityOrder.Position) => SurfaceContinuityLevel.C0,
        (CurveContinuityOrder.Position, CurveContinuityOrder.First) => SurfaceContinuityLevel.G1,
        (CurveContinuityOrder.Position, CurveContinuityOrder.Second) => SurfaceContinuityLevel.G2,
        (CurveContinuityOrder.Position, CurveContinuityOrder.Third) => SurfaceContinuityLevel.G3,
        (CurveContinuityOrder.First, CurveContinuityOrder.First) => SurfaceContinuityLevel.C1,
        (CurveContinuityOrder.First, CurveContinuityOrder.Second) => SurfaceContinuityLevel.C1G2,
        (CurveContinuityOrder.First, CurveContinuityOrder.Third) => SurfaceContinuityLevel.C1G3,
        (CurveContinuityOrder.Second, CurveContinuityOrder.Second) => SurfaceContinuityLevel.C2,
        (CurveContinuityOrder.Second, CurveContinuityOrder.Third) => SurfaceContinuityLevel.C2G3,
        (CurveContinuityOrder.Third, CurveContinuityOrder.Third) => SurfaceContinuityLevel.C3,
        _ => throw new ArithmeticException("The isocurve continuity could not be classified."),
    };

    private static double[] FindContinuityKnots(
        SurfaceKnotContinuity[] knots, SurfaceContinuityLevel maximum, bool exact)
    {
        var matches = new List<double>();
        for (var i = 1; i < knots.Length - 1; i++)
            if (exact ? knots[i].Level == maximum : knots[i].Level <= maximum)
                matches.Add(knots[i].Parameter);
        return matches.ToArray();
    }

    private static ParameterInterval SelectContinuousInterval(
        SurfaceKnotContinuity[] knots, SurfaceContinuityLevel minimum, double parameter, double direction)
    {
        var lower = knots[0].Parameter;
        var upper = knots[^1].Parameter;
        var selected = parameter;
        if (lower < parameter && parameter < upper)
        {
            var distance = 1e-6;
            for (var i = 1; i < knots.Length - 1; i++)
            {
                var knot = knots[i];
                var current = Math.Abs(knot.Parameter - parameter);
                if (knot.Level < minimum && current < distance)
                {
                    selected = knot.Parameter;
                    distance = current;
                }
            }
        }

        for (var i = 1; i < knots.Length - 1; i++)
        {
            var knot = knots[i];
            if (knot.Level >= minimum)
                continue;
            if (knot.Parameter < selected || (knot.Parameter == selected && direction >= 1e-9))
                lower = knot.Parameter;
            else
            {
                upper = knot.Parameter;
                break;
            }
        }
        return new(lower, upper);
    }

    private static void ValidateContinuityLevel(SurfaceContinuityLevel level, string name)
    {
        if (level is < SurfaceContinuityLevel.Discontinuous or > SurfaceContinuityLevel.Unlimited)
            throw new ArgumentOutOfRangeException(name);
    }

    private sealed record ContinuityProfile(SurfaceContinuityLevel Minimum, SurfaceKnotContinuity[] Knots);
}
