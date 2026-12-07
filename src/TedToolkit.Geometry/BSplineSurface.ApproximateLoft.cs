// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CreateSkinSrfApprox, N_CreateSkinSrfApproxParams, and N_CreateSkinSrfApproxTol in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Controls tolerance-driven fitting across ordered sections.</summary>
/// <param name="Axis">The surface parameter that advances from section to section.</param>
/// <param name="Degree">The target loft degree, limited by the section count.</param>
/// <param name="InitialDegree">The first fitting degree. Null starts one degree below the target, with a minimum of one.</param>
/// <param name="SmoothClosedSeam">Match the first cross-section derivatives when the end sections coincide.</param>
/// <param name="AssumeCompatibleSections">Require a common degree and knot vector on input.</param>
/// <param name="SectionTolerance">Permitted model-space deviation when reducing the common transverse basis.</param>
public sealed record SurfaceApproximateLoftOptions(SurfaceParameterAxis Axis = SurfaceParameterAxis.U, int Degree = 3,
    int? InitialDegree = null, bool SmoothClosedSeam = false, bool AssumeCompatibleSections = false,
    double SectionTolerance = 0);

public sealed partial class BSplineSurface
{
    /// <summary>Fits a compact spline surface within a model-space tolerance of ordered sections.</summary>
    /// <param name="sections">At least two spline curves in consistent transverse orientation.</param>
    /// <param name="tolerance">Maximum deviation from each prepared section at its fitted site. Zero interpolates.</param>
    /// <param name="options">The loft axis, fitting degrees, seam behavior, and section compatibility budget.</param>
    /// <param name="sectionParameters">One increasing site per section. Empty derives sites and allows their refinement.</param>
    /// <returns>The surface and the exact sites to use when evaluating its sections.</returns>
    /// <remarks>
    /// The transverse preparation and longitudinal fitting have separate deviation budgets.
    /// With different input domains, exact preparation maps each section to the unit interval.
    /// Positive input weights are retained through homogeneous fitting. An unsuitable reduced basis
    /// is retried from a higher-degree interpolant. Explicit section parameters remain fixed.
    /// </remarks>
    /// <exception cref="ArgumentException">A fit option, section curve, or site sequence is invalid.</exception>
    /// <exception cref="ArithmeticException">The exact seed or an aligned control net cannot be represented.</exception>
    public static (BSplineSurface Surface, double[] SectionParameters) ApproximateLoft(ReadOnlySpan<BSplineCurve> sections,
        double tolerance, SurfaceApproximateLoftOptions? options = null, ReadOnlySpan<double> sectionParameters = default)
    {
        options ??= new();
        ValidateDeviationTolerance(tolerance);
        ValidateDeviationTolerance(options.SectionTolerance);
        if (options.Degree < 1 || options.InitialDegree is < 1 || options.InitialDegree > options.Degree)
            throw new ArgumentOutOfRangeException(nameof(options));
        var loft = new SurfaceLoftOptions(options.Axis, options.Degree,
            options.SmoothClosedSeam, options.AssumeCompatibleSections);
        var prepared = PrepareLoftFitSections(sections, loft);
        if (!options.AssumeCompatibleSections && options.SectionTolerance > 0)
            prepared = SimplifyLoftSectionBasis(prepared, options.SectionTolerance);
        var sites = GetApproximateLoftSites(prepared, sectionParameters);
        var degree = Math.Min(options.Degree, prepared.Length - 1);
        var closed = options.SmoothClosedSeam && LoftEndSectionsCoincide(prepared[0], prepared[^1]);
        if (closed && degree < 2)
            throw new ArgumentException("A smooth closed loft requires at least quadratic degree.", nameof(options));
        var initial = Math.Min(options.InitialDegree ?? Math.Max(1, degree - 1), degree);
        if (closed)
            initial = Math.Max(initial, 2);
        var (surface, parameters) = tolerance == 0
            ? (InterpolatePreparedLoft(prepared, sites, degree, closed), sites)
            : ApproximatePreparedLoft(prepared, sites, initial, degree, closed, tolerance, sectionParameters.IsEmpty);
        return (options.Axis == SurfaceParameterAxis.U ? surface : surface.SwapUV(), parameters);
    }

    /// <summary>Fits a loft through the end sections and approximates the interior sections with a fixed control count.</summary>
    /// <param name="sections">At least two spline curves in consistent transverse orientation.</param>
    /// <param name="controlPointCount">The number of longitudinal controls, from degree plus one through the section count.</param>
    /// <param name="options">The loft axis, degree, and optional seam and section alignment choices.</param>
    /// <param name="sectionParameters">One increasing site per section, or empty to use averaged chord lengths.</param>
    /// <param name="loftKnots">An expanded clamped longitudinal knot vector, or empty to cluster the sites.</param>
    /// <returns>The least-squares surface and the associated section sites.</returns>
    /// <remarks>A smooth closed seam requires four longitudinal controls and a fitted degree of at least two.</remarks>
    /// <exception cref="ArgumentException">The count, sites, sections, or knot sequence are inconsistent.</exception>
    /// <exception cref="ArithmeticException">The least-squares fit is singular or cannot be represented.</exception>
    public static (BSplineSurface Surface, double[] SectionParameters) FitLoft(ReadOnlySpan<BSplineCurve> sections,
        int controlPointCount, SurfaceLoftOptions? options = null, ReadOnlySpan<double> sectionParameters = default,
        ReadOnlySpan<double> loftKnots = default)
    {
        options ??= new();
        var prepared = PrepareLoftFitSections(sections, options);
        var sites = GetApproximateLoftSites(prepared, sectionParameters);
        var degree = Math.Min(options.Degree, sections.Length - 1);
        var closed = options.SmoothClosedSeam && LoftEndSectionsCoincide(prepared[0], prepared[^1]);
        if (controlPointCount <= degree || controlPointCount > prepared.Length || closed && (controlPointCount < 4 || degree < 2))
            throw new ArgumentOutOfRangeException(nameof(controlPointCount));
        var knots = loftKnots.IsEmpty ? BSplineCurve.ApproximationKnots(sites, controlPointCount, degree) :
            GetLoftKnots(sites, loftKnots, degree, controlPointCount, closed: false);
        var fit = FitPreparedLoft(prepared, sites, degree, knots, closed);
        return (options.Axis == SurfaceParameterAxis.U ? fit : fit.SwapUV(), sites);
    }

    private static BSplineCurve[] PrepareLoftFitSections(ReadOnlySpan<BSplineCurve> sections, SurfaceLoftOptions options)
    {
        if (sections.Length < 2)
            throw new ArgumentException("A loft needs at least two section curves.", nameof(sections));
        if (options.Axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V) || options.Degree < 1 ||
            !(options.SectionKnotTolerance >= 0 && double.IsFinite(options.SectionKnotTolerance)))
            throw new ArgumentOutOfRangeException(nameof(options));
        return PrepareLoftSections(sections, options);
    }

    private static double[] GetApproximateLoftSites(BSplineCurve[] sections, ReadOnlySpan<double> parameters)
    {
        if (parameters.IsEmpty)
            return GetLoftSites(sections);
        if (parameters.Length != sections.Length)
            throw new ArgumentException("Supply one parameter per section.", nameof(parameters));
        ValidateGridParameters(parameters, nameof(parameters));
        return parameters.ToArray();
    }

    private static BSplineCurve[] SimplifyLoftSectionBasis(BSplineCurve[] sections, double tolerance)
    {
        var count = sections.Length;
        var across = sections[0].ControlPoints.Length;
        if ((long)count * across > Array.MaxLength)
            throw new ArgumentException("The section control grid exceeds the supported array size.", nameof(sections));
        var sites = new double[count];
        var points = new Point3d[count * across];
        var weights = Array.Exists(sections, static curve => !curve.Weights.IsEmpty) ? new double[points.Length] : [];
        for (var i = 0; i < count; i++)
        {
            sites[i] = i / (double)(count - 1);
            var row = sections[i];
            row.ControlPoints.CopyTo(points.AsSpan(i * across, across));
            if (weights.Length != 0)
                for (var j = 0; j < across; j++)
                    weights[i * across + j] = LoftControlWeight(row, j);
        }
        var first = sections[0];
        var stack = new BSplineSurface(1, first.Degree, points, BSplineCurve.AverageInterpolationKnots(sites, 1, 0, 0),
            first.Knots, weights);
        var simplified = stack.RemoveKnots(tolerance, removeU: false).Surface;
        if (ReferenceEquals(stack, simplified))
            return sections;
        var result = new BSplineCurve[count];
        for (var i = 0; i < count; i++)
            result[i] = simplified.CreateIsoCurveAtU(sites[i]);
        return result;
    }

    private static (BSplineSurface, double[]) ApproximatePreparedLoft(BSplineCurve[] sections, double[] originalSites,
        int initial, int target, bool closed, double tolerance, bool adjustSites)
    {
        var reference = Array.ConvertAll(sections, curve => curve.RefinePointQuerySpans(new(curve.DomainStart, curve.DomainEnd)));
        if (!adjustSites)
        {
            // The wrapper first tries a clustered basis with two fewer controls per degree.
            var count = sections.Length - 2 * target + 1;
            if (count > target && (!closed || count >= 4))
            {
                var knots = BSplineCurve.ApproximationKnots(originalSites, count, target);
                var candidate = TryFitPreparedLoft(sections, originalSites, target, knots, closed);
                if (candidate is not null && candidate.FitsLoftSections(reference, originalSites, tolerance))
                    return (candidate.SimplifyLoftAtSections(reference, originalSites, closed, tolerance), originalSites);
            }
        }
        for (var seed = initial; seed <= target; seed++)
        {
            var sites = originalSites;
            BSplineSurface surface;
            try
            {
                surface = InterpolatePreparedLoft(sections, sites, seed, closed);
            }
            catch (ArithmeticException) when (seed < target)
            {
                continue;
            }
            while (true)
            {
                surface = surface.SimplifyLoftAtSections(reference, sites, closed, tolerance);
                if (surface.DegreeU == target)
                    return (surface, sites);
                if (surface.ControlPointCountU >= sections.Length)
                    break;
                var next = surface.DegreeU + 1;
                var knots = RaiseFittingKnots(surface._knotsU, surface.DegreeU, next, preserveContinuity: false);
                var candidate = TryFitPreparedLoft(sections, sites, next, knots, closed);
                if (candidate is null)
                    break;
                if (adjustSites && candidate.TryRefineLoftSites(sections, sites, out var adjusted) &&
                    candidate.FitsLoftSections(reference, adjusted, tolerance))
                    sites = adjusted;
                else if (!candidate.FitsLoftSections(reference, sites, tolerance))
                    break;
                surface = candidate;
            }
        }
        throw new ArithmeticException("No approximate loft could be represented.");
    }

    private static BSplineSurface InterpolatePreparedLoft(BSplineCurve[] sections, double[] sites, int degree, bool closed) =>
        CreateLoft(sections, new(Degree: degree, SmoothClosedSeam: closed, AssumeCompatibleSections: true), sites).Surface;

    private static BSplineSurface? TryFitPreparedLoft(BSplineCurve[] sections, double[] sites, int degree, double[] knots,
        bool closed)
    {
        try
        {
            return FitPreparedLoft(sections, sites, degree, knots, closed);
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    private static BSplineSurface FitPreparedLoft(BSplineCurve[] sections, double[] sites, int degree, double[] knots, bool closed)
    {
        var count = knots.Length - degree - 1;
        var first = sections[0];
        var across = first.ControlPoints.Length;
        if ((long)count * across > Array.MaxLength)
            throw new ArgumentException("The fitted loft control grid exceeds the supported array size.", nameof(sections));
        var rational = Array.Exists(sections, static curve => !curve.Weights.IsEmpty);
        var system = new GridAxisFit(sites, count, degree, leastSquares: true, knots, constrainStart: closed, constrainEnd: closed);
        var seam = closed ? FitApproximateLoftSeam(sections, degree, count) : [];
        var samples = new Point3d[sites.Length];
        var weightSamples = rational ? new Point3d[sites.Length] : [];
        var line = new Point3d[count];
        var weightLine = rational ? new Point3d[count] : [];
        var controls = new Point3d[count * across];
        var weights = rational ? new double[controls.Length] : [];
        for (var j = 0; j < across; j++)
        {
            for (var i = 0; i < sections.Length; i++)
            {
                var (numerator, weight) = ReadLoftControl(sections[i], j);
                samples[i] = numerator.AsPoint();
                if (rational)
                    weightSamples[i] = new(weight, 0, 0);
            }
            var (derivative, weightDerivative) = closed ? seam[j] : default;
            system.Solve(samples, line, closed ? derivative : null, closed ? derivative : null);
            if (rational)
            {
                Vector3d? rate = closed ? new Vector3d(weightDerivative, 0, 0) : null;
                system.Solve(weightSamples, weightLine, rate, rate);
            }
            for (var i = 0; i < count; i++)
            {
                var index = i * across + j;
                if (!rational)
                {
                    controls[index] = line[i];
                    continue;
                }
                var weight = weightLine[i].X;
                if (!(weight is >= .001 and <= 100))
                    throw new ArithmeticException("An approximate loft control weight falls outside the SMLib fitting range.");
                var point = line[i].OffsetFrom(default).Divide(weight).AsPoint();
                if (!point.IsFinite)
                    throw new ArithmeticException("An approximate loft control exceeds the finite coordinate range.");
                weights[index] = weight;
                controls[index] = point;
            }
        }
        return CreateUnclamped(degree, first.Degree, controls, knots, first.Knots, weights);
    }

    private static (Vector3d Derivative, double WeightRate)[] FitApproximateLoftSeam(BSplineCurve[] sections, int degree, int count)
    {
        var rotated = RotateLoftSections(sections);
        var sites = GetLoftSites(rotated);
        var knots = BSplineCurve.ApproximationKnots(sites, count, degree);
        var fit = FitPreparedLoft(rotated, sites, degree, knots, closed: false);
        var across = fit.ControlPointCountV;
        var result = new (Vector3d, double)[across];
        Span<double> basis = degree < 64 ? stackalloc double[degree + 1] : new double[degree + 1];
        Span<double> derivatives = degree < 64 ? stackalloc double[degree + 1] : new double[degree + 1];
        var first = SplineBasis.Evaluate(knots, sites[sites.Length / 2], basis, derivatives, SplineKnotSide.Left);
        for (var j = 0; j < across; j++)
        {
            var derivative = default(Vector3d);
            var weightRate = 0d;
            for (var i = 0; i < derivatives.Length; i++)
            {
                var index = (first + i) * across + j;
                var weight = fit._weights.Length == 0 ? 1 : fit._weights[index];
                var rate = weight * derivatives[i];
                derivative = derivative.Add(fit._controlPoints[index].OffsetFrom(default).Scale(rate));
                if (fit._weights.Length != 0)
                    weightRate += rate;
            }
            result[j] = (derivative, weightRate);
        }
        return result;
    }

    private BSplineSurface SimplifyLoftAtSections(BSplineCurve[] reference, double[] sites, bool closed, double tolerance)
    {
        var current = this;
        while (true)
        {
            var best = new RemovalCandidate(null, double.PositiveInfinity, true);
            for (var i = DegreeU + 1; i < current.ControlPointCountU; i++)
            {
                var knot = current._knotsU[i];
                if (knot == current._knotsU[i - 1] || closed &&
                    (knot == current._knotsU[DegreeU + 1] || knot == current._knotsU[current.ControlPointCountU - 1]))
                    continue;
                var candidate = current.RecoverSurfaceRemoval(alongU: true, knot, batch: true);
                if (candidate.Surface is { } surface && candidate.Residual < best.Residual &&
                    surface.FitsLoftSections(reference, sites, tolerance))
                    best = candidate;
            }
            if (best.Surface is not { } next)
                return current;
            current = next;
        }
    }

    private bool FitsLoftSections(BSplineCurve[] reference, double[] sites, double tolerance)
    {
        for (var i = 0; i < sites.Length; i++)
            if (!reference[i].FitsSplineDeviation(CreateIsoCurveAtU(sites[i]), tolerance))
                return false;
        return true;
    }

    private bool TryRefineLoftSites(BSplineCurve[] sections, double[] sites, out double[] adjusted)
    {
        adjusted = (double[])sites.Clone();
        try
        {
            var transverse = GetGrevilleSites(sections[0]);
            var longitudes = Array.ConvertAll(transverse, parameter => CreateIsoCurveAtV(parameter));
            for (var i = 1; i < sites.Length - 1; i++)
            {
                var limit = new ParameterInterval(adjusted[i - 1], sites[i + 1]);
                var sum = 0d;
                for (var j = 0; j < transverse.Length; j++)
                {
                    var drop = longitudes[j].SolveLocalPoint(sections[i].Evaluate(transverse[j]), sites[i], interval: limit);
                    sum += drop?.Parameters.Min ?? sites[i];
                }
                var site = sum / transverse.Length;
                if (!(limit.Min < site && site < limit.Max))
                    return false;
                adjusted[i] = site;
            }
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
