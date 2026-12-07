// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CreateSkinSrf, N_CreateSkinSrfParams, and the unconstrained interpolating skin in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Controls interpolation across ordered cross-section curves.</summary>
/// <param name="Axis">The surface parameter that advances from one section to the next.</param>
/// <param name="Degree">The requested positive degree along that axis, limited by the section count.</param>
/// <param name="SmoothClosedSeam">When the end sections coincide, match their first cross-section derivatives.</param>
/// <param name="AssumeCompatibleSections">Require equal degrees and expanded knots and retain the section parameterization.</param>
/// <param name="SectionKnotTolerance">The nonnegative tolerance for merging near knots during section alignment.</param>
public sealed record SurfaceLoftOptions(SurfaceParameterAxis Axis = SurfaceParameterAxis.U, int Degree = 3,
    bool SmoothClosedSeam = false, bool AssumeCompatibleSections = false, double SectionKnotTolerance = 0);

public sealed partial class BSplineSurface
{
    private const double LoftModelTolerance = 1e-7;

    /// <summary>Interpolates a B-spline surface through ordered spline sections.</summary>
    /// <param name="sections">At least two section curves, all oriented in the same traversal direction.</param>
    /// <param name="options">The loft direction, degree, seam, and section alignment choices.</param>
    /// <param name="sectionParameters">One finite increasing site per section. Empty uses averaged chord lengths.</param>
    /// <param name="loftKnots">An optional expanded clamped knot vector in the loft direction.</param>
    /// <returns>The surface and the exact sites at which it interpolates the prepared section curves.</returns>
    /// <remarks>
    /// Compatible curves supply the transverse basis. The fit interpolates their control polygon coordinates
    /// and weights in homogeneous space, with unit weights for polynomial sections. When the first and last
    /// sections coincide and seam smoothing is enabled,
    /// a rotated interpolant estimates their shared first derivative. Smoothing requires a fitted degree of at least two.
    /// </remarks>
    /// <exception cref="ArgumentException">The sections, explicit sites, or given knots are invalid.</exception>
    /// <exception cref="ArithmeticException">A fitted basis or control point cannot be represented.</exception>
    public static (BSplineSurface Surface, double[] SectionParameters) CreateLoft(ReadOnlySpan<BSplineCurve> sections,
        SurfaceLoftOptions? options = null, ReadOnlySpan<double> sectionParameters = default,
        ReadOnlySpan<double> loftKnots = default)
    {
        options ??= new();
        if (sections.Length < 2)
            throw new ArgumentException("A loft requires at least two section curves.", nameof(sections));
        if (options.Axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V) || options.Degree < 1 ||
            !(options.SectionKnotTolerance >= 0 && double.IsFinite(options.SectionKnotTolerance)))
            throw new ArgumentOutOfRangeException(nameof(options));
        var prepared = PrepareLoftSections(sections, options);
        var sampleCount = prepared.Length;
        var sectionSize = prepared[0].ControlPoints.Length;
        var degree = Math.Min(options.Degree, sampleCount - 1);
        var rational = Array.Exists(prepared, static curve => !curve.Weights.IsEmpty);
        var closed = options.SmoothClosedSeam && LoftEndSectionsCoincide(prepared[0], prepared[^1]);
        if (closed && degree < 2)
            throw new ArgumentException("A smooth closed loft requires a fitted degree of at least two.", nameof(options));

        var parameters = sectionParameters.IsEmpty ? GetLoftSites(prepared) : sectionParameters.ToArray();
        if (parameters.Length != sampleCount)
            throw new ArgumentException("Supply one loft parameter per section.", nameof(sectionParameters));
        ValidateGridParameters(parameters, nameof(sectionParameters));
        var controlCount = checked(sampleCount + (closed ? 2 : 0));
        if ((long)controlCount * sectionSize > Array.MaxLength)
            throw new ArgumentException("The loft control grid would exceed the supported array size.", nameof(sections));
        var knots = GetLoftKnots(parameters, loftKnots, degree, controlCount, closed);
        var fit = CreateLoftCollocation(parameters, knots, degree, rational, closed);
        var seam = closed ? new LoftSeamInterpolator(prepared, degree, rational) : null;
        var controls = new Point3d[controlCount * sectionSize];
        var weights = rational ? new double[controls.Length] : [];
        var solved = new Point3d[controlCount];
        var alongU = options.Axis == SurfaceParameterAxis.U;
        var siteOffset = closed ? 1 : 0;
        for (var across = 0; across < sectionSize; across++)
        {
            SetLoftValue(fit, 0, prepared[0], across);
            for (var i = 1; i < sampleCount - 1; i++)
                SetLoftValue(fit, i + siteOffset, prepared[i], across);
            SetLoftValue(fit, controlCount - 1, prepared[^1], across);
            if (seam is not null)
            {
                var (direction, weightDerivative) = seam.GetDerivative(across);
                var nearStart = (knots[degree + 1] - knots[1]) / degree;
                var nearEnd = (knots[^2] - knots[controlCount - 1]) / degree;
                fit.SetValue(1, direction.Scale(nearStart), weightDerivative * nearStart);
                fit.SetValue(controlCount - 2, direction.Scale(nearEnd), weightDerivative * nearEnd);
            }
            fit.Solve(solved);
            for (var i = 0; i < controlCount; i++)
            {
                var index = alongU ? i * sectionSize + across : across * controlCount + i;
                controls[index] = solved[i];
                if (rational)
                {
                    var weight = fit.Weights[i];
                    if (weight is < .001 or > 100)
                        throw new ArithmeticException("A loft control weight falls outside the SMLib fitting range.");
                    weights[index] = weight;
                }
            }
        }
        var section = prepared[0];
        return (alongU
            ? CreateUnclamped(degree, section.Degree, controls, knots, section.Knots, weights)
            : CreateUnclamped(section.Degree, degree, controls, section.Knots, knots, weights), parameters);
    }

    private static BSplineCurve[] PrepareLoftSections(ReadOnlySpan<BSplineCurve> sections, SurfaceLoftOptions options)
    {
        if (!options.AssumeCompatibleSections)
            return BSplineCurve.MakeCompatible(sections, options.SectionKnotTolerance);
        var first = sections[0] ?? throw new ArgumentException("Every loft section must be non-null.", nameof(sections));
        foreach (var section in sections)
            if (section is null || section.Degree != first.Degree || !section.Knots.SequenceEqual(first.Knots))
                throw new ArgumentException("Compatible loft sections must share the degree and expanded knots.", nameof(sections));
        return sections.ToArray();
    }

    private static double[] GetLoftKnots(ReadOnlySpan<double> parameters, ReadOnlySpan<double> requested,
        int degree, int count, bool closed) =>
        GetLoftKnots(parameters, requested, degree, count, closed, closed);

    private static double[] GetLoftKnots(ReadOnlySpan<double> parameters, ReadOnlySpan<double> requested,
        int degree, int count, bool startDerivative, bool endDerivative)
    {
        if (!requested.IsEmpty)
        {
            if (requested.Length != count + degree + 1 || requested[0] != parameters[0] ||
                requested[^1] != parameters[^1])
                throw new ArgumentException("Loft knots must match the fitted count, degree, and parameter endpoints.", "loftKnots");
            SplineBasis.ValidateKnots(requested, degree, count, "loftKnots");
            return requested.ToArray();
        }
        return BSplineCurve.AverageInterpolationKnots(parameters, degree, startDerivative ? 1 : 0, endDerivative ? 1 : 0);
    }

    private static SplineCollocation CreateLoftCollocation(ReadOnlySpan<double> parameters, ReadOnlySpan<double> knots,
        int degree, bool rational, bool endDerivatives) =>
        CreateLoftCollocation(parameters, knots, degree, rational, endDerivatives, endDerivatives);

    private static SplineCollocation CreateLoftCollocation(ReadOnlySpan<double> parameters, ReadOnlySpan<double> knots,
        int degree, bool rational, bool startDerivative, bool endDerivative)
    {
        var offset = startDerivative ? 1 : 0;
        var count = parameters.Length + offset + (endDerivative ? 1 : 0);
        var band = 2L * degree < count ? degree : degree - 1;
        var system = new SplineCollocation(count, band, rational);
        system.Set(0, 0, 1);
        system.Set(count - 1, count - 1, 1);
        if (startDerivative)
        {
            system.Set(1, 0, -1);
            system.Set(1, 1, 1);
        }
        if (endDerivative)
        {
            system.Set(count - 2, count - 2, -1);
            system.Set(count - 2, count - 1, 1);
        }
        Span<double> basis = degree < 64 ? stackalloc double[degree + 1] : new double[degree + 1];
        for (var site = 1; site < parameters.Length - 1; site++)
        {
            var first = SplineBasis.Evaluate(knots, parameters[site], basis, []);
            for (var i = 0; i < basis.Length; i++)
                system.Set(site + offset, first + i, basis[i]);
        }
        return system;
    }

    private static void SetLoftValue(SplineCollocation fit, int row, BSplineCurve section, int index)
    {
        var (numerator, weight) = ReadLoftControl(section, index);
        fit.SetValue(row, numerator, weight);
    }

    private static (Vector3d Numerator, double Weight) ReadLoftControl(BSplineCurve section, int index)
    {
        var point = section.ControlPoints[index];
        var weight = section.Weights.IsEmpty ? 1 : section.Weights[index];
        var numerator = new Vector3d(point.X * weight, point.Y * weight, point.Z * weight);
        if (!numerator.IsFinite)
            throw new ArithmeticException("A homogeneous section control exceeds the finite coordinate range.");
        return (numerator, weight);
    }

    private static double LoftControlDistance(BSplineCurve a, int indexA, BSplineCurve b, int indexB)
    {
        var (left, weightA) = ReadLoftControl(a, indexA);
        var (right, weightB) = ReadLoftControl(b, indexB);
        var weightDifference = a.Weights.IsEmpty || b.Weights.IsEmpty ? 0 : weightA - weightB;
        return double.Hypot(left.Subtract(right).Length, weightDifference);
    }

    private static bool LoftEndSectionsCoincide(BSplineCurve first, BSplineCurve last)
    {
        for (var i = 0; i < first.ControlPoints.Length; i++)
            if (!(LoftControlDistance(first, i, last, i) < LoftModelTolerance))
                return false;
        return true;
    }

    private static double[] GetLoftSites(BSplineCurve[] sections, bool requireTransverseVariation = true)
    {
        // Native chord-length parameterization requires variation on both parameter axes.
        var across = sections[0].ControlPoints.Length;
        if (requireTransverseVariation && !Array.Exists(sections, section => HasTransverseLoftLength(section, across)))
            throw new ArithmeticException("Loft section spacing requires a noncollapsed section.");
        var sites = new double[sections.Length];
        var distances = new double[sections.Length];
        var count = 0;
        for (var index = 0; index < across; index++)
        {
            var sum = 0d;
            for (var i = 1; i < sections.Length; i++)
            {
                sum += LoftControlDistance(sections[i - 1], index, sections[i], index);
                distances[i] = sum;
            }
            if (!double.IsFinite(sum))
                throw new ArithmeticException("A loft chord-length sum exceeds the finite range.");
            if (sum <= LoftModelTolerance)
                continue;
            count++;
            for (var i = 1; i < sites.Length - 1; i++)
                sites[i] += distances[i] / sum;
        }
        if (count == 0)
            throw new ArithmeticException("Loft section spacing requires a noncollapsed control line.");
        for (var i = 1; i < sites.Length - 1; i++)
            sites[i] /= count;
        sites[^1] = 1;
        for (var i = 1; i < sites.Length; i++)
            if (!(sites[i] > sites[i - 1]))
                throw new ArithmeticException("The loft chord-length sites cannot be separated.");
        return sites;
    }

    private static bool HasTransverseLoftLength(BSplineCurve section, int count)
    {
        var length = 0d;
        for (var i = 1; i < count; i++)
            length += LoftControlDistance(section, i - 1, section, i);
        return length > LoftModelTolerance;
    }

    private sealed class LoftSeamInterpolator
    {
        private readonly BSplineCurve[] _rotated;
        private readonly SplineCollocation _fit;
        private readonly double[] _basisDerivative;
        private readonly int _first;
        private readonly Vector3d[] _numerators;
        private readonly double[] _weights;

        public LoftSeamInterpolator(BSplineCurve[] sections, int degree, bool rational)
        {
            _rotated = RotateLoftSections(sections);
            var sites = GetLoftSites(_rotated);
            var knots = BSplineCurve.AverageInterpolationKnots(sites, degree, 0, 0);
            _fit = CreateLoftCollocation(sites, knots, degree, rational, endDerivatives: false);
            _basisDerivative = new double[degree + 1];
            Span<double> basis = degree < 64 ? stackalloc double[degree + 1] : new double[degree + 1];
            _first = SplineBasis.Evaluate(knots, sites[sections.Length / 2], basis, _basisDerivative);
            _numerators = new Vector3d[sections.Length];
            _weights = rational ? new double[sections.Length] : [];
        }

        public (Vector3d Direction, double WeightDerivative) GetDerivative(int across)
        {
            for (var i = 0; i < _rotated.Length; i++)
                SetLoftValue(_fit, i, _rotated[i], across);
            _fit.SolveHomogeneous(_numerators, _weights);
            Vector3d direction = default;
            var weightDerivative = 0d;
            for (var i = 0; i < _basisDerivative.Length; i++)
            {
                direction = direction.Add(_numerators[_first + i].Scale(_basisDerivative[i]));
                if (_weights.Length != 0)
                    weightDerivative += _weights[_first + i] * _basisDerivative[i];
            }
            return (direction, weightDerivative);
        }
    }

    private static BSplineCurve[] RotateLoftSections(BSplineCurve[] sections)
    {
        var last = sections.Length - 1;
        var rotated = new BSplineCurve[sections.Length];
        for (var i = 0; i < sections.Length; i++)
        {
            var index = (last / 2 + i) % last;
            rotated[i] = sections[index == 0 ? last : index];
        }
        return rotated;
    }
}
