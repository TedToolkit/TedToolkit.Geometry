// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CreateSkinSpine and the spine route of SmBSplineSurface::CreateSkinnedSurface, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Selects where the spine constrains the first derivative along a loft.</summary>
public enum SpineLoftDerivatives
{
    /// <summary>Interpolates the section positions.</summary>
    None,
    /// <summary>Also matches spine-based derivatives on the first and last sections.</summary>
    Endpoints,
    /// <summary>Also matches spine-based derivatives on every section.</summary>
    AllSections,
}

/// <summary>Controls section placement and interpolation along a spine curve.</summary>
/// <param name="Axis">The surface axis along the spine.</param>
/// <param name="Degree">The positive degree along the loft axis. All-section derivatives use degree two or three.</param>
/// <param name="Derivatives">Where derivatives are imposed. Null limits the degree by the section count and uses endpoints from degree two.</param>
/// <param name="AlignSections">Place local sections on transported spine frames. False uses the given world-space sections.</param>
/// <param name="InitialNormal">The reference direction for the first frame's Z axis. Null constructs a perpendicular direction.</param>
/// <param name="FrameSubdivisions">The number of intermediate frame sites per section interval. Null selects five for fewer than nine sections and two otherwise. Zero uses one.</param>
/// <param name="AssumeCompatibleSections">Require the same degree and expanded knot vector on every section.</param>
public sealed record SpineLoftOptions(SurfaceParameterAxis Axis = SurfaceParameterAxis.U, int Degree = 3,
    SpineLoftDerivatives? Derivatives = null, bool AlignSections = true, Vector3d? InitialNormal = null,
    int? FrameSubdivisions = null, bool AssumeCompatibleSections = false);

public sealed partial class BSplineSurface
{
    /// <summary>Interpolates ordered sections placed along a spine.</summary>
    /// <param name="sections">At least two spline sections in consistent transverse orientation.</param>
    /// <param name="spine">A spline whose positions and tangents guide the loft.</param>
    /// <param name="spineParameters">One strictly increasing site in the active spine domain per section.</param>
    /// <param name="options">The placement, interpolation, and compatibility choices.</param>
    /// <returns>The surface and its chord-length loft sites, which are independent of the spine parameters.</returns>
    /// <remarks>
    /// In local-section mode X follows the spine tangent and Z is transported in the normal plane.
    /// Derivative constraints scale the spine velocity at each station by the ratio of neighboring
    /// section-control and spine chord lengths. Rational section weights and their rates are fitted
    /// in homogeneous coordinates. This is a section fit, so the spine supplies guidance between the fitted sites.
    /// </remarks>
    /// <exception cref="ArgumentException">The sections, degree, frame directions, or spine sites are invalid.</exception>
    /// <exception cref="ArithmeticException">A frame, derivative, or fitted control net cannot be represented.</exception>
    public static (BSplineSurface Surface, double[] SectionParameters) CreateSpineLoft(ReadOnlySpan<BSplineCurve> sections,
        BSplineCurve spine, ReadOnlySpan<double> spineParameters, SpineLoftOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(spine);
        options ??= new();
        if (sections.Length < 2 || spineParameters.Length != sections.Length)
            throw new ArgumentException("Provide two or more sections and one spine site per section.", nameof(spineParameters));
        ValidateGridParameters(spineParameters, nameof(spineParameters));
        if (spineParameters[0] < spine.DomainStart || spineParameters[^1] > spine.DomainEnd)
            throw new ArgumentOutOfRangeException(nameof(spineParameters));
        var degree = options.Derivatives is null ? Math.Min(options.Degree, sections.Length - 1) : options.Degree;
        var derivatives = options.Derivatives ?? (degree < 2 ? SpineLoftDerivatives.None : SpineLoftDerivatives.Endpoints);
        if (options.Axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V) || options.Degree < 1 ||
            !Enum.IsDefined(derivatives) || options.FrameSubdivisions is < 0 ||
            derivatives == SpineLoftDerivatives.Endpoints && (degree < 2 || degree > (long)sections.Length + 1) ||
            derivatives == SpineLoftDerivatives.AllSections && degree is not (2 or 3))
            throw new ArgumentOutOfRangeException(nameof(options));

        if (derivatives == SpineLoftDerivatives.None)
            degree = Math.Min(degree, sections.Length - 1);
        var prepared = PrepareLoftSections(sections, new(Degree: degree, AssumeCompatibleSections: options.AssumeCompatibleSections,
            SectionKnotTolerance: 1e-8));
        if (options.AlignSections)
        {
            var subdivisions = options.FrameSubdivisions ?? (sections.Length < 9 ? 5 : 2);
            PlaceSpineSections(prepared, spine, spineParameters, options.InitialNormal, Math.Max(1, subdivisions));
        }
        if (derivatives == SpineLoftDerivatives.None)
            return CreateLoft(prepared, new(options.Axis, degree, AssumeCompatibleSections: true));

        var sites = GetLoftSites(prepared);
        var fit = FitSpineLoft(prepared, spine, spineParameters, sites, degree, derivatives == SpineLoftDerivatives.AllSections);
        return (options.Axis == SurfaceParameterAxis.U ? fit : fit.SwapUV(), sites);
    }

    private static void PlaceSpineSections(BSplineCurve[] sections, BSplineCurve spine, ReadOnlySpan<double> sites,
        Vector3d? initialNormal, int subdivisions)
    {
        var stride = (long)subdivisions + 1;
        var count = (sites.Length - 1) * stride + 1;
        if (count > Array.MaxLength)
            throw new ArgumentException("The spine frame count exceeds the supported array size.", nameof(subdivisions));
        var frames = new SweepFrame[(int)count];
        var normal = initialNormal.GetValueOrDefault();
        for (var j = 0; j < frames.Length; j++)
        {
            var i = j / (int)stride;
            var sample = j % (int)stride;
            var parameter = sample == 0 ? sites[i] : double.Lerp(sites[i], sites[i + 1], sample / (double)stride);
            var (origin, tangent) = spine.EvaluateWithDerivative(parameter);
            var x = SweepUnit(tangent);
            if (j == 0 && initialNormal is null && !Frame3d.TryCreateAxes(x, null, out _, out _, out normal))
                throw new ArithmeticException("The initial spine frame cannot be represented.");
            var y = SweepUnit(SweepUnit(normal).Cross(x));
            normal = x.Cross(y);
            frames[j] = new(origin, x, y, normal);
        }
        if (frames[0].Origin.OffsetFrom(frames[^1].Origin).Length <= LoftModelTolerance &&
            frames[0].X.Subtract(frames[^1].X).Length <= LoftModelTolerance &&
            frames[0].Z.Subtract(frames[^1].Z).Length > LoftModelTolerance)
            MatchSweepFrameEnds(frames);

        for (var i = 0; i < sections.Length; i++)
        {
            var curve = sections[i];
            var frame = frames[i * (int)stride];
            var points = new Point3d[curve.ControlPoints.Length];
            for (var j = 0; j < points.Length; j++)
            {
                points[j] = frame.Place(curve.ControlPoints[j], new(1, 1, 1));
                if (!points[j].IsFinite)
                    throw new ArithmeticException("A placed section exceeds the finite coordinate range.");
            }
            sections[i] = BSplineCurve.CreateUnclamped(curve.Degree, points, curve.Knots, curve.Weights);
        }
    }

    private static BSplineSurface FitSpineLoft(BSplineCurve[] sections, BSplineCurve spine,
        ReadOnlySpan<double> spineSites, ReadOnlySpan<double> sites, int degree, bool all)
    {
        var last = sections.Length - 1;
        var first = sections[0];
        var across = first.ControlPoints.Length;
        var count = all ? 2L * sections.Length : sections.Length + 2L;
        if (count * across > Array.MaxLength || count + degree + 1L > Array.MaxLength)
            throw new ArgumentException("The spine loft control grid exceeds the supported array size.", nameof(sections));

        var closed = LoftEndSectionsCoincide(first, sections[^1]);
        var rational = Array.Exists(sections, static section => !section.Weights.IsEmpty);
        var knots = all ? BSplineCurve.GenerateHermiteKnots(sites, degree) :
            BSplineCurve.AverageInterpolationKnots(sites, degree, 1, 1);
        var rows = Array.Empty<BSplineCurve.HermiteRows>();
        var system = all ? BSplineCurve.CreateHermiteCollocation(sites, knots, degree, rational, out rows) :
            CreateLoftCollocation(sites, knots, degree, rational, endDerivatives: true);
        var weightsFit = rational ? new SpineLoftWeightFit(sites, Math.Min(degree, last)) : null;
        var spineChords = new double[last];
        var velocities = new Vector3d[sections.Length];
        var previous = spine.Evaluate(spineSites[0]);
        for (var i = 0; i <= last; i++)
        {
            var (point, velocity) = spine.EvaluateWithDerivative(spineSites[i]);
            if (i > 0)
                spineChords[i - 1] = point.OffsetFrom(previous).Length;
            velocities[i] = velocity;
            previous = point;
        }

        var points = new Point3d[(int)count * across];
        var weights = rational ? new double[points.Length] : [];
        var line = new Point3d[(int)count];
        var sectionChords = new double[last];
        for (var j = 0; j < across; j++)
        {
            weightsFit?.Solve(sections, j);
            for (var i = 0; i < last; i++)
                sectionChords[i] = sections[i + 1].ControlPoints[j].OffsetFrom(sections[i].ControlPoints[j]).Length;
            for (var i = 0; i <= last; i++)
            {
                if (!all && i > 0 && i < last)
                {
                    SetLoftValue(system, i + 1, sections[i], j);
                    continue;
                }

                var spineLength = AdjacentSpineChordLength(spineChords, i, closed);
                var sectionLength = AdjacentSpineChordLength(sectionChords, i, closed);
                var ratio = sectionLength / spineLength;
                var weightRate = weightsFit?.GetRate(i) ?? 0;
                var (value, weight) = ReadLoftControl(sections[i], j);
                var derivative = velocities[i].Scale(ratio * weight)
                    .Add(sections[i].ControlPoints[j].OffsetFrom(default).Scale(weightRate));
                if (!derivative.IsFinite || !double.IsFinite(weightRate))
                    throw new ArithmeticException("The spine chords and weight rates cannot define a finite section derivative.");
                if (all)
                    rows[i].Write(system, value, derivative, weight, weightRate);
                else
                {
                    var atStart = i == 0;
                    var step = atStart ? knots[degree + 1] - knots[1] : knots[^2] - knots[line.Length - 1];
                    step /= degree;
                    system.SetValue(atStart ? 0 : line.Length - 1, value, weight);
                    system.SetValue(atStart ? 1 : line.Length - 2, derivative.Scale(step), weightRate * step);
                }
            }
            system.Solve(line);
            for (var i = 0; i < line.Length; i++)
            {
                var index = i * across + j;
                points[index] = line[i];
                if (rational)
                {
                    var weight = system.Weights[i];
                    if (weight is < .001 or > 100)
                        throw new ArithmeticException("A spine loft control weight falls outside the SMLib fitting range.");
                    weights[index] = weight;
                }
            }
        }
        return CreateUnclamped(degree, first.Degree, points, knots, first.Knots, weights);
    }

    private static double AdjacentSpineChordLength(ReadOnlySpan<double> chords, int station, bool closed)
    {
        if (station == 0)
            return closed ? chords[0] + chords[^1] : chords[0];
        if (station == chords.Length)
            return closed ? chords[^1] + chords[0] : chords[^1];
        return chords[station - 1] + chords[station];
    }

    private sealed class SpineLoftWeightFit
    {
        private readonly SplineCollocation _system;
        private readonly int[] _first;
        private readonly double[] _derivatives;
        private readonly Point3d[] _controls;
        private readonly int _width;

        public SpineLoftWeightFit(ReadOnlySpan<double> sites, int degree)
        {
            var knots = BSplineCurve.AverageInterpolationKnots(sites, degree, 0, 0);
            _system = CreateLoftCollocation(sites, knots, degree, rational: false, endDerivatives: false);
            _first = new int[sites.Length];
            _controls = new Point3d[sites.Length];
            _width = degree + 1;
            _derivatives = new double[checked(sites.Length * _width)];
            Span<double> basis = degree < 64 ? stackalloc double[_width] : new double[_width];
            for (var i = 0; i < sites.Length; i++)
                _first[i] = SplineBasis.Evaluate(knots, sites[i], basis, _derivatives.AsSpan(i * _width, _width));
        }

        public void Solve(BSplineCurve[] sections, int across)
        {
            for (var i = 0; i < sections.Length; i++)
                _system.SetValue(i, new(LoftControlWeight(sections[i], across), 0, 0));
            _system.Solve(_controls);
        }

        public double GetRate(int station)
        {
            var result = 0d;
            var first = _first[station];
            var coefficients = _derivatives.AsSpan(station * _width, _width);
            for (var i = 0; i < _width; i++)
                result += coefficients[i] * _controls[first + i].X;
            return result;
        }
    }
}
