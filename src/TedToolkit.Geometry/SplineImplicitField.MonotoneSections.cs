// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the monotone sweeps and bounded Newton solve in ssi/src/trace2d.rs.

namespace TedToolkit.Geometry;

/// <summary>A bracketed section of an implicit field over an interval of one original spline parameter.</summary>
public sealed class SplineImplicitSection
{
    private readonly BernsteinSurfacePolynomial _polynomial;
    private readonly BernsteinSurfacePolynomial? _derivative;
    private readonly Bounds2d _domain;
    private readonly ParameterInterval _unitSweep;
    private readonly double? _constant;
    private readonly ValleyBracket? _valley;

    internal SplineImplicitSection(BernsteinSurfacePolynomial polynomial, BernsteinSurfacePolynomial? derivative,
        Bounds2d domain, SurfaceParameterAxis axis, ParameterInterval unitSweep, double? constant, bool isTangent = false)
        : this(polynomial, derivative, domain, axis, unitSweep, constant, isTangent, null)
    {
    }

    private SplineImplicitSection(BernsteinSurfacePolynomial polynomial, BernsteinSurfacePolynomial? derivative,
        Bounds2d domain, SurfaceParameterAxis axis, ParameterInterval unitSweep, double? constant, bool isTangent, ValleyBracket? valley)
    {
        (_polynomial, _derivative, _domain, _unitSweep, _constant) = (polynomial, derivative, domain, unitSweep, constant);
        _valley = valley;
        SweepAxis = axis;
        IsTangent = isTangent;
        var range = axis == SurfaceParameterAxis.U ? domain.U : domain.V;
        SweepInterval = new(range.Evaluate(unitSweep.Min), range.Evaluate(unitSweep.Max));
    }

    /// <summary>The spline parameter swept along the section.</summary>
    public SurfaceParameterAxis SweepAxis { get; }

    /// <summary>The bounded interval in the original spline chart.</summary>
    public ParameterInterval SweepInterval { get; }

    /// <summary>Whether the section represents tangential contact, including a repeated zero edge.</summary>
    public bool IsTangent { get; }

    internal SplineImplicitSection AsTangent() =>
        new(_polynomial, _derivative, _domain, SweepAxis, _unitSweep, _constant, isTangent: true);

    internal static SplineImplicitSection BesideValley(BernsteinSurfacePolynomial field, BernsteinSurfacePolynomial derivative,
        SplineImplicitSection valley, ParameterInterval interval, bool below, bool startsAtMeeting, bool endsAtMeeting) =>
        new(field, derivative, valley._domain, valley.SweepAxis, interval, null, false,
            new(valley, below, startsAtMeeting, endsAtMeeting));

    internal ParameterInterval UnitSweep => _unitSweep;

    // Only an arc from zero-edge division is pinned to an edge without a derivative
    // solve. A crossing of the remaining factor cannot justify that edge, even when
    // both branches share a solver cell. Retain the complete edge between cell cuts.
    internal Bounds2d? SourceBracket
    {
        get
        {
            if (_derivative is null && _constant is { } edge)
            {
                var alongU = SweepAxis == SurfaceParameterAxis.U;
                var at = (alongU ? _domain.V : _domain.U).Evaluate(edge);
                var fixedRange = new ParameterInterval(at, at);
                return alongU ? new Bounds2d(_domain.U, fixedRange) : new Bounds2d(fixedRange, _domain.V);
            }

            // Rounding can move a regular crossing outside the nominal sweep interval.
            // An unfactored valley contact has no fixed edge witness.
            return IsTangent ? null : _domain;
        }
    }

    internal Point2d EvaluateUnit(double station)
    {
        var across = SolveAcross(station);
        return SweepAxis == SurfaceParameterAxis.U ? new(station, across) : new(across, station);
    }

    /// <summary>Evaluates the section's two original spline parameters.</summary>
    /// <param name="parameter">A value in <see cref="SweepInterval"/>.</param>
    /// <returns>The chosen root in the cell. At a rounded interval end the closest bracket endpoint is used.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The value is outside the sweep interval.</exception>
    public Point2d Evaluate(double parameter)
    {
        if (!SweepInterval.Contains(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        var alongU = SweepAxis == SurfaceParameterAxis.U;
        var range = alongU ? _domain.U : _domain.V;
        var across = alongU ? _domain.V : _domain.U;
        var station = parameter == SweepInterval.Min ? _unitSweep.Min :
            parameter == SweepInterval.Max ? _unitSweep.Max : _unitSweep.Clamp((parameter - range.Min) / range.Length);
        var solved = across.Evaluate(SolveAcross(station));
        return alongU ? new(parameter, solved) : new(solved, parameter);
    }

    private double SolveAcross(double station)
    {
        if (_constant is { } constant)
            return constant;
        var lo = 0d;
        var hi = 1d;
        if (_valley is { } bracket)
        {
            var valley = bracket.Section.SolveAcross(station);
            if (bracket.StartsAtMeeting && station == _unitSweep.Min || bracket.EndsAtMeeting && station == _unitSweep.Max)
                return valley;
            if (bracket.Below)
                hi = valley;
            else
                lo = valley;
        }
        var line = _polynomial.GetIsoparametricCoefficients(SweepAxis, station);
        var derivative = _derivative!.GetIsoparametricCoefficients(SweepAxis, station);
        Span<double> scratch = stackalloc double[line.Length];
        var from = lo == 0 ? line[0] : Bezier.EvaluateBernstein(line, lo, scratch);
        var to = hi == 1 ? line[^1] : Bezier.EvaluateBernstein(line, hi, scratch);
        if ((from > 0) == (to > 0) || from == 0 || to == 0)
            return Math.Abs(from) <= Math.Abs(to) ? lo : hi;
        var y = double.Lerp(lo, hi, -from / (to - from));
        for (var step = 0; step < 100; step++)
        {
            var f = Bezier.EvaluateBernstein(line, y, scratch);
            if (f == 0)
                break;
            if ((f > 0) == (from > 0))
                lo = y;
            else
                hi = y;
            var delta = f / Bezier.EvaluateBernstein(derivative, y, scratch);
            var next = y - delta;
            if (next == y || hi - lo <= 4 * (Math.BitIncrement(1d) - 1))
                break;
            y = next > lo && next < hi ? next : .5 * (lo + hi);
        }
        return y;
    }

    private sealed record ValleyBracket(SplineImplicitSection Section, bool Below, bool StartsAtMeeting, bool EndsAtMeeting);
}

public sealed partial class SplineImplicitField
{
    /// <summary>Finds the zero sections when the cell's field is monotone across one parameter direction.</summary>
    /// <param name="sections">The ordered bracketed sections on success. A separated cell returns an empty array.</param>
    /// <returns>True when a coefficient sign proves separation or one derivative proves the sweep.</returns>
    /// <remarks>
    /// A section along a high edge is assigned to the next cell when the chart continues there.
    /// A fully vanishing field or a cell that needs critical-point analysis returns false.
    /// An empty result on a prepared analytic cell also requires an original-source zero exclusion.
    /// A section contradicting certified separation of the original cell is refused.
    /// </remarks>
    public bool TryGetMonotoneSections(out SplineImplicitSection[] sections)
    {
        if (!TryGetMonotoneSections(null, out sections))
            return false;
        if (sections.Length == 0)
            return CanReturnEmptyAnalyticResult(default);
        if (CanReturnAnalyticSections(default))
            return true;
        sections = [];
        return false;
    }

    // field.rs::relate_field proves separation when every source coefficient is
    // clear on one side. A nominal chart can round through that side on restriction.
    private bool CanReturnAnalyticSections(CancellationToken cancellationToken)
    {
        var source = _analyticSourceProof ?? _readAnalyticSourceProof?.Invoke(cancellationToken);
        if (source is null)
            return true;
        if (source is { Relation: SplineImplicitFieldRelation.Separated })
            return false;
        // Mixed source coefficients can still certify emptiness by outward half splits.
        // Include all four edges: the neighboring chart's ownership must not turn
        // a genuine zero shared by two cells into an exclusion for this check.
        return source is not { StrictlyOneSign: false, FieldZeros: { } proof } ||
            !proof.ProvesEmpty(false, false, cancellationToken);
    }

    private bool CanReturnEmptyAnalyticResult(CancellationToken cancellationToken)
    {
        var source = _analyticSourceProof ?? _readAnalyticSourceProof?.Invoke(cancellationToken);
        return source is null || source is { StrictlyOneSign: true } ||
            source is { FieldZeros: { } proof } && proof.ProvesEmpty(_continuesAfterU, _continuesAfterV, cancellationToken);
    }

    private bool CanUseOneSignShortcut(CancellationToken cancellationToken) =>
        _analyticSourceProof is not { StrictlyOneSign: false } ||
        _analyticSourceProof is { FieldZeros: { } proof } &&
        proof.ProvesEmpty(_continuesAfterU, _continuesAfterV, cancellationToken);

    private bool TryGetMonotoneSections(SurfaceParameterAxis? requiredAcross, out SplineImplicitSection[] sections,
        CancellationToken cancellationToken = default)
    {
        sections = [];
        if (!_hasScale)
            return false;
        var clear = RoundingThreshold * _coefficientScale;
        var (min, max) = Polynomial.CoefficientBounds;
        if (min > clear || max < -clear)
            return CanUseOneSignShortcut(cancellationToken);

        var across = requiredAcross ?? SurfaceParameterAxis.V;
        var axis = across == SurfaceParameterAxis.U ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var derivative = Polynomial.Differentiate(across);
        if (!StrictSign(derivative, clear))
        {
            if (requiredAcross.HasValue)
                return false;
            (axis, across) = (across, axis);
            derivative = Polynomial.Differentiate(across);
            if (!StrictSign(derivative, clear))
                return false;
        }
        var low = Polynomial.GetIsoparametricCoefficients(across, 0);
        var high = Polynomial.GetIsoparametricCoefficients(across, 1);
        if (Vanishing(low, clear))
        {
            sections = [Create(0, 1, 0)];
            return true;
        }
        if (Vanishing(high, clear))
        {
            if (!(across == SurfaceParameterAxis.U ? _continuesAfterU : _continuesAfterV))
                sections = [Create(0, 1, 1)];
            return true;
        }
        if (!Bezier.TryFindBernsteinRoots(low, clear, out var lowRoots) ||
            !Bezier.TryFindBernsteinRoots(high, clear, out var highRoots))
            return false;

        double[] limits = [0, .. lowRoots, .. highRoots, 1];
        Array.Sort(limits);
        var found = new List<SplineImplicitSection>();
        var from = limits[0];
        for (var i = 1; i < limits.Length; i++)
        {
            var to = limits[i];
            if (!(to - from > 1e-15))
                continue;
            var middle = double.Lerp(from, to, .5);
            var a = axis == SurfaceParameterAxis.U ? Polynomial.Evaluate(middle, 0) : Polynomial.Evaluate(0, middle);
            var b = axis == SurfaceParameterAxis.U ? Polynomial.Evaluate(middle, 1) : Polynomial.Evaluate(1, middle);
            if ((a > 0) != (b > 0))
                found.Add(Create(from, to));
            from = to;
        }
        sections = found.ToArray();
        return true;

        SplineImplicitSection Create(double start, double end, double? fixedValue = null) =>
            new(Polynomial, derivative, Domain, axis, new(start, end), fixedValue);

        static bool StrictSign(BernsteinSurfacePolynomial field, double clear)
        {
            var (lower, upper) = field.CoefficientBounds;
            return lower > clear || upper < -clear;
        }

        static bool Vanishing(ReadOnlySpan<double> coefficients, double clear)
        {
            foreach (var c in coefficients)
                if (Math.Abs(c) > clear)
                    return false;
            return true;
        }
    }
}
