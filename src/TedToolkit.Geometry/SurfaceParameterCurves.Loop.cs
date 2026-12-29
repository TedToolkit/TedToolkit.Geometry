// Adapts the occurrence and periodic loop handling in SolidCore's eval/pcurve.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Describes one oriented use of a spatial edge in a face boundary.</summary>
/// <param name="Edge">The spatial edge, its active parameters, and its traversal direction.</param>
/// <param name="AuthoredCurve">An optional polynomial or rational UV spline supplied for this occurrence.</param>
/// <param name="EdgeTolerance">An optional larger model-space tolerance specific to this edge.</param>
public readonly record struct SurfaceParameterEdgeUse(
    SurfaceBoundaryEdge Edge, ICurve2d? AuthoredCurve = null, double EdgeTolerance = 0);

public static partial class SurfaceParameterCurves
{
    internal const int MaximumBoundaryUses = 100_000;

    /// <summary>Recovers the UV curves of an ordered boundary and aligns them across periodic seams.</summary>
    /// <param name="surface">The analytic, tensor-product spline, or placed revolution support.</param>
    /// <param name="boundary">Edge uses in loop order, oriented relative to the surface's natural normal.</param>
    /// <param name="curves">The UV splines in occurrence order and in each spatial curve's own direction.</param>
    /// <param name="tolerance">The finite positive model-space tolerance, at most 1000 model units.</param>
    /// <param name="faceDomain">The optional modeled rectangle, used to select the width of a loop crossing poles.</param>
    /// <returns>True when every use has an authored or recoverable exact curve and a finite chart placement.</returns>
    /// <remarks>
    /// Authored splines must use the edge's active interval within rounding and are retained up to a
    /// whole-period translation. Their spatial consistency is the producer's responsibility. At poles the
    /// returned neighboring uses can have distinct UV endpoints at the same spatial point.
    /// The method aligns a supplied boundary and leaves topological validation to the B-rep builder.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The surface or an edge's spatial curve is null.</exception>
    /// <exception cref="ArgumentException">An authored curve has a different active interval.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, face rectangle, use count, or an edge interval is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface or an authored curve has no supported chart representation.</exception>
    public static bool TryRecoverLoop(ISurface3d surface, ReadOnlySpan<SurfaceParameterEdgeUse> boundary,
        [NotNullWhen(true)] out ICurve2d[]? curves, double tolerance = 1e-7, Bounds2d? faceDomain = null) =>
        TryRecoverLoop(surface, boundary, out curves, tolerance, faceDomain, fitMissing: false);

    /// <summary>Recovers a boundary's UV curves, fitting uses without an exact curve.</summary>
    /// <param name="surface">The analytic, tensor-product spline, or placed revolution support.</param>
    /// <param name="boundary">The directed edge uses in loop order relative to the surface's natural normal.</param>
    /// <param name="curves">The resulting UV splines in edge parameter and occurrence order.</param>
    /// <param name="tolerance">The finite positive model-space tolerance, at most 1000 model units.</param>
    /// <param name="faceDomain">The optional chart rectangle used to select a preimage and bound fitted trims.</param>
    /// <returns>True when all occurrences have usable trims and align in the chart.</returns>
    /// <remarks>
    /// Authored and recovered exact curves take precedence. Fitted curves satisfy the model-space
    /// tolerance at the sampled edge parameters. Pole joins can differ in a collapsed coordinate.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The surface or a spatial edge curve is null.</exception>
    /// <exception cref="ArgumentException">The authored curve, edge interval, tolerance, or face rectangle is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface or an authored curve supplies no supported chart representation.</exception>
    public static bool TryRecoverFittedLoop(ISurface3d surface, ReadOnlySpan<SurfaceParameterEdgeUse> boundary,
        [NotNullWhen(true)] out ICurve2d[]? curves, double tolerance = 1e-7, Bounds2d? faceDomain = null) =>
        TryRecoverLoop(surface, boundary, out curves, tolerance, faceDomain, fitMissing: true);

    internal static bool TryRecoverFittedStepLoop(ISurface3d surface, ReadOnlySpan<SurfaceParameterEdgeUse> boundary,
        [NotNullWhen(true)] out ICurve2d[]? curves, double tolerance, Bounds2d? faceDomain, double shortKnotSpanLimit) =>
        TryRecoverLoop(surface, boundary, out curves, tolerance, faceDomain, fitMissing: true, shortKnotSpanLimit: shortKnotSpanLimit);

    internal static bool TryRecoverFittedLoop(SurfaceSplineForm form, ReadOnlySpan<SurfaceParameterEdgeUse> boundary,
        [NotNullWhen(true)] out ICurve2d[]? curves, double tolerance) =>
        TryRecoverLoop(form.Spline, boundary, out curves, tolerance, form.ModeledDomain, fitMissing: true, analyticForm: form);

    internal static bool TryRecoverFittedEdge(ISurface3d surface, SurfaceBoundaryEdge edge,
        [NotNullWhen(true)] out ICurve2d? curve, double tolerance, Bounds2d? faceDomain)
    {
        ValidateRecoveryOptions(tolerance, faceDomain);
        ValidateEdgeInterval(edge, evaluateSpatialCurve: true);
        var chart = SurfaceBoundaryExtent.ExtentChart.FromSurface(surface);
        return TryRecoverExact(surface, chart, edge, out curve, tolerance, faceDomain) ||
            TryFit(surface, chart, edge, out curve, tolerance, faceDomain);
    }

    private static bool TryRecoverLoop(ISurface3d surface, ReadOnlySpan<SurfaceParameterEdgeUse> boundary,
        [NotNullWhen(true)] out ICurve2d[]? curves, double tolerance, Bounds2d? faceDomain, bool fitMissing,
        SurfaceSplineForm? analyticForm = null, double shortKnotSpanLimit = 0)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ValidateRecoveryOptions(tolerance, faceDomain);
        if (boundary.Length > MaximumBoundaryUses)
            throw new ArgumentOutOfRangeException(nameof(boundary), "A boundary can contain at most 100000 edge uses.");
        foreach (var use in boundary)
        {
            ValidateEdgeInterval(use.Edge, evaluateSpatialCurve: use.AuthoredCurve is null);
            if (use.AuthoredCurve is { } authored)
                ValidateAuthoredCurve(authored, use.Edge.Interval);
        }

        var chart = SurfaceBoundaryExtent.ExtentChart.FromSurface(surface);
        var recovered = new ICurve2d[boundary.Length];
        var cache = new Dictionary<(ICurve3d Curve, ParameterInterval Range, double Tolerance), ICurve2d>();
        curves = null;
        for (var i = 0; i < boundary.Length; i++)
        {
            var use = boundary[i];
            if (use.AuthoredCurve is { } authored)
            {
                recovered[i] = authored;
                continue;
            }
            var reach = use.EdgeTolerance > tolerance && use.EdgeTolerance <= MaximumTolerance ? use.EdgeTolerance : tolerance;
            var key = (use.Edge.Curve, use.Edge.Interval, reach);
            if (!cache.TryGetValue(key, out var curve))
            {
                if (!TryRecoverExact(surface, chart, use.Edge, out curve, reach, faceDomain) &&
                    (!fitMissing ||
                        !(analyticForm is not null && TryRecoverCylinderSection(analyticForm, use.Edge, out curve)) &&
                        !TryFit(surface, chart, use.Edge, out curve, reach, faceDomain, shortKnotSpanLimit)))
                    return false;
                cache.Add(key, curve);
            }
            recovered[i] = curve;
        }

        try
        {
            CloseLoop(chart, boundary, recovered, tolerance, faceDomain);
        }
        catch (ArithmeticException)
        {
            return false;
        }
        curves = recovered;
        return true;
    }

    internal static void ValidateAuthoredCurve(ICurve2d authored, ParameterInterval range)
    {
        if (authored is not (BSplineCurve2d or HomogeneousBSplineCurve2d))
            throw new NotSupportedException("An authored parameter curve must be a polynomial or homogeneous spline.");
        var slack = 1e-9 * Math.Max(1, range.MaximumMagnitude);
        if (Math.Abs(authored.DomainStart - range.Min) > slack || Math.Abs(authored.DomainEnd - range.Max) > slack)
            throw new ArgumentException("An authored parameter curve must use its edge's active interval.", nameof(authored));
    }

    private static void CloseLoop(SurfaceBoundaryExtent.ExtentChart chart, ReadOnlySpan<SurfaceParameterEdgeUse> boundary,
        ICurve2d[] curves, double tolerance, Bounds2d? faceDomain)
    {
        if (curves.Length == 0 || (chart.Period(0) == 0 && chart.Period(1) == 0))
            return;
        var ends = new (Point2d Start, Point2d End)[curves.Length];
        for (var i = 0; i < curves.Length; i++)
        {
            var curve = curves[i];
            var start = curve.Evaluate(curve.DomainStart);
            var end = curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
            if (!IsFinite(start) || !IsFinite(end))
                throw new ArithmeticException("A parameter curve endpoint is nonfinite.");
            ends[i] = boundary[i].Edge.IsReversed ? (end, start) : (start, end);
        }

        for (var axis = 0; axis < 2; axis++)
        {
            var period = chart.Period(axis);
            if (!(period > 0))
                continue;
            var direction = axis == 0 ? SurfaceSingularDirections.U : SurfaceSingularDirections.V;
            var poles = new bool[curves.Length];
            var hull = new ParameterInterval[curves.Length];
            for (var i = 0; i < curves.Length; i++)
            {
                poles[i] = (chart.PoleAt(ends[i].Start, tolerance) & direction) != 0;
                hull[i] = ControlBounds(curves[i], ends[i], axis);
            }
            var first = Math.Max(0, Array.IndexOf(poles, true));
            var offsets = new double[curves.Length];
            var free = new List<int>();
            var previous = first;
            for (var k = 1; k < curves.Length; k++)
            {
                var i = (first + k) % curves.Length;
                if (poles[i])
                    free.Add(k);
                var gap = Coordinate(ends[previous].End, axis) + offsets[previous] - Coordinate(ends[i].Start, axis);
                offsets[i] = WholePeriodOffset(gap, period);
                previous = i;
            }

            if (free.Count is > 0 and <= 6)
            {
                var transverse = ControlBounds(curves[0], ends[0], 1 - axis);
                for (var i = 1; i < curves.Length; i++)
                    transverse = transverse.Union(ControlBounds(curves[i], ends[i], 1 - axis));
                var width = faceDomain is { } box ? (axis == 0 ? box.Width : box.Height) : (double?)null;
                offsets = ChoosePoleTurns(curves, boundary, hull, offsets, first, free, axis, period, width,
                    1e-9 * period * transverse.Length);
            }
            var occupied = CombinedBounds(hull, offsets);
            var gapAllowance = 0d;
            for (var i = 0; i < curves.Length; i++)
            {
                if (poles[i])
                    continue;
                var before = (i + curves.Length - 1) % curves.Length;
                var gap = Coordinate(ends[i].Start, axis) + offsets[i] - Coordinate(ends[before].End, axis) - offsets[before];
                gapAllowance = Math.Max(gapAllowance, Math.Abs(gap - WholePeriodOffset(gap, period)));
            }
            var (lo, hi) = chart.PeriodRange(axis);
            var room = gapAllowance + 1e-9 * period;
            var anchor = occupied.Length <= hi - lo + 2 * room
                ? occupied.Min : occupied.Min * 0.5 + occupied.Max * 0.5;
            var baseShift = Math.Floor((anchor - lo) / period + 1e-9) * period;
            if (!Inside(baseShift) && Inside(baseShift + period))
                baseShift += period;

            for (var i = 0; i < curves.Length; i++)
            {
                var by = offsets[i] - baseShift;
                if (by == 0)
                    continue;
                if (!double.IsFinite(by))
                    throw new ArithmeticException("The period translation is outside the finite range.");
                curves[i] = Translate(curves[i], axis, by);
                ends[i] = (Translate(ends[i].Start, axis, by), Translate(ends[i].End, axis, by));
            }

            bool Inside(double shift) => occupied.Min - shift >= lo - room && occupied.Max - shift <= hi + room;
        }
    }

    private static double[] ChoosePoleTurns(ICurve2d[] curves, ReadOnlySpan<SurfaceParameterEdgeUse> boundary,
        ParameterInterval[] hull, double[] offsets, int first, List<int> free, int axis, double period,
        double? width, double flatArea)
    {
        var (unshiftedArea, translationFactors) = MeasureArea(curves, boundary, axis);
        var attempt = new double[offsets.Length];
        var best = new double[offsets.Length];
        var bestFit = double.PositiveInfinity;
        var bestIsPositive = false;
        var bestMoves = int.MaxValue;
        var combinations = (int)Math.Pow(3, free.Count);
        for (var combination = 0; combination < combinations; combination++)
        {
            var code = combination;
            var moved = 0;
            var added = 0d;
            var area = unshiftedArea;
            var nextPole = 0;
            for (var k = 0; k < offsets.Length; k++)
            {
                var i = (first + k) % offsets.Length;
                if (nextPole < free.Count && k == free[nextPole])
                {
                    var step = code % 3 - 1;
                    added += step * period;
                    code /= 3;
                    if (step != 0)
                        moved++;
                    nextPole++;
                }
                attempt[i] = offsets[i] + added;
                area += translationFactors[i] * attempt[i];
            }
            var fit = width is { } w
                ? Math.Round(Math.Abs(CombinedBounds(hull, attempt).Length - w) / period * 1e6, MidpointRounding.AwayFromZero) : 0;
            var positive = area > flatArea;
            if (fit < bestFit || (fit == bestFit &&
                ((positive && !bestIsPositive) || (positive == bestIsPositive && moved < bestMoves))))
            {
                bestFit = fit;
                bestIsPositive = positive;
                bestMoves = moved;
                (best, attempt) = (attempt, best);
            }
        }
        return best;
    }

    private static (double Area, double[] TranslationFactors) MeasureArea(ICurve2d[] curves,
        ReadOnlySpan<SurfaceParameterEdgeUse> boundary, int axis)
    {
        const int samplesPerUse = 16;
        var first = new Point2d[curves.Length];
        var last = new Point2d[curves.Length];
        var previous = default(Point2d);
        var twiceArea = 0d;
        for (var i = 0; i < curves.Length; i++)
        {
            var curve = curves[i];
            var reversed = boundary[i].Edge.IsReversed;
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            for (var k = 0; k < samplesPerUse; k++)
            {
                var fraction = (double)k / samplesPerUse;
                var point = curve.Evaluate(range.Evaluate(reversed ? 1 - fraction : fraction),
                    reversed ? SplineKnotSide.Left : SplineKnotSide.Right);
                if (!IsFinite(point))
                    throw new ArithmeticException("A parameter curve sample is nonfinite.");
                if (k == 0)
                    first[i] = point;
                if (i != 0 || k != 0)
                    twiceArea += CrossFrom(previous, point, first[0]);
                previous = point;
            }
            last[i] = previous;
        }
        // The closing segment runs to the origin used by CrossFrom, so contributes zero.
        // Within each use the linear area changes telescope to its first and last sample.
        var factors = new double[curves.Length];
        var sign = axis == 0 ? 0.5 : -0.5;
        for (var i = 0; i < curves.Length; i++)
        {
            var before = (i + curves.Length - 1) % curves.Length;
            var after = (i + 1) % curves.Length;
            factors[i] = sign * ((Coordinate(last[i], 1 - axis) - Coordinate(first[i], 1 - axis)) +
                                 (Coordinate(first[after], 1 - axis) - Coordinate(last[before], 1 - axis)));
        }
        return (twiceArea * 0.5, factors);
    }

    private static double CrossFrom(Point2d a, Point2d b, Point2d origin) =>
        (a.X - origin.X) * (b.Y - origin.Y) - (a.Y - origin.Y) * (b.X - origin.X);

    private static double WholePeriodOffset(double delta, double period) =>
        Math.Round(delta / period, MidpointRounding.AwayFromZero) * period;

    private static ParameterInterval CombinedBounds(ParameterInterval[] hull, double[] offsets)
    {
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        for (var i = 0; i < hull.Length; i++)
        {
            var min = hull[i].Min + offsets[i];
            var max = hull[i].Max + offsets[i];
            if (!double.IsFinite(min) || !double.IsFinite(max))
                throw new ArithmeticException("The translated parameter curve bounds are outside the finite range.");
            low = Math.Min(low, min);
            high = Math.Max(high, max);
        }
        return new(low, high);
    }

    private static ParameterInterval ControlBounds(ICurve2d curve, (Point2d Start, Point2d End) ends, int axis)
    {
        var min = Math.Min(Coordinate(ends.Start, axis), Coordinate(ends.End, axis));
        var max = Math.Max(Coordinate(ends.Start, axis), Coordinate(ends.End, axis));
        if (curve is BSplineCurve2d spline)
        {
            foreach (var point in spline.ControlPoints)
                Include(Coordinate(point, axis));
        }
        else if (curve is HomogeneousBSplineCurve2d rational)
        {
            foreach (var point in rational.ControlPoints)
                Include((axis == 0 ? point.Numerator.X : point.Numerator.Y) / point.Weight);
        }
        return new(min, max);

        void Include(double coordinate)
        {
            if (double.IsFinite(coordinate))
            {
                min = Math.Min(min, coordinate);
                max = Math.Max(max, coordinate);
            }
        }
    }

    private static ICurve2d Translate(ICurve2d curve, int axis, double by)
    {
        if (curve is BSplineCurve2d spline)
        {
            var controls = spline.ControlPoints.ToArray();
            for (var i = 0; i < controls.Length; i++)
                controls[i] = Translate(controls[i], axis, by);
            return new BSplineCurve2d(spline.Degree, controls, spline.Knots);
        }

        var rational = (HomogeneousBSplineCurve2d)curve;
        var homogeneous = rational.ControlPoints.ToArray();
        for (var i = 0; i < homogeneous.Length; i++)
        {
            var numerator = homogeneous[i].Numerator;
            var translated = Translate(new Point2d(numerator.X, numerator.Y), axis, by * homogeneous[i].Weight);
            homogeneous[i] = homogeneous[i] with { Numerator = new(translated.X, translated.Y) };
        }
        return new HomogeneousBSplineCurve2d(rational.Degree, homogeneous, rational.Knots);
    }

    private static Point2d Translate(Point2d point, int axis, double by)
    {
        var shifted = axis == 0 ? new Point2d(point.X + by, point.Y) : new(point.X, point.Y + by);
        return IsFinite(shifted) ? shifted : throw new ArithmeticException("A translated parameter curve control is nonfinite.");
    }

    private static double Coordinate(Point2d point, int axis) => axis == 0 ? point.X : point.Y;
}
