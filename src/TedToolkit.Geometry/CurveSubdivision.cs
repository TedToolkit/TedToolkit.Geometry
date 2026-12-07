// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts tessellate, build_tree and compute_parent_data in curve/curve_cache.rs.

namespace TedToolkit.Geometry;

/// <summary>Controls a curve's Bézier subdivision and the spatial hierarchy built over it.</summary>
/// <param name="ChordHeightTolerance">The maximum control-polygon deviation from the chord line.</param>
/// <param name="TurningAngleTolerance">The maximum accumulated turn in radians.</param>
/// <param name="OffAxisTolerance">The limit on the second largest world-axis extent of the control polygon.</param>
/// <param name="MaximumChordLength">The maximum distance between the endpoints of a span.</param>
/// <param name="MinimumSegments">The divisor used to set the largest parameter step. Zero and one use the whole interval.</param>
/// <param name="MinimumParameterRatio">The smallest attempted child width, as a fraction of the requested parameter interval.</param>
/// <param name="ApproximationTolerance">The sampled same-parameter error limit for cubic approximations.</param>
/// <param name="KeepFullTree">Keeps all tree levels and evaluates continuity at the original span boundaries.</param>
/// <param name="ComputeParentData">Computes combined statistics on parents. When enabled with simplification, passing parents become traversal leaves.</param>
/// <remarks>Zero disables the corresponding subdivision test, except for the approximation tolerance, which must be positive.
/// At least one of the chord-height and turning-angle tolerances must be positive.</remarks>
public sealed record CurveSubdivisionOptions(double ChordHeightTolerance = 0, double TurningAngleTolerance = 0,
    double OffAxisTolerance = 0, double MaximumChordLength = 0, int MinimumSegments = 0, double MinimumParameterRatio = 0.0001,
    double ApproximationTolerance = 5e-6, bool KeepFullTree = false, bool ComputeParentData = false);

/// <summary>Geometry and aggregate data for adjacent spans in a curve subdivision.</summary>
/// <param name="Interval">The closed range in the subdivision's parameterization.</param>
/// <param name="FirstSpanIndex">The inclusive index of the first original leaf.</param>
/// <param name="LastSpanIndex">The inclusive index of the last original leaf.</param>
/// <param name="Start">The position at the start of the first Bézier span.</param>
/// <param name="End">The position at the end of the last Bézier span.</param>
/// <param name="StartContinuity">Continuity at the lower end.</param>
/// <param name="EndContinuity">Continuity at the upper end.</param>
/// <param name="ChordLength">The span's chord length or the sum of its leaf chord lengths.</param>
/// <param name="ChordHeight">The measured control-polygon distance to the chord line. Full-tree parents omit this calculation.</param>
/// <param name="TurningAngle">The measured accumulated turn, in radians.</param>
/// <param name="Bezier">The Bézier representation of an original leaf, or null for a combined node.</param>
/// <param name="OrientedBounds">The control enclosure of an original leaf, or null for a combined node.</param>
public sealed record CurveSubdivisionData(ParameterInterval Interval, int FirstSpanIndex, int LastSpanIndex,
    Point3d Start, Point3d End, CurveContinuity StartContinuity, CurveContinuity EndContinuity,
    double ChordLength, double ChordHeight, double TurningAngle, BSplineCurve? Bezier, PseudoBox3d? OrientedBounds)
{
    internal bool HasPositionBreak { get; init; }
}

/// <summary>The ordered spans and spatial hierarchy of a Bézier curve subdivision.</summary>
public sealed class CurveSubdivision
{
    private readonly Lazy<ICurve3d?> _analyticGeometry;

    internal CurveSubdivision(ICurve3d source, ParameterInterval sourceInterval, ICurve3d parameterCurve,
        ParameterInterval parameterInterval, CurveSubdivisionData[] spans, SpatialTree<CurveSubdivisionData> tree)
    {
        SourceInterval = sourceInterval;
        ParameterCurve = parameterCurve;
        ParameterInterval = parameterInterval;
        Spans = Array.AsReadOnly(spans);
        Tree = tree;
        _analyticGeometry = new(() => source switch
        {
            Line3d or LineSegment3d or Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d or Parabola3d or Hyperbola3d => source,
            BSplineCurve spline when spline.TryGetAnalyticGeometry(out var form, sourceInterval) => form,
            _ => null,
        });
    }

    /// <summary>Gets the requested interval in the original curve's parameters.</summary>
    public ParameterInterval SourceInterval { get; }

    /// <summary>Gets the curve supplying the parameterization of the subdivision.</summary>
    /// <remarks>An exact conic subdivision can use a rational spline parameterization.</remarks>
    public ICurve3d ParameterCurve { get; }

    /// <summary>Gets the requested interval as expressed on <see cref="ParameterCurve"/>.</summary>
    public ParameterInterval ParameterInterval { get; }

    /// <summary>Gets the individual Bézier spans in source order, including those represented by a combined tree leaf.</summary>
    public IReadOnlyList<CurveSubdivisionData> Spans { get; }

    /// <summary>Gets the hierarchy enclosing the Bézier geometry, with the source curve as its owner.</summary>
    public SpatialTree<CurveSubdivisionData> Tree { get; }

    /// <summary>Gets the source itself when analytic, a recognized line or arc, or null.</summary>
    /// <remarks>Recognition runs on first access. A recovered form describes <see cref="SourceInterval"/>
    /// in the form's own parameterization.</remarks>
    public ICurve3d? AnalyticGeometry => _analyticGeometry.Value;
}

/// <summary>Builds spatial hierarchies over curve subdivisions.</summary>
public static partial class CurveSubdivisions
{
    private const int MaximumSplitHalves = 1 << 16;
    private const double MinimumSplitWidth = 1e-6;
    private static readonly CurveContinuity Smooth = new(CurveContinuityOrder.Second, CurveContinuityOrder.Second);

    /// <summary>Builds a spatial tree over a bounded curve, with original leaves in parameter order.</summary>
    /// <param name="curve">The source curve owned by the resulting hierarchy.</param>
    /// <param name="options">The subdivision tests and tree assembly options.</param>
    /// <param name="interval">A finite subinterval of the curve, or null for the full natural interval.</param>
    /// <param name="cancellationToken">Cancels subdivision or tree assembly.</param>
    /// <returns>The original spans and the ordered hierarchy.</returns>
    /// <remarks>Positive-weight splines, polylines and line segments use exact subdivisions. Other curves
    /// use cubic approximations and the tree encloses those approximations. The minimum parameter ratio
    /// and floating-point limits can stop splitting before a requested tolerance is reached.</remarks>
    /// <exception cref="ArgumentNullException">The curve or options are null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or a subdivision control is invalid.</exception>
    /// <exception cref="ArithmeticException">The subdivision exceeds the split budget or cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public static CurveSubdivision CreateSubdivision(this ICurve3d curve, CurveSubdivisionOptions options,
        ParameterInterval? interval = null, CancellationToken cancellationToken = default)
    {
        var range = Validate(curve, options, interval, cancellationToken);
        var spline = curve switch
        {
            BSplineCurve source => source,
            LineSegment3d line => line.ToBSplineCurve(),
            Polyline3d polyline => polyline.ToBSplineCurve(),
            _ => null,
        };
        return BuildSubdivision(curve, range, curve, spline, range, options, cancellationToken);
    }

    /// <summary>Builds a spatial hierarchy over an exact spline representation of the curve.</summary>
    /// <param name="curve">The source curve, retained as the tree's owner.</param>
    /// <param name="options">The geometric refinement controls and hierarchy options.</param>
    /// <param name="interval">The source interval, or null to cover the natural domain.</param>
    /// <param name="cancellationToken">Cancels subdivision or tree assembly.</param>
    /// <returns>The hierarchy and ordered leaves in the exact representation's parameterization.</returns>
    /// <remarks>Supported conics, splines, and other curves with exact Cartesian spline forms produce
    /// non-approximating leaves. Use <see cref="CurveSubdivision.ParameterInterval"/> for the selected
    /// spline domain. A rational conic's interior parameters can differ from the analytic parameters.</remarks>
    /// <exception cref="ArgumentNullException">The curve or options are null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or a subdivision control is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve has no exact positive-weight spline representation.</exception>
    /// <exception cref="ArithmeticException">The subdivision exceeds the split budget or cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public static CurveSubdivision CreateExactSubdivision(this ICurve3d curve, CurveSubdivisionOptions options,
        ParameterInterval? interval = null, CancellationToken cancellationToken = default)
    {
        var sourceRange = Validate(curve, options, interval, cancellationToken);
        var form = ExactCurveSplineForm.Read(curve, sourceRange) ??
            throw new NotSupportedException("The curve has no supported exact Cartesian spline form.");
        return BuildSubdivision(curve, sourceRange, form.Spline, form.Spline, form.Domain, options, cancellationToken);
    }

    private static CurveSubdivision BuildSubdivision(ICurve3d source, ParameterInterval sourceRange, ICurve3d curve,
        BSplineCurve? spline, ParameterInterval range, CurveSubdivisionOptions options, CancellationToken cancellationToken)
    {
        var firstSpans = spline?.GetBezierSpans(range) ?? FitInitialSpans(curve, range);
        var maxStep = range.Length / Math.Max(1, options.MinimumSegments);
        var minWidth = range.Length * options.MinimumParameterRatio;
        var spans = new List<CurveSubdivisionData>();
        var nodes = new List<SpatialTreeNode<CurveSubdivisionData>>();
        var pending = new Stack<(BSplineCurve Span, bool WasSplit)>();
        var splitHalves = 0;
        for (var i = 0; i < firstSpans.Length; i++)
        {
            var first = firstSpans[i];
            pending.Push((first, false));
            while (pending.TryPop(out var item))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (item.WasSplit && ++splitHalves > MaximumSplitHalves)
                    throw new ArithmeticException("The curve subdivision exceeds the split budget.");

                var span = item.Span;
                var spanRange = new ParameterInterval(span.DomainStart, span.DomainEnd);
                var metrics = MeasureSpan(curve, span, spanRange, options, exact: spline is not null);
                if (metrics.IsNull && (nodes.Count > 0 || item.WasSplit || i + 1 < firstSpans.Length))
                    continue;
                var middle = spanRange.Evaluate(.5);
                if (!metrics.IsNull && !metrics.Passes(spanRange.Length, maxStep, options) && spanRange.Length / 2 >= minWidth &&
                    (!item.WasSplit || spanRange.Length >= MinimumSplitWidth) && spanRange.Min < middle && middle < spanRange.Max)
                {
                    var (left, right) = spline is null ? curve.RefineCubicBezierSpan(span) : span.Split(middle);
                    pending.Push((right, true));
                    pending.Push((left, true));
                    continue;
                }

                var (box, oriented) = span.GetSubdivisionControlBounds();
                var controls = span.ControlPoints;
                var index = spans.Count;
                var data = new CurveSubdivisionData(spanRange, index, index, controls[0], controls[^1],
                    ContinuityAt(first.DomainStart, spanRange.Min), ContinuityAt(first.DomainEnd, spanRange.Max),
                    metrics.ChordLength, metrics.ChordHeight, metrics.TurningAngle, span, oriented);
                spans.Add(data);
                nodes.Add(new(box, data, SpatialNodeGeometry.General));
            }
        }

        var tree = SpatialTree<CurveSubdivisionData>.FromHierarchy(Combine(nodes, spans, options, maxStep, minWidth, cancellationToken));
        tree.Owner = source;
        return new(source, sourceRange, curve, range, spans.ToArray(), tree);

        CurveContinuity ContinuityAt(double originalBoundary, double parameter)
        {
            if (!options.KeepFullTree || parameter != originalBoundary)
                return Smooth;
            return parameter == curve.DomainStart || parameter == curve.DomainEnd ? default : CurveContinuity.Evaluate(curve, parameter);
        }
    }

    private static BSplineCurve[] FitInitialSpans(ICurve3d curve, ParameterInterval range)
    {
        var stations = new SortedSet<double> { range.Min, range.Max };
        if (curve is CurveOnSurface embedded)
        {
            foreach (var site in embedded.GetBreaks(range))
                stations.Add(site.Parameter);
        }
        else
        {
            foreach (var knot in new CurveParameterMap(curve, range, range, reversed: false).MappedKnots)
                stations.Add(knot);
        }
        return curve.CreateCubicBezierSpans(stations.ToArray());
    }

    private static SpatialTreeNode<CurveSubdivisionData> Combine(List<SpatialTreeNode<CurveSubdivisionData>> nodes,
        List<CurveSubdivisionData> spans, CurveSubdivisionOptions options, double maxStep, double minWidth, CancellationToken token)
    {
        while (nodes.Count > 1)
        {
            var next = new List<SpatialTreeNode<CurveSubdivisionData>>((nodes.Count + 1) / 2);
            for (var i = 0; i + 1 < nodes.Count; i += 2)
            {
                token.ThrowIfCancellationRequested();
                var first = nodes[i];
                var second = nodes[i + 1];
                if (!options.ComputeParentData)
                {
                    next.Add(SpatialTreeNode<CurveSubdivisionData>.Join(first, second));
                    continue;
                }

                var left = first.Data!;
                var right = second.Data!;
                var range = new ParameterInterval(left.Interval.Min, right.Interval.Max);
                var length = left.ChordLength + right.ChordLength;
                var turn = left.TurningAngle + right.TurningAngle;
                var join = left.End.OffsetFrom(right.Start).Length;
                var joined = join <= Line3d.EffectiveZero * (1 + Math.Max(left.End.MaximumMagnitude, right.Start.MaximumMagnitude));
                if (left.EndContinuity.Geometric < CurveContinuityOrder.First || !joined)
                {
                    var a = spans[left.LastSpanIndex].Bezier!;
                    var b = spans[right.FirstSpanIndex].Bezier!;
                    turn += TurningAngle(a.EvaluateJet(a.DomainEnd, SplineKnotSide.Left).FirstDerivative,
                        b.EvaluateJet(b.DomainStart, SplineKnotSide.Right).FirstDerivative);
                }
                var height = options.KeepFullTree ? 0 : CombinedChordHeight(spans, left.FirstSpanIndex, right.LastSpanIndex, left.Start, right.End);
                var data = new CurveSubdivisionData(range, left.FirstSpanIndex, right.LastSpanIndex, left.Start, right.End,
                    left.StartContinuity, right.EndContinuity, length, height, turn, null, null)
                {
                    HasPositionBreak = !joined || left.HasPositionBreak || right.HasPositionBreak,
                };
                var metrics = new SpanMetrics(length, height, turn, 0, 0, false);
                next.Add(!options.KeepFullTree && !data.HasPositionBreak &&
                    (range.Length < minWidth || metrics.Passes(range.Length, maxStep, options))
                    ? new(first.Bounds.Union(second.Bounds), data)
                    : SpatialTreeNode<CurveSubdivisionData>.Join(first, second, data: data));
            }
            if ((nodes.Count & 1) != 0)
                next.Add(nodes[^1]);
            nodes = next;
        }
        return nodes.Count > 0 ? nodes[0] : throw new ArithmeticException("The curve subdivision produced no usable spans.");
    }

    private static ParameterInterval Validate(ICurve3d curve, CurveSubdivisionOptions options, ParameterInterval? interval,
        CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(options);
        cancellationToken.ThrowIfCancellationRequested();
        if (!FiniteNonNegative(options.ChordHeightTolerance) || !FiniteNonNegative(options.TurningAngleTolerance) ||
            !(options.ChordHeightTolerance > 0 || options.TurningAngleTolerance > 0) ||
            !FiniteNonNegative(options.OffAxisTolerance) || !FiniteNonNegative(options.MaximumChordLength) ||
            options.MinimumSegments < 0 || !(options.MinimumParameterRatio >= 0 && options.MinimumParameterRatio <= 1) ||
            !(options.ApproximationTolerance > 0 && double.IsFinite(options.ApproximationTolerance)))
            throw new ArgumentOutOfRangeException(nameof(options));
        var range = interval ?? new(curve.DomainStart, curve.DomainEnd);
        if (!(curve.DomainStart <= range.Min && range.Max <= curve.DomainEnd && range.Length > 0 && double.IsFinite(range.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        return range;

        static bool FiniteNonNegative(double value) => value >= 0 && double.IsFinite(value);
    }
}
