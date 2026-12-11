// Adapts the offset section solve and synchronized rail fit in SolidCore's blend/fillet_intersector.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using static TedToolkit.Geometry.CertifiedSplinePartials;

namespace TedToolkit.Geometry;

/// <summary>The rebuilt centerline and contact rails sharing one traversal parameter.</summary>
/// <param name="Centerline">The spline through the ball centers.</param>
/// <param name="FirstRail">The rail on the first unoffset support.</param>
/// <param name="SecondRail">The rail on the second unoffset support.</param>
/// <param name="FirstParameters">The first rail in its support chart.</param>
/// <param name="SecondParameters">The second rail in its support chart.</param>
public sealed partial record RebuiltRoundRails(BSplineCurve Centerline, BSplineCurve FirstRail, BSplineCurve SecondRail,
    BSplineCurve2d FirstParameters, BSplineCurve2d SecondParameters);

public static partial class ExactRoundBuilder
{
    /// <summary>Rebuilds a constant-offset centerline and its two contact rails through planned round sections.</summary>
    /// <param name="plan">The order and closure of the guide used to project the rail ends.</param>
    /// <param name="railEnds">The original round section witnesses, including their offset-support parameters and traversal tangents.</param>
    /// <param name="first">The first surface and signed offset. Each station supplies its own seed.</param>
    /// <param name="firstChart">The first surface's parameter rectangle for seam handling and its closed directions.</param>
    /// <param name="second">The second surface and signed offset. Each station supplies its own seed.</param>
    /// <param name="secondChart">The second surface's parameter rectangle for seam handling and its closed directions.</param>
    /// <param name="maximumDeviation">The finite positive model-space tolerance for the sampled fit and rail lifts.</param>
    /// <param name="rails">The five synchronized splines when a trace succeeds.</param>
    /// <param name="cancellationToken">Cancels tracing and refinement.</param>
    /// <returns>True when a regular branch is resolved and sampled acceptance succeeds.</returns>
    /// <remarks>
    /// Each successive pair of section centers and tangents guides normal-plane solves on the two offset surfaces.
    /// The first section is at zero and each successive section advances one unit. The rail positions and derivatives
    /// are evaluated on the unoffset surfaces. A seam retry can change the endpoint
    /// representatives. Rail parameters are kept continuous and can run beyond a closed chart by whole periods.
    /// Fits are checked at three interior points of each cubic span. Place additional section witnesses along the intended
    /// path if a pair of endpoints does not determine one regular branch.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The plan or a support surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The maximum deviation or a chart is invalid.</exception>
    /// <exception cref="ArgumentException">The offsets or the planned witnesses are invalid.</exception>
    /// <exception cref="OperationCanceledException">The token was canceled.</exception>
    public static bool TryRebuildRoundRails(RoundRailStationPlan plan, ReadOnlySpan<RoundSectionWitness> railEnds,
        RoundStationSupport first, RoundSectionChart firstChart, RoundStationSupport second, RoundSectionChart secondChart,
        double maximumDeviation, [NotNullWhen(true)] out RebuiltRoundRails? rails, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(first.Support.Surface);
        ArgumentNullException.ThrowIfNull(second.Support.Surface);
        if (!(maximumDeviation > 0 && double.IsFinite(maximumDeviation)))
            throw new ArgumentOutOfRangeException(nameof(maximumDeviation));
        if (!double.IsFinite(first.Support.SignedOffset) || !double.IsFinite(second.Support.SignedOffset))
            throw new ArgumentException("Round rail offsets must be finite.");
        cancellationToken.ThrowIfCancellationRequested();

        RebuiltRoundRails? result = null;
        var solveTolerance = Math.Max(double.Epsilon, maximumDeviation / 32);
        var success = TryTraceRoundThroughStations(plan, railEnds, firstChart, secondChart, Trace, out _, seamTolerance: 1e-8);
        rails = result;
        return success && rails is not null;

        bool Trace(Span<RoundSectionWitness> stations)
        {
            if (stations.Length < 2)
                return false;
            var spans = new List<RoundRailSpan>(stations.Length - 1);
            var previousFirst = stations[0].Sample.FirstParameters;
            var previousSecond = stations[0].Sample.SecondParameters;
            try
            {
                for (var i = 1; i < stations.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var from = stations[i - 1];
                    var to = stations[i];
                    var chord = to.Sample.Point.OffsetFrom(from.Sample.Point);
                    if (!chord.TryGetLengthAndDirection(out var length, out var direction) || !double.IsFinite(length) ||
                        !from.Tangent.TryNormalizeDirection(out var start) || !to.Tangent.TryNormalizeDirection(out var end))
                        return false;
                    var guide = new HermiteCurve3d(from.Sample.Point, DirectedTangent(start), to.Sample.Point, DirectedTangent(end));
                    var nextFirst = LiftRoundRailParameters(to.Sample.FirstParameters, previousFirst, firstChart);
                    var nextSecond = LiftRoundRailParameters(to.Sample.SecondParameters, previousSecond, secondChart);
                    if (!Solve(guide, 0, previousFirst, previousSecond, out var a) ||
                        spans.Count > 0 && !JoinsPreviousSpan(spans[^1], a, maximumDeviation / 8) ||
                        !Solve(guide, 1, nextFirst, nextSecond, out var b) ||
                        !FitSpan(guide, i - 1, 0, a, 1, b, 0, spans))
                        return false;
                    (previousFirst, previousSecond) = (b.FirstUv, b.SecondUv);

                    Vector3d DirectedTangent(Vector3d tangent) => tangent.Scale(tangent.Dot(direction) < 0 ? -length : length);
                }
                result = BuildRebuiltRails(spans);
                return true;
            }
            catch (ArithmeticException)
            {
                return false;
            }
        }

        bool Solve(HermiteCurve3d guide, double t, Point2d seedA, Point2d seedB, out RoundRailJet jet)
        {
            jet = default;
            var a = first with { Seed = WrapRoundRailParameters(seedA, firstChart) };
            var b = second with { Seed = WrapRoundRailParameters(seedB, secondChart) };
            if (!TrySolveSpineStation(a, b, guide.EvaluateJet(t), solveTolerance, includeAcceleration: false,
                    out var sample, out var rateA, out var rateB, out _) ||
                !TryReadZeroOffsetRail(a, sample.FirstParameters, rateA, out _, out var tangentA) ||
                !TryReadZeroOffsetRail(b, sample.SecondParameters, rateB, out _, out var tangentB))
                return false;
            var uvA = LiftRoundRailParameters(sample.FirstParameters, seedA, firstChart);
            var uvB = LiftRoundRailParameters(sample.SecondParameters, seedB, secondChart);
            jet = new(sample, uvA, uvB, tangentA, tangentB, rateA, rateB);
            return IsRoundUvFinite(uvA) && IsRoundUvFinite(uvB);
        }

        bool FitSpan(HermiteCurve3d guide, double offset, double lo, RoundRailJet a, double hi, RoundRailJet b,
            int depth, List<RoundRailSpan> spans)
        {
            const int maximumDepth = 12;
            cancellationToken.ThrowIfCancellationRequested();
            var width = hi - lo;
            var span = new RoundRailSpan(offset + lo, offset + hi, a, b, width);
            if (!Check(.5, out var middle))
                return false;
            if (Accept(span, .5, middle) && Check(.25, out var p) && Accept(span, .25, p) && Check(.75, out var q) && Accept(span, .75, q))
            {
                spans.Add(span);
                return true;
            }

            var mid = double.Lerp(lo, hi, .5);
            return depth < maximumDepth && FitSpan(guide, offset, lo, a, mid, middle, depth + 1, spans) &&
                FitSpan(guide, offset, mid, middle, hi, b, depth + 1, spans);

            bool Check(double f, out RoundRailJet found) => Solve(guide, double.Lerp(lo, hi, f),
                Interpolate(a.FirstUv, b.FirstUv, f), Interpolate(a.SecondUv, b.SecondUv, f), out found);
        }

        bool Accept(RoundRailSpan span, double t, RoundRailJet actual)
        {
            var center = span.Centerline.Evaluate(t);
            var railA = span.FirstRail.Evaluate(t);
            var railB = span.SecondRail.Evaluate(t);
            var q = span.FirstUv.Evaluate(t);
            var s = span.SecondUv.Evaluate(t);
            return center.OffsetFrom(actual.Sample.Center).Length <= maximumDeviation &&
                railA.OffsetFrom(actual.Sample.FirstContact).Length <= maximumDeviation &&
                railB.OffsetFrom(actual.Sample.SecondContact).Length <= maximumDeviation &&
                TryReadZeroOffsetRail(first, WrapRoundRailParameters(new(q.X, q.Y), firstChart), default, out var liftA, out _) &&
                TryReadZeroOffsetRail(second, WrapRoundRailParameters(new(s.X, s.Y), secondChart), default, out var liftB, out _) &&
                railA.OffsetFrom(liftA).Length <= maximumDeviation && railB.OffsetFrom(liftB).Length <= maximumDeviation;
        }

        static Point2d Interpolate(Point2d a, Point2d b, double fraction) => new(double.Lerp(a.X, b.X, fraction), double.Lerp(a.Y, b.Y, fraction));
    }

    private static bool JoinsPreviousSpan(RoundRailSpan previous, RoundRailJet next, double tolerance) =>
        previous.Centerline.End.OffsetFrom(next.Sample.Center).Length <= tolerance &&
        previous.FirstRail.End.OffsetFrom(next.Sample.FirstContact).Length <= tolerance &&
        previous.SecondRail.End.OffsetFrom(next.Sample.SecondContact).Length <= tolerance;

    private static bool TryReadZeroOffsetRail(RoundStationSupport support, Point2d parameters, Vector2d rate,
        out Point3d point, out Vector3d tangent)
    {
        point = default;
        tangent = default;
        var extension = support.AnalyticExtension;
        Span<Vector3d> partials = stackalloc Vector3d[StationCount];
        if (!TryReadStationSupport(support, ref extension, ref parameters, 1, partials))
            return false;
        point = partials[0].AsPoint();
        tangent = ReadFootRate(partials, rate.X, rate.Y);
        return point.IsFinite && tangent.IsFinite;
    }

    private static Point2d WrapRoundRailParameters(Point2d p, RoundSectionChart chart) => new(
        (chart.Seams & SurfaceSeamDirections.U) == 0 ? p.X : PeriodicParameterMath.WrapInto(p.X, chart.Domain.U),
        (chart.Seams & SurfaceSeamDirections.V) == 0 ? p.Y : PeriodicParameterMath.WrapInto(p.Y, chart.Domain.V));

    private static Point2d LiftRoundRailParameters(Point2d p, Point2d seed, RoundSectionChart chart) => new(
        (chart.Seams & SurfaceSeamDirections.U) == 0 ? p.X : Lift(p.X, seed.X, chart.Domain.Width),
        (chart.Seams & SurfaceSeamDirections.V) == 0 ? p.Y : Lift(p.Y, seed.Y, chart.Domain.Height));

    private static double Lift(double p, double seed, double period) => p + Math.Round((seed - p) / period) * period;

    private static RebuiltRoundRails BuildRebuiltRails(List<RoundRailSpan> spans)
    {
        var knots = new double[checked(3 * spans.Count + 5)];
        knots.AsSpan(0, 4).Fill(spans[0].Start);
        for (var i = 0; i < spans.Count; i++)
            knots.AsSpan(3 * i + 4, 3).Fill(spans[i].End);
        knots[^1] = spans[^1].End;
        return new(Build(static s => s.Centerline), Build(static s => s.FirstRail), Build(static s => s.SecondRail),
            BSplineCurve2d.FromPolynomialFit(Build(static s => s.FirstUv)), BSplineCurve2d.FromPolynomialFit(Build(static s => s.SecondUv)));

        BSplineCurve Build(Func<RoundRailSpan, HermiteCurve3d> select)
        {
            var controls = new Point3d[knots.Length - 4];
            controls[0] = select(spans[0]).Start;
            for (var i = 0; i < spans.Count; i++)
            {
                var hermite = select(spans[i]);
                var cursor = 1 + i * 3;
                controls[cursor] = hermite.Start.Along(hermite.StartDerivative, 1d / 3);
                controls[cursor + 1] = hermite.End.Along(hermite.EndDerivative, -1d / 3);
                controls[cursor + 2] = hermite.End;
            }
            return new(3, controls, knots);
        }
    }

    private readonly record struct RoundRailJet(RollingBallSpineSample Sample, Point2d FirstUv, Point2d SecondUv,
        Vector3d FirstTangent, Vector3d SecondTangent, Vector2d FirstRate, Vector2d SecondRate);

    private readonly record struct RoundRailSpan
    {
        internal RoundRailSpan(double start, double end, RoundRailJet a, RoundRailJet b, double width)
        {
            Start = start;
            End = end;
            Centerline = new(a.Sample.Center, a.Sample.Derivative.Scale(width), b.Sample.Center, b.Sample.Derivative.Scale(width));
            FirstRail = new(a.Sample.FirstContact, a.FirstTangent.Scale(width), b.Sample.FirstContact, b.FirstTangent.Scale(width));
            SecondRail = new(a.Sample.SecondContact, a.SecondTangent.Scale(width), b.Sample.SecondContact, b.SecondTangent.Scale(width));
            FirstUv = Uv(a.FirstUv, a.FirstRate, b.FirstUv, b.FirstRate);
            SecondUv = Uv(a.SecondUv, a.SecondRate, b.SecondUv, b.SecondRate);

            HermiteCurve3d Uv(Point2d p, Vector2d d, Point2d q, Vector2d e) =>
                new(new(p.X, p.Y, 0), new(d.X * width, d.Y * width, 0), new(q.X, q.Y, 0), new(e.X * width, e.Y * width, 0));
        }

        internal double Start { get; }
        internal double End { get; }
        internal HermiteCurve3d Centerline { get; }
        internal HermiteCurve3d FirstRail { get; }
        internal HermiteCurve3d SecondRail { get; }
        internal HermiteCurve3d FirstUv { get; }
        internal HermiteCurve3d SecondUv { get; }
    }
}
