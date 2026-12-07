// Adapts angle following and cubic Hermite construction in SolidCore's assembly/wound.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SurfaceParameterCurves
{
    private const int MaximumWoundPieces = 4000;
    private const int MaximumTrimControls = 4096;
    private const int MaximumWoundSubdivisions = 30;

    /// <summary>Traces a spatial edge in the unwrapped quarter-arc chart of a cylinder or cone.</summary>
    /// <param name="label">The analytic cylinder or cone that supplies the axis and radius.</param>
    /// <param name="edge">The spatial edge in its original parameters.</param>
    /// <param name="curve">The cubic UV spline in the direction of the spatial curve on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance, at most 1000 model units.</param>
    /// <returns>True when the projected edge admits a bounded piecewise cubic lift.</returns>
    /// <remarks>
    /// U starts on the principal angular branch and advances four units per complete turn.
    /// V is height along the axis. The error bound is relative to the edge's radial projection
    /// onto the analytic surface and uses one tenth of <paramref name="tolerance"/>.
    /// The caller can translate the result by whole turns when assembling a face.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The label or spatial curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge interval or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The label supplies no valid cylinder or cone.</exception>
    public static bool TryTraceWoundEdge(IBrepFaceLabel label, SurfaceBoundaryEdge edge,
        [NotNullWhen(true)] out BSplineCurve2d? curve, double tolerance = 1e-7)
    {
        ArgumentNullException.ThrowIfNull(label);
        ValidateRecoveryOptions(tolerance, null);
        ValidateEdgeInterval(edge, evaluateSpatialCurve: true);
        var axis = WoundAxis.FromLabel(label);
        return TryTraceWoundEdge(axis, edge, out curve, tolerance);
    }

    private static bool TryTraceWoundEdge(WoundAxis axis, SurfaceBoundaryEdge edge,
        [NotNullWhen(true)] out BSplineCurve2d? result, double tolerance)
    {
        var pieces = TraceWoundPieces(axis, edge, tolerance);
        result = pieces is null ? null : BuildWoundCurve(pieces);
        return result is not null;
    }

    internal static double[] PlanWoundSplits(IBrepFaceLabel label, SurfaceBoundaryEdge edge, double tolerance)
    {
        ValidateRecoveryOptions(tolerance, null);
        ValidateEdgeInterval(edge, evaluateSpatialCurve: true);
        if (edge.Curve is not (BSplineCurve or HomogeneousBSplineCurve))
            return [];
        var pieces = TraceWoundPieces(WoundAxis.FromLabel(label), edge, tolerance);
        if (pieces is null)
            return [];
        const int limit = MaximumTrimControls / 2;
        var controls = 2 * pieces.Count + 2;
        for (var i = 1; i < pieces.Count; i++)
            controls += HasSlopeBreak(pieces[i - 1].End, pieces[i].Start) ? 1 : 0;
        var parts = (controls + limit - 1) / limit;
        if (parts < 2)
            return [];

        // Spread cuts over the certified pieces and also cap each part's control count.
        var cuts = new List<double>(parts - 1);
        var nextPart = 1;
        var partControls = 4;
        for (var i = 1; i < pieces.Count; i++)
        {
            var joint = HasSlopeBreak(pieces[i - 1].End, pieces[i].Start) ? 3 : 2;
            var evenCut = nextPart < parts && i >= pieces.Count * nextPart / parts;
            if (evenCut || partControls + joint > limit)
            {
                cuts.Add(pieces[i].Start.Parameter);
                partControls = 4;
                if (evenCut)
                    nextPart++;
            }
            else
                partControls += joint;
        }
        return [.. cuts];
    }

    private static List<WoundPiece>? TraceWoundPieces(WoundAxis axis, SurfaceBoundaryEdge edge, double tolerance)
    {
        try
        {
            var source = WoundSource.Create(edge.Curve, axis.Frame);
            if (source is null)
                return null;
            var stops = ReadWoundStops(axis, edge, source.Knots);
            if (stops.Length - 1 > MaximumWoundPieces / 4)
                return null;
            var pieces = new List<WoundPiece>();
            var start = axis.ReadEnd(edge.Curve, stops[0], SplineKnotSide.Right, null);
            for (var i = 1; i < stops.Length; i++)
            {
                var t = stops[i];
                var end = axis.ReadEnd(edge.Curve, t, SplineKnotSide.Left, start);
                if (!AppendWoundPieces(axis, edge.Curve, source, start, end, tolerance * 0.1, pieces, 0))
                    return null;
                if (i + 1 < stops.Length)
                {
                    start = axis.ReadEnd(edge.Curve, t, SplineKnotSide.Right, end.Theta);
                    if (Math.Abs(start.U - end.U) > 1e-10 || Math.Abs(start.V - end.V) > 1e-10 * (1 + Math.Abs(end.V)))
                        return null;
                    start = start with { U = end.U, V = end.V, Theta = end.Theta };
                }
            }
            return pieces;
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    private static double[] ReadWoundStops(WoundAxis axis, SurfaceBoundaryEdge edge, ReadOnlySpan<double> knots)
    {
        var length = edge.Interval.Length;
        var total = 0d;
        var previousRate = axis.ReadEnd(edge.Curve, edge.Interval.Min, SplineKnotSide.Right, null).Rate;
        for (var i = 1; i <= 64; i++)
        {
            var t = edge.Interval.Evaluate(i / 64d);
            var rate = axis.ReadEnd(edge.Curve, t, i == 64 ? SplineKnotSide.Left : SplineKnotSide.Right, null).Rate;
            total += (.5 * Math.Abs(rate) + .5 * Math.Abs(previousRate)) * length / 64;
            previousRate = rate;
        }
        var count = (int)Math.Clamp(Math.Ceiling(total / (Math.PI / 8)), 16, MaximumWoundPieces / 4);
        var breaks = new SortedSet<double> { edge.Interval.Min, edge.Interval.Max };
        foreach (var knot in knots)
        {
            if (knot > edge.Interval.Min && knot < edge.Interval.Max)
                breaks.Add(knot);
        }
        for (var i = 1; i < count; i++)
        {
            var t = edge.Interval.Evaluate((double)i / count);
            // Preserve exact spline knots when a coarse sampling point nearly coincides with one.
            var slack = 1e-12 * length;
            if (breaks.GetViewBetween(t - slack, t + slack).Count == 0)
                breaks.Add(t);
        }
        return [.. breaks];
    }

    private static bool AppendWoundPieces(WoundAxis axis, ICurve3d curve, WoundSource source,
        WoundEnd start, WoundEnd end, double target, List<WoundPiece> result, int depth)
    {
        if (result.Count >= MaximumWoundPieces)
            return false;
        var (bound, quarter) = Math.Abs(end.Theta - start.Theta) <= Math.PI / 8
            ? BoundWoundLift(axis, source, start, end)
            : (double.PositiveInfinity, double.NaN);
        if (double.IsFinite(bound) && bound <= target)
        {
            result.Add(new(start, end));
            return true;
        }
        if (depth >= MaximumWoundSubdivisions)
            return false;

        var width = end.Parameter - start.Parameter;
        var angleGuess = .5 * (start.Theta + end.Theta) + width * (start.Rate - end.Rate) / 8;
        var middle = (start.Theta < quarter) != (end.Theta < quarter) &&
                     Math.Abs(start.Theta - quarter) > QuarterSlack && Math.Abs(end.Theta - quarter) > QuarterSlack
            ? FindQuarterCrossing(axis, curve, start, end, quarter)
            : axis.ReadEnd(curve, start.Parameter + width / 2, SplineKnotSide.Right, angleGuess);
        if (!(start.Parameter < middle.Parameter && middle.Parameter < end.Parameter))
            return false;
        return AppendWoundPieces(axis, curve, source, start, middle, target, result, depth + 1) &&
               AppendWoundPieces(axis, curve, source, middle, end, target, result, depth + 1);
    }

    private static WoundEnd FindQuarterCrossing(WoundAxis axis, ICurve3d curve, WoundEnd start, WoundEnd end, double quarter)
    {
        var a = start.Parameter;
        var b = end.Parameter;
        var startBelow = start.Theta < quarter;
        for (var i = 0; i < 60; i++)
        {
            var m = a + (b - a) / 2;
            if (m == a || m == b)
                break;
            if ((At(m).Theta < quarter) == startBelow)
                a = m;
            else
                b = m;
        }
        return At(a + (b - a) / 2);

        WoundEnd At(double t) => axis.ReadEnd(curve, t, SplineKnotSide.Right,
            start.Theta + (end.Theta - start.Theta) * ((t - start.Parameter) / (end.Parameter - start.Parameter)));
    }

    private static BSplineCurve2d? BuildWoundCurve(List<WoundPiece> pieces)
    {
        var first = pieces[0].Start;
        var last = pieces[^1].End;
        var knots = new List<double> { first.Parameter, first.Parameter, first.Parameter, first.Parameter };
        var points = new List<Point2d> { new(first.U, first.V) };
        for (var i = 0; i < pieces.Count; i++)
        {
            var (a, b) = pieces[i];
            var h = (b.Parameter - a.Parameter) / 3;
            points.Add(new(a.U + h * a.Du, a.V + h * a.Dv));
            points.Add(new(b.U - h * b.Du, b.V - h * b.Dv));
            if (i + 1 < pieces.Count)
            {
                knots.Add(b.Parameter);
                knots.Add(b.Parameter);
                var next = pieces[i + 1].Start;
                if (HasSlopeBreak(b, next))
                {
                    // A spatial kink retains the independent one-sided derivatives in UV.
                    knots.Add(b.Parameter);
                    points.Add(new(b.U, b.V));
                }
            }
        }
        points.Add(new(last.U, last.V));
        knots.AddRange([last.Parameter, last.Parameter, last.Parameter, last.Parameter]);
        if (points.Count > MaximumTrimControls || points.Any(p => !IsFinite(p)))
            return null;
        return new(3, points.ToArray(), knots.ToArray());
    }

    private static bool HasSlopeBreak(WoundEnd before, WoundEnd after) => before.Du != after.Du || before.Dv != after.Dv;

    private readonly record struct WoundPiece(WoundEnd Start, WoundEnd End);
    private readonly record struct WoundEnd(double Parameter, double Theta, double U, double V, double Du, double Dv, double Rate);

    private readonly record struct WoundAxis(Frame3d Frame, double Radius, double Slope)
    {
        public static WoundAxis FromLabel(IBrepFaceLabel label) => label switch
        {
            CylinderFaceLabel cylinder when cylinder.Radius > 0 && double.IsFinite(cylinder.Radius) => new(cylinder.Frame, cylinder.Radius, 0),
            ConeFaceLabel cone when cone.RadiusAtOrigin >= 0 && double.IsFinite(cone.RadiusAtOrigin) &&
                Math.Abs(cone.HalfAngleRadians) < Math.PI / 2 => new(cone.Frame, cone.RadiusAtOrigin, Math.Tan(cone.HalfAngleRadians)),
            _ => throw new ArgumentException("A wound trim requires a valid cylinder or cone label.", nameof(label)),
        };

        public WoundEnd ReadEnd(ICurve3d curve, double t, SplineKnotSide side, WoundEnd near)
        {
            var point = ReadEnd(curve, t, side, null);
            var guess = near.Theta + .5 * (t - near.Parameter) * (point.Rate + near.Rate);
            return Finish(point, guess);
        }

        public WoundEnd ReadEnd(ICurve3d curve, double t, SplineKnotSide side, double? near)
        {
            var jet = curve.EvaluateJet(t, side);
            var local = Frame.ToLocal(jet.Position);
            var derivative = Frame.ToLocal(jet.FirstDerivative);
            var length = double.Hypot(local.X, local.Y);
            if (!(length > 1e-9 && double.IsFinite(length)) || !derivative.IsFinite || !double.IsFinite(local.Z))
                throw new ArithmeticException("The edge meets the axis or has no finite first derivative.");
            var rate = (local.X / length * derivative.Y - local.Y / length * derivative.X) / length;
            if (!double.IsFinite(rate))
                throw new ArithmeticException("The angular rate is outside the finite range.");
            var angle = Math.Atan2(local.Y, local.X);
            if (Radius + Slope * local.Z < 0)
                angle = Math.IEEERemainder(angle + Math.PI, Math.Tau);
            return Finish(new(t, angle, 0, local.Z, 0, derivative.Z, rate), near);
        }

        private static WoundEnd Finish(WoundEnd point, double? near)
        {
            var theta = near is { } guess ? point.Theta + WholePeriodOffset(guess - point.Theta, Math.Tau) : point.Theta;
            if (!double.IsFinite(theta))
                throw new ArithmeticException("The unwrapped angle exceeds the finite range.");
            var q = Math.Floor(theta / ConicSplineForm.QuarterTurn);
            var local = Math.Clamp(theta - q * ConicSplineForm.QuarterTurn, 0, ConicSplineForm.QuarterTurn);
            var tan = Math.Tan(local / 2 - Math.PI / 8);
            var speed = (1 + tan * tan) / (4 * QuarterTangent);
            return point with { Theta = theta, U = ConicSplineForm.ParameterAtAngle(theta), Du = speed * point.Rate };
        }
    }
}
