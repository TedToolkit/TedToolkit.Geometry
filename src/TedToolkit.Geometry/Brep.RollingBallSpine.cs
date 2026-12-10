// Follows the shared-edge support selection and spine continuation of SolidCore's blend/fillet_solver and fillet_executive. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Traces the constant-radius rolling-ball centerline and its contact rails along a sharp manifold edge.</summary>
    /// <param name="edge">An edge with two distinct incident support faces.</param>
    /// <param name="radius">The positive radius in model units.</param>
    /// <param name="spine">The traced geometry when the contact branch can be followed across the edge interval.</param>
    /// <param name="tolerance">The positive model-space tolerance for the station equations and closure.</param>
    /// <returns>False if the incident support pair is ambiguous or the continuation loses its regular contact branch.</returns>
    /// <remarks>The face winding selects the convex or concave offset. Contacts use the support charts and can lie
    /// beyond the current face trims. Recognized surfaces of revolution extend in their authored spline coordinates.
    /// This operation leaves the source B-rep topology intact.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, radius, or tolerance is outside its valid range.</exception>
    public bool TryTraceRollingBallSpine(BrepEdgeId edge, double radius,
        [NotNullWhen(true)] out RollingBallSpine3d? spine, double tolerance = 1e-9)
    {
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        return TryTraceEdgeOffsetSpine(edge, radius, radius, out spine, tolerance);
    }

    internal bool TryTraceEdgeOffsetSpine(BrepEdgeId edge, double firstDistance, double secondDistance,
        [NotNullWhen(true)] out RollingBallSpine3d? spine, double tolerance)
    {
        spine = null;
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        return TryReadRollingBallGuide(edge, firstDistance, secondDistance, out var guide) &&
            TryTraceEdgeOffsetSpine(guide, out spine, tolerance);
    }

    private readonly record struct RollingBallGuide(BrepBlendEdgeOffsets Offsets, BrepEdge Edge, Point2d FirstSeed,
        Point2d SecondSeed, double DihedralSine);

    private bool TryReadRollingBallGuide(BrepEdgeId edge, double firstDistance, double secondDistance,
        out RollingBallGuide result)
    {
        result = default;
        var radial = GetRadialEdgeUses(edge);
        if (radial.Length != 2 || radial[0].Face == radial[1].Face)
            return false;
        var guide = GetEdge(edge);
        if (!(guide.Interval.Length > 0 && double.IsFinite(guide.Interval.Length)))
            return false;
        var firstFace = GetFace(radial[0].Face);
        var secondFace = GetFace(radial[1].Face);
        if (firstFace.ProceduralBlend is not null || secondFace.ProceduralBlend is not null ||
            !TryReadRadialFaceSides(radial[0].Face, radial[1].Face, out var firstSide, out var secondSide))
            return false;
        var first = GetLoop(firstFace.Loops[radial[0].LoopIndex]).GetTrim(radial[0].TrimIndex);
        var second = GetLoop(secondFace.Loops[radial[1].LoopIndex]).GetTrim(radial[1].TrimIndex);
        try
        {
            var mid = guide.Curve.EvaluateJet(guide.Interval.Evaluate(.5), SplineKnotSide.Right);
            if (!mid.FirstDerivative.TryNormalizeDirection(out var tangent) ||
                !TryGetRadialFrame(firstSide, new(edge, first.IsReversed, first.ParameterCurve), .5, tangent,
                    out var firstNormal, out var firstInward) ||
                !TryGetRadialFrame(secondSide, new(edge, second.IsReversed, second.ParameterCurve), .5, tangent,
                    out var secondNormal, out var secondInward))
                return false;
            var firstCrossing = firstInward.Dot(secondNormal);
            var secondCrossing = secondInward.Dot(firstNormal);
            if (Math.Abs(firstCrossing) <= 1e-8 || Math.Abs(secondCrossing) <= 1e-8 ||
                Math.Sign(firstCrossing) != Math.Sign(secondCrossing))
                return false;

            var offsetA = Math.CopySign(firstDistance, firstSide.IsReversed ? -firstCrossing : firstCrossing);
            var offsetB = Math.CopySign(secondDistance, secondSide.IsReversed ? -secondCrossing : secondCrossing);
            result = new(new(edge, firstSide.Face, offsetA, secondSide.Face, offsetB), guide,
                EvaluateUv(first.ParameterCurve, 0), EvaluateUv(second.ParameterCurve, 0),
                Math.Min(Math.Abs(firstCrossing), Math.Abs(secondCrossing)));
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private bool TryTraceEdgeOffsetSpine(RollingBallGuide guide, [NotNullWhen(true)] out RollingBallSpine3d? spine,
        double tolerance, OpenRimStationClock? openRim = null, CancellationToken cancellationToken = default)
    {
        spine = null;
        try
        {
            var offsets = guide.Offsets;
            var first = ReadSpineSupport(GetFace(offsets.FirstFace), offsets.FirstOffset, guide.FirstSeed);
            var second = ReadSpineSupport(GetFace(offsets.SecondFace), offsets.SecondOffset, guide.SecondSeed);
            return TryContinueSpine(offsets.Edge, guide.Edge, offsets.FirstFace, offsets.SecondFace, first, second,
                guide.DihedralSine, tolerance, out spine, openRim, cancellationToken);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static RoundStationSupport ReadSpineSupport(BrepFace face, double offset, Point2d seed)
    {
        if (face.Plane is { } plane)
            return new(new(plane, offset), seed);
        var form = face.NurbsForm;
        if (AnalyticRevolutionExtension.Recognize(form) is { } analytic)
            return new(new(form, offset), seed) { AnalyticExtension = OffsetBasisExtension.Create(form, null, analytic) };
        return new(new(face.Surface, offset), seed);
    }

    internal bool TryReadRadialFaceSides(BrepFaceId first, BrepFaceId second, out BrepFaceUse a, out BrepFaceUse b,
        bool requireMaterial = false)
    {
        a = new(first, GetFace(first).FirstSideIsReversed);
        b = new(second, GetFace(second).FirstSideIsReversed);
        var found = false;
        var hasMaterialUse = false;
        foreach (var region in _regions)
        {
            if (region.IsVoid)
                continue;
            foreach (var shell in region.Shells)
            {
                BrepFaceUse? firstUse = null;
                BrepFaceUse? secondUse = null;
                foreach (var side in GetShell(shell).Faces)
                {
                    if (side.Face == first)
                    {
                        if (firstUse is { } existing && existing != side)
                            return false;
                        firstUse = side;
                    }
                    if (side.Face == second)
                    {
                        if (secondUse is { } existing && existing != side)
                            return false;
                        secondUse = side;
                    }
                }
                hasMaterialUse |= firstUse.HasValue || secondUse.HasValue;
                if (firstUse is not { } left || secondUse is not { } right)
                    continue;
                if (found && (left != a || right != b))
                    return false;
                (a, b, found) = (left, right, true);
            }
        }
        return found || (!requireMaterial && !hasMaterialUse);
    }

    private static bool TryContinueSpine(BrepEdgeId edge, BrepEdge guide, BrepFaceId firstFace, BrepFaceId secondFace,
        RoundStationSupport first, RoundStationSupport second, double dihedralSine,
        double tolerance, [NotNullWhen(true)] out RollingBallSpine3d? spine,
        OpenRimStationClock? openRim, CancellationToken cancellationToken)
    {
        const int initialSpans = 16;
        const int maximumRefinements = 8;
        spine = null;
        var start = guide.Interval.Min;
        var end = guide.Interval.Max;
        var initialGuide = guide.Curve.EvaluateJet(start, SplineKnotSide.Right);
        var lastGuide = guide.Curve.EvaluateJet(end, SplineKnotSide.Left);
        if (!Solve(start, initialGuide, first.Seed, second.Seed, 0, out var initial) ||
            initial.Sample.Center.OffsetFrom(initialGuide.Position).Length > tolerance)
            return false;

        // Grow both offsets at the shared edge before taking a step along the spine.
        var reach = Math.Max(Math.Abs(first.Support.SignedOffset), Math.Abs(second.Support.SignedOffset));
        if (!GrowOffsets(0, 1, 0, ref initial))
            return false;
        var anchors = new List<SpineAnchor> { initial };
        var breaks = new SortedSet<double>();
        for (var i = 1; i < initialSpans; i++)
            breaks.Add(guide.Interval.Evaluate((double)i / initialSpans));
        ReadOnlySpan<double> knots = guide.Curve switch
        {
            BSplineCurve spline => spline.Knots,
            HomogeneousBSplineCurve spline => spline.Knots,
            _ => [],
        };
        foreach (var knot in knots)
            if (knot > start && knot < end)
                breaks.Add(knot);
        breaks.Remove(start);
        breaks.Add(end);
        foreach (var right in breaks)
            if (!AppendSpan(right, 0))
                return false;

        var isClosed = openRim is null && ((guide.StartVertex.HasValue && guide.StartVertex == guide.EndVertex) ||
            lastGuide.Position.OffsetFrom(initialGuide.Position).Length <= tolerance);
        var a = anchors[0].Sample;
        var b = anchors[^1].Sample;
        if (isClosed && (a.Center.OffsetFrom(b.Center).Length > tolerance ||
            a.FirstContact.OffsetFrom(b.FirstContact).Length > tolerance ||
            a.SecondContact.OffsetFrom(b.SecondContact).Length > tolerance ||
            !a.Derivative.TryNormalizeDirection(out var firstDirection) ||
            !b.Derivative.TryNormalizeDirection(out var lastDirection) || firstDirection.Dot(lastDirection) < 1 - 1e-8))
            return false;
        spine = new(edge, guide, firstFace, secondFace, first, second, anchors.ToArray(), tolerance, isClosed, openRim);
        return true;

        bool Solve(double parameter, CurveDerivatives3d jet, Point2d u, Point2d v, double fraction, out SpineAnchor anchor)
        {
            anchor = default;
            Point3d center = default, cap = default, wall = default;
            if (openRim is { } clock)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!clock.TryRead(parameter, jet, fraction, out u, out v, out center, out cap, out wall))
                    return false;
            }
            if (!ExactRoundBuilder.TrySolveSpineStation(
                first with { Seed = u, Support = first.Support with { SignedOffset = first.Support.SignedOffset * fraction } },
                second with { Seed = v, Support = second.Support with { SignedOffset = second.Support.SignedOffset * fraction } }, jet, tolerance,
                includeAcceleration: false, out var sample, out var rateA, out var rateB, out _))
                return false;
            if (openRim is { } rim && !rim.Matches(sample, center, cap, wall, tolerance))
                return false;
            anchor = new(parameter, sample,
                KeepSpineSeedNear(first.AnalyticExtension, sample.FirstParameters, u),
                KeepSpineSeedNear(second.AnalyticExtension, sample.SecondParameters, v), rateA, rateB);
            return true;
        }

        bool GrowOffsets(double left, double right, int depth, ref SpineAnchor anchor)
        {
            var step = right - left;
            // Offset intersections in an acute wedge travel farther per unit change in offset.
            if (step <= .25 &&
                Solve(start, initialGuide, anchor.FirstSeed, anchor.SecondSeed, right, out var candidate) &&
                candidate.Sample.Center.OffsetFrom(anchor.Sample.Center).Length * dihedralSine <=
                    reach * (4 * step) + tolerance)
            {
                anchor = candidate;
                return true;
            }
            var middle = double.Lerp(left, right, .5);
            return depth < maximumRefinements &&
                GrowOffsets(left, middle, depth + 1, ref anchor) && GrowOffsets(middle, right, depth + 1, ref anchor);
        }

        bool AppendSpan(double right, int depth)
        {
            var left = anchors[^1];
            var middle = double.Lerp(left.Parameter, right, .5);
            if (middle > left.Parameter && middle < right &&
                Advance(left, middle, out var halfway) && Advance(halfway, right, out var next))
            {
                anchors.Add(halfway);
                anchors.Add(next);
                return true;
            }
            // Adjacent representable parameters have no interior station.
            if ((middle == left.Parameter || middle == right) && Advance(left, right, out var adjacent))
            {
                anchors.Add(adjacent);
                return true;
            }
            return depth < maximumRefinements && middle > left.Parameter && middle < right &&
                AppendSpan(middle, depth + 1) && AppendSpan(right, depth + 1);
        }

        bool Advance(SpineAnchor from, double to, out SpineAnchor next)
        {
            var step = to - from.Parameter;
            var jet = guide.Curve.EvaluateJet(to, to == end ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!Solve(to, jet, from.FirstSeed.Along(from.FirstRate, step), from.SecondSeed.Along(from.SecondRate, step), 1, out next))
                return false;
            var advance = next.Sample.Center.OffsetFrom(from.Sample.Center);
            var direction = from.Sample.Derivative;
            var nextDirection = next.Sample.Derivative;
            return direction.TryNormalizeDirection(out var a) && nextDirection.TryNormalizeDirection(out var b) &&
                a.Dot(b) >= .5 && advance.Dot(a) >= -tolerance && advance.Dot(b) >= -tolerance &&
                advance.Length <= 2 * step * Math.Max(direction.Length, nextDirection.Length) + tolerance;
        }
    }

    internal static Point2d KeepSpineSeedNear(OffsetBasisExtension? extension, Point2d contact, Point2d predicted)
    {
        if (extension is null)
            return contact;
        return new(Lift(contact.X, predicted.X, true), Lift(contact.Y, predicted.Y, false));

        double Lift(double value, double near, bool alongU)
        {
            // Adjacent anchors can straddle a wrapped seam. Interpolate their nearby copies.
            var interval = extension.WrapDomain(alongU);
            if (interval is null && extension.Analytic?.ContactLimit(extension.SourceDomain, alongU) is { Wrap: true } turn)
                interval = turn.Interval;
            return interval is { Length: > 0 } period
                ? value + Math.Round((near - value) / period.Length) * period.Length : value;
        }
    }
}
