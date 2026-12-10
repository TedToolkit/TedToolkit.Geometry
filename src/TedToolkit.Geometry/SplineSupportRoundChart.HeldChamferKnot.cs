// Adapts sided spline contact certificates in SolidCore's fillet_section/section.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using KnotSide = TedToolkit.Geometry.ExactRoundBuilder.SupportKnotSide;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class SplineSupportRoundChart
{
    private sealed record HeldChord(BlendStationProof Proof, Interval[] Tube, Interval[] Root,
        BlendStationProof.VerifiedInverse Inverse, HomogeneousTaylorControl[] Jets);

    private bool TryPatchAtHeldChamferKnot(Interval s0, Interval s1, KnotSide knot, BlendStationProof.Motion motion,
        BlendSupportPatch cap, ReadOnlySpan<Interval> guess, ReadOnlySpan<Interval> seeds, ReadOnlySpan<Interval> wholeTube,
        double budget, out RoundSpanCertificate patch)
    {
        patch = default;
        if (!TryReadHeldChamferKnot(s0, s1, knot, motion, cap, guess, seeds, wholeTube,
                out var bank, out var held, out _, out _, out var debit))
            return false;
        var fitBudget = ((Interval)budget).TightSubtract(debit).Low;
        if (!(fitBudget > 0))
            return false;
        Span<HomogeneousTaylorControl> start = stackalloc HomogeneousTaylorControl[2];
        Span<HomogeneousTaylorControl> end = stackalloc HomogeneousTaylorControl[2];
        if (!TryEndPoint(held.Proof, s0, held.Tube, start, bank) ||
            !TryEndPoint(held.Proof, s1, held.Tube, end, bank))
            return false;

        // The primary chord follows one fixed polynomial support cell. A
        // higher-order remainder is valid on that continuation even when
        // the evaluator uses a different bank inside the charged collar.
        Span<HomogeneousTaylorControl> smooth = stackalloc HomogeneousTaylorControl[2];
        var width = s1 - s0;
        if (!(held.Proof.TryReadChordSection(motion, held.Root, held.Inverse, 4, smooth) &&
                HermiteRoundPatch.TryCreate(start, end, smooth, width, fitBudget, out var controls, out var error) ||
            held.Proof.TryReadChordSection(motion, held.Root, held.Inverse, 2, smooth) &&
                HermiteRoundPatch.TryCreate(start, end, smooth, width, fitBudget, out controls, out error, continuity: 1) ||
            HermiteRoundPatch.TryCreate(start, end, held.Jets, width, fitBudget, out controls, out error, continuity: 0)))
            return false;
        patch = new(new(controls, ((Interval)error).TightAdd(debit).High));
        return true;
    }

    private bool TryReadHeldChamferPartials(Interval station, Interval section, BlendStationProof.Motion motion,
        BlendSupportPatch cap, ReadOnlySpan<Interval> guess, ReadOnlySpan<Interval> seeds, ReadOnlySpan<Interval> attemptedTube,
        out BlendPartialBounds partials)
    {
        partials = default;
        if (definition is not ChamferSurface3d)
            return false;
        Span<Interval> common = stackalloc Interval[4];
        for (var i = 0; i < common.Length; i++)
            common[i] = guess[i].Hull(seeds[i]).Hull(attemptedTube[i]);
        Span<KnotSide?> lines = stackalloc KnotSide?[4];
        if (!TryReadDefinitionLines(lowKnots, common, lines, out var crossed) || crossed != 1 || lines[2] is not { } knot ||
            !TryReadHeldChamferKnot(station.Low, station.High, knot, motion, cap, guess, seeds, attemptedTube,
                out _, out var held, out var alternate, out var neighboringEnd, out _) ||
            !BlendDefinitionCertificate.TryProject(held.Jets, section, 1, out var main) ||
            !BlendDefinitionCertificate.TryProject(alternate.Jets, section, 1, out var shared) ||
            !BlendDefinitionCertificate.TryProject(neighboringEnd.Jets, section, 1, out var endpoint))
            return false;
        partials = main.Hull(shared).Hull(endpoint);
        return true;
    }

    private bool TryReadHeldChamferKnot(Interval s0, Interval s1, KnotSide knot, BlendStationProof.Motion motion,
        BlendSupportPatch cap, ReadOnlySpan<Interval> guess, ReadOnlySpan<Interval> seeds, ReadOnlySpan<Interval> wholeTube,
        out KnotSide bank, [NotNullWhen(true)] out HeldChord? held, [NotNullWhen(true)] out HeldChord? alternate,
        [NotNullWhen(true)] out HeldChord? neighboringEnd, out double debit)
    {
        held = alternate = neighboringEnd = null;
        bank = default;
        debit = 0;
        if (definition is not ChamferSurface3d || definition.First.Surface is not PlanarSurface3d plane ||
            definition.Second.Surface is not BSplineSurface wall || definition.Second.ContinuedSides != default ||
            definition.Leader is not BSplineCurve guide || knot is not { OnFirst: false, AlongU: true } ||
            wall.DegreeV != 1 || wall.ControlPointCountV != 2 || !guide.Weights.IsEmpty || !wall.Weights.IsEmpty ||
            s0.Low != s0.High || s1.Low != s1.High || !(s0.Low < s1.Low))
            return false;
        var atRight = s1.Low == leader.Domain.Max && s1.Low < definition.Domain.Max.X;
        var atLeft = s0.Low == leader.Domain.Min && s0.Low > definition.Domain.Min.X;
        if (!atRight && !atLeft)
            return false;
        // A single held wall knot may own one end of the station range.
        var endpoint = atRight ? s1.Low : s0.Low;
        var mainSide = atRight ? SplineKnotSide.Left : SplineKnotSide.Right;
        var otherSide = atRight ? SplineKnotSide.Right : SplineKnotSide.Left;
        bank = knot with { Side = mainSide };
        var otherBank = knot with { Side = otherSide };

        Span<Interval> exact = stackalloc Interval[4];
        Span<Interval> exactOther = stackalloc Interval[4];
        if (!TryReadHeldRoot(guide, wall, plane, endpoint, bank, exact) ||
            !TryReadHeldRoot(guide, wall, plane, endpoint, otherBank, exactOther) ||
            BlendSupportPatch.Create(wall, new(guess[2].Low, guess[3].Low), origin, 2, bank, continueAcrossKnot: true) is not { } mainWall ||
            BlendSupportPatch.Create(wall, new(knot.Knot, guess[3].Low), origin, 2, otherBank, continueAcrossKnot: true) is not { } otherWall)
            return false;
        var leftSpan = SplineBasis.FindSpan(wall.KnotsU, wall.DegreeU, knot.Knot, SplineKnotSide.Left);
        var rightSpan = SplineBasis.FindSpan(wall.KnotsU, wall.DegreeU, knot.Knot, SplineKnotSide.Right);
        var minU = wall.KnotsU[leftSpan];
        var maxU = wall.KnotsU[rightSpan + 1];
        var allowed = new Interval(((Interval)minU + 2e-9 * (1 + (Interval)Math.Abs(minU))).High,
            ((Interval)maxU - 2e-9 * (1 + (Interval)Math.Abs(maxU))).Low);
        var leftOrRight = CreateProof(cap, mainWall);
        var opposite = CreateProof(cap, otherWall);
        if ((!TryReadHeldChord(leftOrRight, motion, guess, seeds, out held, wholeTube) &&
                !TryReadHeldChord(leftOrRight, motion, guess, seeds, out held)) ||
            held.Tube[2].Low <= allowed.Low || held.Tube[2].High >= allowed.High ||
            !leftOrRight.TryReadStationRate(motion, held.Root, held.Inverse, 2, out var rate) || !(rate.Low > 0) ||
            !ContainsIntervals(held.Tube, exact, strict: true) ||
            !TryReadMotion(endpoint, endpoint, out var terminalMotion) ||
            !TryGuess(endpoint, out var uvA, out var uvB, bank))
            return false;

        // Include the stored endpoint seeds for both sided evaluations.
        ReadOnlySpan<Interval> point = [uvA.X, uvA.Y, uvB.X, uvB.Y];
        Span<Interval> endpointSeeds = stackalloc Interval[4];
        if (!TryReadSeedBounds(firstSeed, endpoint, endpointSeeds[..2]) ||
            !TryReadSeedBounds(secondSeed, endpoint, endpointSeeds[2..]) ||
            !TryReadHeldChord(leftOrRight, terminalMotion, point, endpointSeeds, out var primaryEnd) ||
            !ContainsIntervals(held.Tube, primaryEnd.Root, strict: true) ||
            !ContainsIntervals(primaryEnd.Tube, exact, strict: true))
            return false;
        // The exact intersection is the unique root of the continuing bank.
        // With dU/ds strictly positive, its open span is owned by that bank.
        if (!TryReadSnapCollars(secondSeed, s0.Low, s1.Low, atRight, knot.Knot, out var outer, out var inner) ||
            !TryProveHeldPrefix(leftOrRight, bank, held.Tube, allowed, atRight ? s0.Low : inner, atRight ? inner : s1.Low))
            return false;

        var collarStart = atRight ? outer : endpoint;
        var collarEnd = atRight ? endpoint : outer;
        Span<Interval> collarSeeds = stackalloc Interval[4];
        if (!TryReadMotion(collarStart, collarEnd, out var collarMotion) ||
            !TryReadSeedBounds(firstSeed, new(collarStart, collarEnd), collarSeeds[..2]) ||
            !TryReadSeedBounds(secondSeed, new(collarStart, collarEnd), collarSeeds[2..]) ||
            !TryReadHeldChord(leftOrRight, collarMotion, point, collarSeeds, out var local) ||
            !TryReadHeldChord(opposite, collarMotion, point, collarSeeds, out var trial) ||
            !ContainsIntervals(held.Tube, local.Root, strict: true))
            return false;
        Span<Interval> common = stackalloc Interval[4];
        for (var i = 0; i < common.Length; i++)
            common[i] = local.Tube[i].Hull(trial.Tube[i]);
        if (common[2].Low <= allowed.Low || common[2].High >= allowed.High ||
            !TryReadHeldChord(leftOrRight, collarMotion, point, collarSeeds, out local, common) ||
            !TryReadHeldChord(opposite, collarMotion, point, collarSeeds, out alternate, common) ||
            !ContainsIntervals(held.Tube, local.Root, strict: true) ||
            !TryReadHeldChord(opposite, terminalMotion, point, endpointSeeds, out var alternateEnd) ||
            !ContainsIntervals(common, alternateEnd.Root, strict: true))
            return false;

        // At the shared station the outgoing evaluator uses the neighbor's
        // leader tangent. Its offset generator is proved separately.
        var neighbor = CurveTaylorSpan.Read(guide, new(endpoint, endpoint), origin, 0, includeEndpointSpans: true)
            .FirstOrDefault(span => atRight ? span.Domain.Min == endpoint : span.Domain.Max == endpoint);
        if (neighbor is null || !TryReadMotionFrom(neighbor, endpoint, endpoint, out var neighborMotion) ||
            !ExactRoundBuilder.TryFindCertificateContacts(definition, endpoint, otherSide, out var outgoingA,
                out var outgoingB, otherBank))
            return false;
        ReadOnlySpan<Interval> outgoingPoint = [outgoingA.X, outgoingA.Y, outgoingB.X, outgoingB.Y];
        if (!TryReadHeldChord(opposite, neighborMotion, outgoingPoint, endpointSeeds, out neighboringEnd) ||
            !ContainsIntervals(neighboringEnd.Tube, exactOther, strict: true))
            return false;

        // Both linear section feet bound the entire section. The alternate
        // polynomial is needed only in the finite seed-snap collar.
        var width = ((Interval)collarEnd).TightSubtract(collarStart);
        for (var i = 0; i < local.Jets.Length; i++)
        {
            var endpointGap = Gap(primaryEnd.Jets[i], alternateEnd.Jets[i], 0);
            var slopeGap = Gap(local.Jets[i], alternate.Jets[i], 1);
            var collarGap = ((Interval)endpointGap).TightAdd(width.TightMultiply(slopeGap)).High;
            debit = Math.Max(debit, Math.Max(collarGap, Gap(primaryEnd.Jets[i], neighboringEnd.Jets[i], 0)));
        }
        return double.IsFinite(debit);

        static double Gap(HomogeneousTaylorControl a, HomogeneousTaylorControl b, int order)
        {
            var delta = a.Point.Read(order) - b.Point.Read(order);
            return new RoundedVector3d(delta.X, delta.Y, delta.Z).ScaledLength().High;
        }
    }

    private bool TryProveHeldPrefix(BlendStationProof proof, KnotSide bank, ReadOnlySpan<Interval> fullTube,
        Interval allowed, double lower, double upper)
    {
        // These are local Newton checks, independent of the fit subdivision
        // budget. Spend the work near the snap band and refuse if unresolved.
        Span<ParameterInterval> pending = stackalloc ParameterInterval[32];
        pending[0] = new(lower, upper);
        var count = 1;
        var remaining = 256;
        Span<Interval> seeds = stackalloc Interval[4];
        Span<Interval> tube = stackalloc Interval[4];
        Span<Interval> root = stackalloc Interval[4];
        Span<Interval> guess = stackalloc Interval[4];
        while (count > 0 && remaining-- > 0)
        {
            var item = pending[--count];
            var station = new Interval(item.Min, item.Max);
            if (TryReadMotion(item.Min, item.Max, out var motion) && TryGuess(station, out var a, out var b, bank) &&
                TryReadSeedBounds(firstSeed, station, seeds[..2]) && TryReadSeedBounds(secondSeed, station, seeds[2..]))
            {
                (guess[0], guess[1], guess[2], guess[3]) = (a.X, a.Y, b.X, b.Y);
                if (proof.TryEnclose(motion, guess, seeds, tube, root, out _) &&
                    ContainsIntervals(fullTube, root, strict: true) &&
                    allowed.Low < tube[2].Low && tube[2].High < allowed.High &&
                    (bank.Side == SplineKnotSide.Left ? tube[2].High < bank.Knot : tube[2].Low > bank.Knot))
                    continue;
            }

            var midpoint = item.Midpoint;
            if (!(item.Min < midpoint && midpoint < item.Max) || count + 2 > pending.Length)
                return false;
            pending[count++] = new(midpoint, item.Max);
            pending[count++] = new(item.Min, midpoint);
        }
        return count == 0;
    }

    private static bool TryReadSnapCollars(CurveTaylorSpan[] seed, double lower, double upper, bool atRight, double knot,
        out double outer, out double inner)
    {
        outer = inner = double.NaN;
        var wide = ((Interval)2e-9 * (1 + (Interval)Math.Abs(knot))).High;
        var narrow = ((Interval)5e-10 * (1 + (Interval)Math.Abs(knot))).Low;
        Span<Interval> uv = stackalloc Interval[2];
        if (!FindBoundary(seed, lower, upper, atRight, (Interval)knot, wide, outside: true, out outer) ||
            !FindBoundary(seed, lower, upper, atRight, (Interval)knot, narrow, outside: false, out inner) ||
            !(atRight ? outer < inner : inner < outer) ||
            !TryReadSeedBounds(seed, atRight ? new(lower, outer) : new(outer, upper), uv) ||
            !(atRight ? uv[0].High < ((Interval)knot - wide).Low : uv[0].Low > ((Interval)knot + wide).High))
            return false;

        var snapped = atRight ? new ParameterInterval(inner, upper) : new ParameterInterval(lower, inner);
        if (!TryReadSeedBounds(seed, new(snapped.Min, snapped.Max), uv) || !Near(uv[0], knot, narrow))
            return false;
        foreach (var span in seed)
        {
            var from = Math.Max(snapped.Min, span.Domain.Min);
            var to = Math.Min(snapped.Max, span.Domain.Max);
            if (from <= to && (!span.TryReadFirstJet(from, to, out _, out var velocity) || !(velocity.X.Low > 0)))
                return false;
        }
        return true;

        static bool FindBoundary(CurveTaylorSpan[] spans, double lo, double hi, bool atRight, Interval knot, double room,
            bool outside, out double result)
        {
            result = double.NaN;
            Span<Interval> box = stackalloc Interval[2];
            for (var i = 0; i < 24; i++)
            {
                var mid = new ParameterInterval(lo, hi).Midpoint;
                if (!(lo < mid && mid < hi) || !TryReadSeedBounds(spans, mid, box))
                    break;
                var accepts = outside
                    ? (atRight ? box[0].High < (knot - room).Low : box[0].Low > (knot + room).High)
                    : Near(box[0], knot.Low, room);
                if (accepts)
                    result = mid;
                if (accepts == (outside == atRight))
                    lo = mid;
                else
                    hi = mid;
            }
            return double.IsFinite(result);
        }

        static bool Near(Interval value, double knot, double room) => (value - knot).Magnitude < room;
    }

    private static bool TryReadHeldChord(BlendStationProof proof, BlendStationProof.Motion motion, ReadOnlySpan<Interval> guess,
        ReadOnlySpan<Interval> seeds, [NotNullWhen(true)] out HeldChord? result, ReadOnlySpan<Interval> common = default)
    {
        result = null;
        var tube = new Interval[4];
        var root = new Interval[4];
        var rows = new HomogeneousTaylorControl[2];
        if (!proof.TryEnclose(motion, guess, seeds, tube, root, out var inverse, common) ||
            !proof.TryReadChordSection(motion, root, inverse, 1, rows))
            return false;
        result = new(proof, tube, root, inverse, rows);
        return true;
    }

    private static bool ContainsIntervals(ReadOnlySpan<Interval> outer, ReadOnlySpan<Interval> inner, bool strict)
    {
        for (var i = 0; i < outer.Length; i++)
        {
            if (strict ? !(outer[i].Low < inner[i].Low && inner[i].High < outer[i].High)
                : !(outer[i].Low <= inner[i].Low && inner[i].High <= outer[i].High))
                return false;
        }
        return true;
    }

    private bool TryReadHeldRoot(BSplineCurve guide, BSplineSurface wall, PlanarSurface3d cap, double endpoint,
        KnotSide bank, Span<Interval> root)
    {
        var guideSpan = SplineBasis.FindSpan(guide.Knots, guide.Degree, endpoint, bank.Side);
        var wallSpan = SplineBasis.FindSpan(wall.KnotsU, wall.DegreeU, bank.Knot, bank.Side);
        var left = bank.Side == SplineKnotSide.Left;
        if (guide.Degree != wall.DegreeU || guide.Degree < 1 ||
            !FullBezier(guide.Knots, guide.Degree, guideSpan, endpoint, left) ||
            !FullBezier(wall.KnotsU, wall.DegreeU, wallSpan, bank.Knot, left) ||
            !OwnsSnapNeighbors(wall.KnotsU, wall.DegreeU, wallSpan, bank.Knot, left))
            return false;
        var guideEnd = left ? guideSpan : guideSpan - guide.Degree;
        var wallEnd = left ? wallSpan : wallSpan - wall.DegreeU;
        var adjacent = left ? -1 : 1;
        var top = wall.ControlPoints[2 * wallEnd + 1];
        var basePoint = wall.ControlPoints[2 * wallEnd];
        var neighbor = guide.ControlPoints[guideEnd + adjacent];
        if (guide.ControlPoints[guideEnd] != top || neighbor.Z != top.Z ||
            wall.ControlPoints[2 * (wallEnd + adjacent) + 1] != neighbor ||
            top.X != basePoint.X || top.Y != basePoint.Y || !(top.Z > basePoint.Z))
            return false;
        var (rise, residual) = FloatingPointExpansion.AddWithResidual(top.Z, -basePoint.Z);
        if (residual != 0)
            return false;
        for (var i = wallSpan - wall.DegreeU; i <= wallSpan; i++)
        {
            var lower = wall.ControlPoints[2 * i];
            var upper = wall.ControlPoints[2 * i + 1];
            if (lower.X != upper.X || lower.Y != upper.Y ||
                FloatingPointExpansion.AddWithResidual(upper.Z, -lower.Z) != (rise, 0d))
                return false;
        }

        // The raw guide tangent is horizontal, and the corresponding wall
        // normal and vertical ruling are orthogonal to it. Their offset
        // generator is therefore wholly in the exact guide station plane.
        var capU = new RoundedVector3d(cap.AxisU);
        var capV = new RoundedVector3d(cap.AxisV);
        var capCross = capU.Cross(capV);
        var capLength = capCross.ScaledLength();
        var wallAxis = new RoundedVector3d(default, default, rise);
        var along = left ? new RoundedVector3d(top) - new RoundedVector3d(neighbor)
            : new RoundedVector3d(neighbor) - new RoundedVector3d(top);
        var wallCross = along.Cross(wallAxis);
        var wallLength = wallCross.ScaledLength();
        if (!(capLength.Low > 0 && wallLength.Low > 0) || !capCross.IsFinite || !wallCross.IsFinite)
            return false;
        var capNormal = capCross / capLength;
        var wallNormal = wallCross / wallLength;
        var line = new RoundedVector3d(basePoint) + wallNormal * definition.Second.SignedOffset;
        var plane = new RoundedVector3d(cap.Origin) + capNormal * definition.First.SignedOffset;
        var denominator = capNormal.Dot(wallAxis);
        if (denominator.Low <= 0 && denominator.High >= 0)
            return false;
        var height = capNormal.Dot(plane - line) / denominator;
        if (!(height.Low > 0 && height.High < 1))
            return false;
        var displacement = line + wallAxis * height - plane;
        var normalSquared = capCross.Dot(capCross);
        root[0] = displacement.Cross(capV).Dot(capCross) / normalSquared;
        root[1] = capU.Cross(displacement).Dot(capCross) / normalSquared;
        root[2] = bank.Knot;
        var v0 = (Interval)wall.KnotsV[wall.DegreeV];
        var v1 = (Interval)wall.KnotsV[wall.KnotsV.Length - wall.DegreeV - 1];
        root[3] = v0.TightAdd(height.TightMultiply(v1.TightSubtract(v0)));
        return root[0].IsFinite && root[1].IsFinite;

        static bool FullBezier(ReadOnlySpan<double> knots, int degree, int span, double endpoint, bool left)
        {
            if (knots[span + (left ? 1 : 0)] != endpoint)
                return false;
            for (var i = 1; i < degree; i++)
                if (knots[span - i] != knots[span] || knots[span + 1 + i] != knots[span + 1])
                    return false;
            return knots[span] < knots[span + 1];
        }

        static bool OwnsSnapNeighbors(ReadOnlySpan<double> knots, int degree, int span, double knot, bool left)
        {
            var far = knots[span + (left ? 0 : 1)];
            var room = ((Interval)4e-9 * (1 + (Interval)Math.Abs(knot))).High;
            return knot > knots[degree] && knot < knots[knots.Length - degree - 1] &&
                ((Interval)far - knot).Magnitude > room;
        }
    }
}