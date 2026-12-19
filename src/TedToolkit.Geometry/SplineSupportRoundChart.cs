// Adapts the certified contact spans in SolidCore's blend/fillet_section/{certificate,recertify}.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using KnotSide = TedToolkit.Geometry.ExactRoundBuilder.SupportKnotSide;
using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

// Lower-continuity crossing stations follow the bracketed sided contact solve in section.rs.
internal sealed partial class SplineSupportRoundChart(ProceduralBlendDefinition3d definition, Point3d origin, CurveTaylorSpan leader,
    CurveTaylorSpan? law, ParameterInterval domain, CurveTaylorSpan[] firstSeed, CurveTaylorSpan[] secondSeed,
    HighOrderSectionBasis? basis, EqualAreaRoundWeight? equalArea, KnotSide? startSide, KnotSide? endSide,
    KnotSide[] positionKnots, KnotSide[] lowKnots, KnotSide[] secondOrderKnots) : RoundSpanChart
{
    internal override Point3d Origin => origin;
    internal override int Degree => 3;
    internal override int SectionDegree => definition switch
    {
        ChamferSurface3d => 1,
        HighOrderRoundSurface3d high => 3 * high.Order + 1,
        _ => 2,
    };
    // The first-order remainder at a tangent jump needs finer terminal spans.
    internal override int SubdivisionLimit => startSide is not null || endSide is not null ? 20 : base.SubdivisionLimit;
    internal override bool UsesOutgoingRow(double station) => station == domain.Min && startSide is { } side &&
        positionKnots.Contains(side with { Side = SplineKnotSide.Right });

    internal static (ParameterInterval Domain, RoundSpanChart Chart)[] ReadSpans(ProceduralBlendDefinition3d definition,
        ParameterInterval range)
    {
        if (!BlendSupportPatch.Supports(definition.First.Surface) || !BlendSupportPatch.Supports(definition.Second.Surface) ||
            definition.Leader is not (LineSegment3d or BSplineCurve or HomogeneousBSplineCurve))
            return [];
        Point3d origin;
        try
        {
            origin = definition.Leader.Evaluate(range.Min, SplineKnotSide.Right);
        }
        catch (ArithmeticException)
        {
            return [];
        }
        if (!origin.IsFinite)
            return [];
        HighOrderSectionBasis? basis = null;
        EqualAreaRoundWeight? equalArea = null;
        if (definition is HighOrderRoundSurface3d highOrder)
        {
            if (highOrder.Thumbweight is { } weight)
                basis = new(highOrder.Order, weight);
            else
                equalArea = new(highOrder.Order);
        }
        var radius = (definition as CircularRoundSurface3d)?.RadiusLaw;
        // The constant-radius section needs a continuous tangent. The envelope
        // also uses the derivative of that tangent, through the center velocity.
        var leaders = CurveTaylorSpan.Read(definition.Leader, range, origin, radius is not null ? 2 : 0);
        if (radius is null && !HasContinuousTangent(definition.Leader, leaders, range))
            return [];
        var first = CurveTaylorSpan.ReadSeeds(definition.FirstSeed, range);
        var second = CurveTaylorSpan.ReadSeeds(definition.SecondSeed, range);
        if (first.Length == 0 || second.Length == 0)
            return [];
        var consumed = SupportDerivativeOrder(definition, radius is not null);
        var minimum = MinimumSupportContinuity(definition, consumed);
        var firstKnots = BlendSupportPatch.ReadStationKnots(definition.First.Surface, minimum, consumed + 3);
        var secondKnots = BlendSupportPatch.ReadStationKnots(definition.Second.Surface, minimum, consumed + 3);
        var positionKnots = firstKnots.Where(knot => knot.Continuity < consumed)
            .Select(knot => new KnotSide(true, knot.AlongU, knot.Knot, SplineKnotSide.Right))
            .Concat(secondKnots.Where(knot => knot.Continuity < consumed)
                .Select(knot => new KnotSide(false, knot.AlongU, knot.Knot, SplineKnotSide.Right))).ToArray();
        KnotSide[] lowKnots = definition is CircularRoundSurface3d { RadiusLaw: null } or ChamferSurface3d
            ? BlendSupportPatch.ReadStationKnots(definition.First.Surface, 0, minimum)
                .Select(knot => new KnotSide(true, knot.AlongU, knot.Knot, SplineKnotSide.Right))
                .Concat(BlendSupportPatch.ReadStationKnots(definition.Second.Surface, 0, minimum)
                    .Select(knot => new KnotSide(false, knot.AlongU, knot.Knot, SplineKnotSide.Right))).ToArray()
            : [];
        KnotSide[] secondOrderKnots = definition is CircularRoundSurface3d { RadiusLaw: null }
            ? firstKnots.Where(knot => knot.Continuity == 2)
                .Select(knot => new KnotSide(true, knot.AlongU, knot.Knot, SplineKnotSide.Right))
                .Concat(secondKnots.Where(knot => knot.Continuity == 2)
                    .Select(knot => new KnotSide(false, knot.AlongU, knot.Knot, SplineKnotSide.Right))).ToArray()
            : [];
        var spans = new List<(ParameterInterval, RoundSpanChart)>();
        if (radius is null)
        {
            foreach (var guide in leaders)
                Append(guide, null, guide.Domain);
            return spans.ToArray();
        }
        var radii = CurveTaylorSpan.Read(radius, range, default, continuity: 1);
        var i = 0;
        var j = 0;
        while (i < leaders.Length && j < radii.Length)
        {
            var guide = leaders[i];
            var law = radii[j];
            var lower = Math.Max(guide.Domain.Min, law.Domain.Min);
            var upper = Math.Min(guide.Domain.Max, law.Domain.Max);
            if (upper > lower)
                Append(guide, law, new(lower, upper));
            if (guide.Domain.Max <= law.Domain.Max)
                i++;
            if (law.Domain.Max <= guide.Domain.Max)
                j++;
        }
        return spans.ToArray();

        void Append(CurveTaylorSpan guide, CurveTaylorSpan? law, ParameterInterval overlap)
        {
            var lower = Math.Max(range.Min, overlap.Min);
            var upper = Math.Min(range.Max, overlap.Max);
            if (!(upper > lower))
                return;
            var cuts = ReadCrossings(definition, new(lower, upper), firstKnots, secondKnots, consumed);
            KnotSide? afterLastCut = null;
            foreach (var cut in cuts)
            {
                AddSpan(lower, cut.Station, afterLastCut, cut.Incoming);
                lower = cut.Station;
                afterLastCut = cut.Outgoing;
            }
            AddSpan(lower, upper, afterLastCut, null);

            void AddSpan(double a, double b, KnotSide? incoming, KnotSide? outgoing)
            {
                var domain = new ParameterInterval(a, b);
                spans.Add((domain, new SplineSupportRoundChart(definition, origin, guide, law, domain, first, second, basis,
                    equalArea, incoming, outgoing, positionKnots, lowKnots, secondOrderKnots)));
            }
        }
    }

    internal static bool HasContinuousTangent(ICurve3d guide, ReadOnlySpan<CurveTaylorSpan> spans, ParameterInterval range)
    {
        try
        {
            for (var i = 1; i < spans.Length; i++)
            {
                var knot = spans[i].Domain.Min;
                if (knot <= range.Min || knot >= range.Max)
                    continue;
                // Trimmed conic pieces can have unequal parametric speeds at a knot.
                // Each span is certified with its own derivative and the same tangent direction.
                var left = guide.EvaluateJet(knot, SplineKnotSide.Left).FirstDerivative;
                var right = guide.EvaluateJet(knot, SplineKnotSide.Right).FirstDerivative;
                if (!left.TryNormalizeDirection(out var a) || !right.TryNormalizeDirection(out var b) ||
                    a.Dot(b) <= 0 || a.Cross(b).Length > 1e-10)
                    return false;
            }
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private readonly record struct Crossing(double Station, KnotSide? Incoming, KnotSide? Outgoing);

    private static Crossing[] ReadCrossings(ProceduralBlendDefinition3d definition, ParameterInterval interval,
        (bool AlongU, double Knot, int Continuity)[] first, (bool AlongU, double Knot, int Continuity)[] second, int consumed)
    {
        if (first.Length == 0 && second.Length == 0)
            return [];
        if (!ExactRoundBuilder.TryFindCertificateContacts(definition, interval.Min, SplineKnotSide.Right, out var leftA, out var leftB) ||
            !ExactRoundBuilder.TryFindCertificateContacts(definition, interval.Max, SplineKnotSide.Left, out var rightA, out var rightB))
            return [];
        var cuts = new SortedDictionary<double, Crossing>();
        Append(first, leftA, rightA, onFirst: true);
        Append(second, leftB, rightB, onFirst: false);
        return cuts.Values.ToArray();

        void Append((bool AlongU, double Knot, int Continuity)[] knots, Point2d a, Point2d b, bool onFirst)
        {
            foreach (var (alongU, knot, continuity) in knots)
            {
                var xa = Coordinate(a, alongU) - knot;
                var xb = Coordinate(b, alongU) - knot;
                var room = 1e-12 * (1 + Math.Abs(knot));
                if (!(xa < -room && xb > room || xa > room && xb < -room))
                    continue;
                var incoming = new KnotSide(onFirst, alongU, knot,
                    xa < 0 ? SplineKnotSide.Left : SplineKnotSide.Right);
                var outgoing = incoming with { Side = xa < 0 ? SplineKnotSide.Right : SplineKnotSide.Left };
                var low = interval.Min;
                var high = interval.Max;
                for (var i = 0; i < 60; i++)
                {
                    var station = low - xa * (high - low) / (xb - xa);
                    if (!(station > low && station < high))
                        station = low + (high - low) * .5;
                    if (!(station > low && station < high) || !ReadResidual(station, incoming, out var residual))
                        break;
                    if (Math.Abs(residual) <= room)
                    {
                        if (ReadResidual(station, outgoing, out var other) && Math.Abs(other) <= 2 * room)
                        {
                            if (continuity <= consumed)
                                cuts[station] = new(station, incoming, outgoing);
                            else
                                cuts.TryAdd(station, new(station, null, null));
                        }
                        break;
                    }
                    if ((residual < 0) == (xa < 0))
                        (low, xa) = (station, residual);
                    else
                        (high, xb) = (station, residual);
                }
            }
        }

        bool ReadResidual(double station, KnotSide pinned, out double residual)
        {
            var found = ExactRoundBuilder.TryFindCertificateContacts(definition, station, SplineKnotSide.Right, out var a, out var b, pinned);
            residual = Coordinate(pinned.OnFirst ? a : b, pinned.AlongU) - pinned.Knot;
            return found;
        }

        static double Coordinate(Point2d point, bool alongU) => alongU ? point.X : point.Y;
    }

    private static int SupportDerivativeOrder(ProceduralBlendDefinition3d definition, bool varyingRadius) =>
        definition is HighOrderRoundSurface3d high ? high.Order : varyingRadius ? 2 : 1;

    private static int MinimumSupportContinuity(ProceduralBlendDefinition3d definition, int consumed) =>
        definition is HighOrderRoundSurface3d ? 1 : consumed + 1;

    internal static bool TryGetEqualAreaThumbweight(HighOrderRoundSurface3d definition, ParameterInterval range, out Interval weight)
    {
        weight = new(double.PositiveInfinity, double.NegativeInfinity);
        var covered = range.Min;
        foreach (var (span, chart) in ReadSpans(definition, range))
        {
            if (span.Min != covered || chart is not SplineSupportRoundChart support ||
                !support.TryEncloseThumbweight(span.Min, span.Max, 0, out var local))
                return false;
            weight = weight.Hull(local);
            covered = span.Max;
        }
        return covered == range.Max && weight.IsFinite && weight.Low <= weight.High;
    }

    private bool TryEncloseThumbweight(double lower, double upper, int depth, out Interval weight)
    {
        if (TryReadThumbweight(lower, upper, out weight))
            return true;
        var middle = double.Lerp(lower, upper, .5);
        if (depth >= SubdivisionLimit || !(lower < middle && middle < upper) ||
            !TryEncloseThumbweight(lower, middle, depth + 1, out var first) ||
            !TryEncloseThumbweight(middle, upper, depth + 1, out var second))
            return false;
        weight = first.Hull(second);
        return true;
    }

    private bool TryReadThumbweight(double lower, double upper, out Interval weight)
    {
        weight = default;
        var range = new Interval(lower, upper);
        if (equalArea is null || !TryReadMotion(lower, upper, out var motion) || !TryGuess(range, out var uva, out var uvb) ||
            BlendSupportPatch.Create(definition.First.Surface, uva, origin, 1) is not { } first ||
            BlendSupportPatch.Create(definition.Second.Surface, uvb, origin, 1) is not { } second)
            return false;
        // The equal-area weight depends on the angle of the normals. A C¹ support
        // provides a continuous normal even when higher section jets jump at a knot.
        Span<Interval> seeds = stackalloc Interval[4];
        if (!TryReadSeedBounds(firstSeed, range, seeds[..2]) || !TryReadSeedBounds(secondSeed, range, seeds[2..]))
            return false;
        var proof = CreateProof(first, second);
        ReadOnlySpan<Interval> guess = [uva.X, uva.Y, uvb.X, uvb.Y];
        Span<Interval> tube = stackalloc Interval[4];
        Span<Interval> root = stackalloc Interval[4];
        return proof.TryEnclose(motion, guess, seeds, tube, root, out _) &&
            proof.TryReadEqualAreaWeight(motion, root, equalArea, out weight);
    }

    internal override bool TryPatch(Interval s0, Interval s1, double budget, out RoundSpanCertificate patch)
    {
        patch = default;
        var range = s0.Hull(s1);
        var consumed = SupportDerivativeOrder(definition, law is not null);
        var minimum = MinimumSupportContinuity(definition, consumed);
        if (!TryReadMotion(s0, s1, out var motion) || !TryGuess(range, out var uva, out var uvb) ||
            BlendSupportPatch.Create(definition.First.Surface, uva, origin, minimum) is not { } first ||
            BlendSupportPatch.Create(definition.Second.Surface, uvb, origin, minimum) is not { } second)
            return false;
        var proof = CreateProof(first, second);
        Span<Interval> seeds = stackalloc Interval[4];
        if (!TryReadSeedBounds(firstSeed, range, seeds[..2]) || !TryReadSeedBounds(secondSeed, range, seeds[2..]))
            return false;
        ReadOnlySpan<Interval> guess = [uva.X, uva.Y, uvb.X, uvb.Y];
        Span<Interval> wholeTube = stackalloc Interval[4];
        guess.CopyTo(wholeTube);
        Span<Interval> root = stackalloc Interval[4];
        if (proof.TryEnclose(motion, guess, seeds, wholeTube, root, out var inverse))
            return TryFinishPatch(wholeTube, root, seeds, guess, inverse, out patch);

        Span<Interval> selectedTube = stackalloc Interval[4];
        if (TryEncloseChordInOneCell(proof, first, second, motion, guess, seeds, wholeTube, root, out inverse, selectedTube) &&
            TryFinishPatch(selectedTube, root, seeds, guess, inverse, out patch))
            return true;

        // Keep the broad tube for the existing multi-cell proof if any part of
        // the narrower trial fails after the Newton enclosure.
        return TryPatchAcrossLowKnot(s0, s1, motion, first, second, consumed, budget, wholeTube, guess, seeds, out patch);

        bool TryFinishPatch(ReadOnlySpan<Interval> tube, ReadOnlySpan<Interval> roots, ReadOnlySpan<Interval> railSeeds,
            ReadOnlySpan<Interval> stationGuess, BlendStationProof.VerifiedInverse verified, out RoundSpanCertificate result)
        {
            result = default;
            if (!TryChoosePositionSide(roots, railSeeds, stationGuess, out var positionSide))
                return false;
            if (positionSide is { } pin)
                return TryPatchAcrossPositionJump(s0, s1, pin, motion, first, second, consumed, budget, tube, roots, railSeeds, out result);

            var firstBoundary = ReadBoundarySide(s0);
            var secondBoundary = ReadBoundarySide(s1);
            var continuity = firstBoundary is not null || secondBoundary is not null ? 0 :
                Math.Min(first.ReadContinuity(roots[0], roots[1]), second.ReadContinuity(roots[2], roots[3])) - consumed;
            var derivativeOrder = continuity >= 3 ? 4 : continuity >= 1 ? 2 : 1;
            Span<HomogeneousTaylorControl> enclosed = stackalloc HomogeneousTaylorControl[SectionDegree + 1];
            Span<HomogeneousTaylorControl> start = stackalloc HomogeneousTaylorControl[SectionDegree + 1];
            Span<HomogeneousTaylorControl> end = stackalloc HomogeneousTaylorControl[SectionDegree + 1];
            if (!TryReadSection(proof, motion, roots, verified, derivativeOrder, enclosed) ||
                !TryEndPoint(proof, s0, tube, start) ||
                !TryEndPoint(proof, s1, tube, end) ||
                (firstBoundary is { } startPin && !TryReadSidedTangent(s0, startPin, first, second, minimum, start)) ||
                (secondBoundary is { } endPin && !TryReadSidedTangent(s1, endPin, first, second, minimum, end)) ||
                !HermiteRoundPatch.TryCreate(start, end, enclosed, s1 - s0, budget, out var controls, out var error, continuity))
                return false;
            result = new(new(controls, error));
            return true;
        }
    }

    private bool TryEncloseChordInOneCell(BlendStationProof proof, BlendSupportPatch first, BlendSupportPatch second,
        BlendStationProof.Motion motion, ReadOnlySpan<Interval> guess, ReadOnlySpan<Interval> seeds, ReadOnlySpan<Interval> tube,
        Span<Interval> root, [NotNullWhen(true)] out BlendStationProof.VerifiedInverse? inverse, Span<Interval> selectedTube = default)
    {
        inverse = null;
        if (definition is not ChamferSurface3d || lowKnots.Length == 0 ||
            first.Contains(tube[0], tube[1]) && second.Contains(tube[2], tube[3]))
            return false;

        Span<Interval> candidate = stackalloc Interval[4];
        tube.CopyTo(candidate);
        var clipped = false;
        foreach (var knot in lowKnots)
        {
            var axis = (knot.OnFirst ? 0 : 2) + (knot.AlongU ? 0 : 1);
            var room = 2e-9 * (1 + Math.Abs(knot.Knot));
            var band = new Interval(Math.BitDecrement(knot.Knot - room), Math.BitIncrement(knot.Knot + room));
            if (tube[axis].High < band.Low || tube[axis].Low > band.High)
                continue;
            if (clipped)
                return false;

            if (seeds[axis].High < band.Low && guess[axis].High < band.Low)
                candidate[axis] = new(tube[axis].Low, band.Low);
            else if (seeds[axis].Low > band.High && guess[axis].Low > band.High)
                candidate[axis] = new(band.High, tube[axis].High);
            else
                return false;
            clipped = true;
        }

        if (!clipped || !first.Contains(candidate[0], candidate[1]) || !second.Contains(candidate[2], candidate[3]))
            return false;

        // The broad Newton box can cross a low-continuity knot even when the
        // whole stored seed lies on one side. Prove attraction, existence and
        // uniqueness again on that side before using its polynomial.
        Span<Interval> oneSide = stackalloc Interval[4];
        if (!proof.TryEnclose(motion, guess, seeds, oneSide, root, out inverse, candidate))
            return false;
        if (!selectedTube.IsEmpty)
            oneSide.CopyTo(selectedTube);
        return true;
    }

    private bool TryPatchAcrossLowKnot(Interval s0, Interval s1, BlendStationProof.Motion motion,
        BlendSupportPatch first, BlendSupportPatch second, int consumed, double budget, Span<Interval> commonTube,
        ReadOnlySpan<Interval> guess, ReadOnlySpan<Interval> seeds, out RoundSpanCertificate patch)
    {
        patch = default;
        if (lowKnots.Length == 0)
            return false;
        var halfWidth = 0d;
        for (var i = 0; i < guess.Length; i++)
            halfWidth = Math.Max(halfWidth, Math.Max(1e-11 * (1 + guess[i].Magnitude), 1.25 * (seeds[i] - guess[i]).Magnitude));
        if (!double.IsFinite(halfWidth))
            return false;
        for (var i = 0; i < guess.Length; i++)
            commonTube[i] = commonTube[i].Hull(Interval.Outward(guess[i].Low - halfWidth, guess[i].High + halfWidth));
        KnotSide? crossed = null;
        var coordinate = 0;
        foreach (var knot in lowKnots)
        {
            var index = (knot.OnFirst ? 0 : 2) + (knot.AlongU ? 0 : 1);
            var room = 2e-9 * (1 + Math.Abs(knot.Knot));
            if (commonTube[index].High < knot.Knot - room || commonTube[index].Low > knot.Knot + room)
                continue;
            if (crossed is not null)
                return false;
            (crossed, coordinate) = (knot, index);
        }
        if (crossed is not { } right)
            return false;
        if (TryPatchAtHeldChamferKnot(s0, s1, right, motion, first, guess, seeds, commonTube, budget, out patch))
            return true;

        var left = right with { Side = SplineKnotSide.Left };
        Span<Interval> tube = stackalloc Interval[4];
        Span<Interval> leftRoot = stackalloc Interval[4];
        Span<Interval> rightRoot = stackalloc Interval[4];
        // A cell continuation encloses each smooth station solve over the same
        // seed and Newton box. Certify the candidate against both sections.
        if (!TryContinuedPatch(s0, s1, left, motion, first, second, consumed, budget, seeds, tube, leftRoot,
                out var a, out var errorA, guess, commonTube) ||
            !TryContinuedPatch(s0, s1, right, motion, first, second, consumed, budget, seeds, tube, rightRoot,
                out var b, out var errorB, guess, commonTube))
            return false;
        var canOwnLeft = leftRoot[coordinate].Low <= right.Knot;
        var canOwnRight = rightRoot[coordinate].High >= right.Knot;
        if (!canOwnLeft && !canOwnRight)
            return false;
        if (canOwnLeft && canOwnRight)
        {
            // When both continuations can own the contact, separate roots
            // would give two competing sections at the same crossing.
            for (var i = 0; i < leftRoot.Length; i++)
                if (leftRoot[i].High < rightRoot[i].Low || rightRoot[i].High < leftRoot[i].Low)
                    return false;
        }
        patch = guess[coordinate].Low < right.Knot ? new(new(a, errorA), new RoundPatch(b, errorB)) :
            new(new(b, errorB), new RoundPatch(a, errorA));
        return true;
    }

    private bool TryChoosePositionSide(ReadOnlySpan<Interval> root, ReadOnlySpan<Interval> seeds, ReadOnlySpan<Interval> guess,
        out KnotSide? side)
    {
        side = null;
        foreach (var knot in positionKnots)
        {
            var index = (knot.OnFirst ? 0 : 2) + (knot.AlongU ? 0 : 1);
            var room = (Interval)2e-9 * (1 + (Interval)Math.Abs(knot.Knot));
            var band = knot.Knot + new Interval(-room.High, room.High);
            // Either the authored seed or the solved foot can select a
            // polynomial continued through the line in the exact evaluator.
            if (!Overlaps(root[index], band) && !Overlaps(seeds[index], band))
                continue;
            if (side is not null)
                return false;
            if (startSide is { } first && Matches(first, knot))
                side = first;
            else if (endSide is { } last && Matches(last, knot))
                side = last;
            else
                side = knot with { Side = guess[index].Low < knot.Knot ? SplineKnotSide.Left : SplineKnotSide.Right };
        }
        return true;

        static bool Overlaps(Interval a, Interval b) => a.Low <= b.High && a.High >= b.Low;
        static bool Matches(KnotSide a, KnotSide b) => (a with { Side = b.Side }) == b;
    }

    private bool TryPatchAcrossPositionJump(Interval s0, Interval s1, KnotSide side, BlendStationProof.Motion motion,
        BlendSupportPatch first, BlendSupportPatch second, int consumed, double budget, ReadOnlySpan<Interval> wholeTube,
        ReadOnlySpan<Interval> root, ReadOnlySpan<Interval> seeds, out RoundSpanCertificate patch)
    {
        patch = default;
        var alternate = side with { Side = side.Side == SplineKnotSide.Left ? SplineKnotSide.Right : SplineKnotSide.Left };
        Span<Interval> starts = stackalloc Interval[4];
        Span<Interval> primaryTube = stackalloc Interval[4];
        Span<Interval> alternateTube = stackalloc Interval[4];
        Span<Interval> primaryRoot = stackalloc Interval[4];
        Span<Interval> alternateRoot = stackalloc Interval[4];
        for (var i = 0; i < starts.Length; i++)
            starts[i] = seeds[i].Hull(root[i]);

        // Each branch owns a smooth continuation across the selected knot.
        // The boxes also cover a re-solve started from the other branch's foot.
        if (!TryContinuedPatch(s0, s1, side, motion, first, second, consumed, budget, starts, primaryTube, primaryRoot,
                out var primary, out var primaryError) ||
            !TryContinuedPatch(s0, s1, alternate, motion, first, second, consumed, budget, starts, alternateTube, alternateRoot,
                out var other, out var otherError) ||
            !Inside(primaryRoot, alternateTube) || !Inside(alternateRoot, primaryTube) ||
            !Inside(primaryRoot, wholeTube) || !Inside(alternateRoot, wholeTube))
            return false;
        patch = new(new(primary, primaryError), new RoundPatch(other, otherError));
        return true;

        static bool Inside(ReadOnlySpan<Interval> values, ReadOnlySpan<Interval> box)
        {
            for (var i = 0; i < values.Length; i++)
                if (values[i].Low < box[i].Low || values[i].High > box[i].High)
                    return false;
            return true;
        }
    }

    private bool TryContinuedPatch(Interval s0, Interval s1, KnotSide side, BlendStationProof.Motion motion,
        BlendSupportPatch first, BlendSupportPatch second, int consumed, double budget, ReadOnlySpan<Interval> seeds,
        Span<Interval> tube, Span<Interval> root, [NotNullWhen(true)] out RoundedSplineControl[]? patch, out double error,
        ReadOnlySpan<Interval> commonGuess = default, ReadOnlySpan<Interval> commonTube = default)
    {
        patch = null;
        error = 0;
        Point2d a, b;
        if (commonGuess.IsEmpty)
        {
            if (!TryGuess(s0.Hull(s1), out a, out b, side))
                return false;
        }
        else
            (a, b) = (new(commonGuess[0].Low, commonGuess[1].Low), new(commonGuess[2].Low, commonGuess[3].Low));
        var support = side.OnFirst ? definition.First : definition.Second;
        if (BlendSupportPatch.Create(support.Surface, side.OnFirst ? a : b, origin, MinimumSupportContinuity(definition, consumed),
                side, continueAcrossKnot: true) is not { } pinned)
            return false;
        var firstPatch = side.OnFirst ? pinned : first;
        var secondPatch = side.OnFirst ? second : pinned;
        var proof = CreateProof(firstPatch, secondPatch);
        ReadOnlySpan<Interval> guess = [a.X, a.Y, b.X, b.Y];
        if (!proof.TryEnclose(motion, guess, seeds, tube, root, out var inverse, commonTube))
            return false;
        var continuity = Math.Min(firstPatch.ReadContinuity(root[0], root[1]), secondPatch.ReadContinuity(root[2], root[3])) - consumed;
        if (continuity < 0)
            return false;
        var derivativeOrder = continuity >= 3 ? 4 : continuity >= 1 ? 2 : 1;
        Span<HomogeneousTaylorControl> enclosed = stackalloc HomogeneousTaylorControl[SectionDegree + 1];
        Span<HomogeneousTaylorControl> start = stackalloc HomogeneousTaylorControl[SectionDegree + 1];
        Span<HomogeneousTaylorControl> end = stackalloc HomogeneousTaylorControl[SectionDegree + 1];
        return TryReadSection(proof, motion, root, inverse, derivativeOrder, enclosed) &&
            TryEndPoint(proof, s0, tube, start, side) && TryEndPoint(proof, s1, tube, end, side) &&
            HermiteRoundPatch.TryCreate(start, end, enclosed, s1 - s0, budget, out patch, out error, continuity);
    }

    private BlendStationProof CreateProof(BlendSupportPatch first, BlendSupportPatch second) =>
        new(first, second, Math.Sign(definition.First.SignedOffset), Math.Sign(definition.Second.SignedOffset), law is not null);

    private KnotSide? ReadBoundarySide(Interval station)
    {
        if (station.Low <= domain.Min && domain.Min <= station.High)
            return startSide;
        return station.Low <= domain.Max && domain.Max <= station.High ? endSide : null;
    }

    private bool TryReadSidedTangent(Interval station, KnotSide side, BlendSupportPatch first, BlendSupportPatch second,
        int continuity, Span<HomogeneousTaylorControl> section)
    {
        var parameter = Math.Clamp(Vector.Middle(station), domain.Min, domain.Max);
        if (!TryReadMotion(station, station, out var motion) ||
            !ExactRoundBuilder.TryFindCertificateContacts(definition, parameter, SplineKnotSide.Right, out var a, out var b, side))
            return false;
        var support = side.OnFirst ? definition.First : definition.Second;
        if (BlendSupportPatch.Create(support.Surface, side.OnFirst ? a : b, origin, continuity, side) is not { } pinned)
            return false;
        var proof = side.OnFirst ? CreateProof(pinned, second) : CreateProof(first, pinned);
        ReadOnlySpan<Interval> guess = [a.X, a.Y, b.X, b.Y];
        Span<Interval> tube = stackalloc Interval[4];
        Span<Interval> root = stackalloc Interval[4];
        Span<HomogeneousTaylorControl> sided = stackalloc HomogeneousTaylorControl[SectionDegree + 1];
        if (!proof.TryEnclose(motion, guess, [], tube, root, out var inverse) ||
            !TryReadSection(proof, motion, root, inverse, 1, sided))
            return false;
        for (var i = 0; i < section.Length; i++)
            section[i] = section[i].WithTangent(sided[i]);
        return true;
    }

    private bool TryEndPoint(BlendStationProof proof, Interval station, ReadOnlySpan<Interval> wholeTube,
        Span<HomogeneousTaylorControl> section, KnotSide? side = null)
    {
        if (!TryReadMotion(station, station, out var motion) || !TryGuess(station, out var a, out var b, side))
            return false;
        ReadOnlySpan<Interval> guess = [a.X, a.Y, b.X, b.Y];
        Span<Interval> tube = stackalloc Interval[4];
        Span<Interval> root = stackalloc Interval[4];
        if (!proof.TryEnclose(motion, guess, [], tube, root, out var inverse))
            return false;
        for (var i = 0; i < root.Length; i++)
            if (root[i].Low < wholeTube[i].Low || root[i].High > wholeTube[i].High)
                return false;
        return TryReadSection(proof, motion, root, inverse, 1, section);
    }

    private bool TryReadSection(BlendStationProof proof, BlendStationProof.Motion motion, ReadOnlySpan<Interval> root,
        BlendStationProof.VerifiedInverse inverse, int order, Span<HomogeneousTaylorControl> section)
    {
        if (definition is HighOrderRoundSurface3d high)
            return proof.TryReadHighOrderSection(motion, root, inverse, order, high.Order, basis, equalArea, section);
        if (definition is ChamferSurface3d)
            return proof.TryReadChordSection(motion, root, inverse, order, section);
        if (!proof.TryReadSection(motion, root, inverse, order, out var arc))
            return false;
        arc.CopyTo(section);
        return true;
    }

    internal bool TryReadDefinitionPartials(Interval station, Interval section, int order, out BlendPartialBounds partials)
    {
        partials = default;
        var continuity = order + 1;
        if (!TryReadMotion(station.Low, station.High, out var motion) || !TryGuess(station, out var a, out var b) ||
            BlendSupportPatch.CreateForDefinition(definition.First, a, origin, continuity) is not { } first ||
            BlendSupportPatch.CreateForDefinition(definition.Second, b, origin, continuity) is not { } second)
            return false;
        Span<Interval> seeds = stackalloc Interval[4];
        if (!TryReadSeedBounds(firstSeed, station, seeds[..2]) || !TryReadSeedBounds(secondSeed, station, seeds[2..]))
            return false;

        var proof = CreateProof(first, second);
        ReadOnlySpan<Interval> guess = [a.X, a.Y, b.X, b.Y];
        Span<Interval> tube = stackalloc Interval[4];
        guess.CopyTo(tube);
        Span<Interval> root = stackalloc Interval[4];
        Span<HomogeneousTaylorControl> jets = stackalloc HomogeneousTaylorControl[SectionDegree + 1];
        if ((proof.TryEnclose(motion, guess, seeds, tube, root, out var inverse) ||
                TryEncloseChordInOneCell(proof, first, second, motion, guess, seeds, tube, root, out inverse)) &&
            TryChoosePositionSide(root, seeds, guess, out var side) && side is null &&
            TryReadSection(proof, motion, root, inverse, order, jets) &&
            BlendDefinitionCertificate.TryProject(jets, section, order, out partials))
        {
            if (order == 1)
                partials = partials with { RailNormal = proof.ReadRailNormal(root, section) };
            return true;
        }

        if (order == 1 && TryReadHeldChamferPartials(station, section, motion, first, guess, seeds, tube, out partials))
            return true;
        var knots = order == 1 ? lowKnots : secondOrderKnots;
        return knots.Length > 0 &&
            TryReadDefinitionCells(motion, a, b, guess, seeds, tube, knots, order, section, out partials);
    }

    private bool TryReadDefinitionCells(BlendStationProof.Motion motion, Point2d a, Point2d b,
        ReadOnlySpan<Interval> guess, ReadOnlySpan<Interval> seeds, ReadOnlySpan<Interval> attemptedTube,
        ReadOnlySpan<KnotSide> knots, int order, Interval section, out BlendPartialBounds partials)
    {
        partials = default;
        Span<Interval> common = stackalloc Interval[4];
        Span<KnotSide?> lines = stackalloc KnotSide?[4];
        for (var i = 0; i < common.Length; i++)
            common[i] = guess[i].Hull(seeds[i]).Hull(attemptedTube[i]);
        if (!TryReadDefinitionLines(knots, common, lines, out var crossed) || crossed == 0)
            return false;

        // Prove each polynomial continuation from the seeded contacts, then
        // prove it again on the common tube with all candidate branches present.
        var cells = new BlendStationProof[1 << crossed];
        Span<KnotSide?> sides = stackalloc KnotSide?[4];
        Span<Interval> tube = stackalloc Interval[4];
        Span<Interval> root = stackalloc Interval[4];
        for (var cell = 0; cell < cells.Length; cell++)
        {
            ReadDefinitionSides(lines, cell, sides);
            var first = BlendSupportPatch.CreateForDefinition(definition.First, a, origin, order + 1, sides[0], sides[1]);
            var second = BlendSupportPatch.CreateForDefinition(definition.Second, b, origin, order + 1, sides[2], sides[3]);
            if (first is null || second is null)
                return false;
            var proof = CreateProof(first, second);
            if (!proof.TryEnclose(motion, guess, seeds, tube, root, out _))
                return false;
            cells[cell] = proof;
            for (var i = 0; i < common.Length; i++)
                common[i] = common[i].Hull(tube[i]);
        }

        Span<KnotSide?> expanded = stackalloc KnotSide?[4];
        if (!TryReadDefinitionLines(knots, common, expanded, out var expandedCount) || expandedCount != crossed)
            return false;
        Span<Interval> joint = stackalloc Interval[4];
        Span<HomogeneousTaylorControl> jets = stackalloc HomogeneousTaylorControl[SectionDegree + 1];
        var found = false;
        for (var cell = 0; cell < cells.Length; cell++)
        {
            var proof = cells[cell];
            if (!proof.TryEnclose(motion, guess, seeds, tube, root, out var inverse, common))
                return false;
            ReadDefinitionSides(lines, cell, sides);
            if (!CanOwnDefinitionRoot(sides, seeds, root))
                continue;

            for (var i = 0; i < joint.Length; i++)
            {
                joint[i] = found ? new(Math.Max(root[i].Low, joint[i].Low), Math.Min(root[i].High, joint[i].High)) : root[i];
                if (joint[i].Low > joint[i].High)
                    return false;
            }
            if (!TryReadSection(proof, motion, root, inverse, order, jets) ||
                !BlendDefinitionCertificate.TryProject(jets, section, order, out var local))
                return false;
            if (order == 1)
                local = local with { RailNormal = proof.ReadRailNormal(root, section) };
            partials = found ? partials.Hull(local) : local;
            found = true;
        }

        return found;
    }

    private static bool TryReadDefinitionLines(ReadOnlySpan<KnotSide> knots, ReadOnlySpan<Interval> box,
        Span<KnotSide?> lines, out int count)
    {
        count = 0;
        lines.Clear();
        foreach (var knot in knots)
        {
            var axis = (knot.OnFirst ? 0 : 2) + (knot.AlongU ? 0 : 1);
            if (!MeetsDefinitionLine(box[axis], knot.Knot))
                continue;
            if (lines[axis] is not null)
                return false;
            lines[axis] = knot;
            count++;
        }

        return true;
    }

    private static bool MeetsDefinitionLine(Interval box, double knot)
    {
        var room = 2e-9 * (1 + Math.Abs(knot));
        return box.Low <= knot + room && box.High >= knot - room;
    }

    private static void ReadDefinitionSides(ReadOnlySpan<KnotSide?> lines, int cell, Span<KnotSide?> sides)
    {
        sides.Clear();
        for (var i = 0; i < lines.Length; i++)
        {
            if (lines[i] is not { } knot)
                continue;
            sides[i] = knot with { Side = (cell & 1) == 0 ? SplineKnotSide.Left : SplineKnotSide.Right };
            cell >>= 1;
        }
    }

    private static bool CanOwnDefinitionRoot(ReadOnlySpan<KnotSide?> sides, ReadOnlySpan<Interval> seeds,
        ReadOnlySpan<Interval> root)
    {
        for (var i = 0; i < sides.Length; i++)
        {
            // A seed at the knot can select a continued cell in the exact evaluator.
            if (sides[i] is not { } side || MeetsDefinitionLine(seeds[i], side.Knot))
                continue;
            if (side.Side == SplineKnotSide.Left ? root[i].Low > side.Knot : root[i].High < side.Knot)
                return false;
        }

        return true;
    }

    private bool TryReadMotion(Interval s0, Interval s1, out BlendStationProof.Motion motion) =>
        TryReadMotionFrom(leader, s0, s1, out motion);

    private bool TryReadMotionFrom(CurveTaylorSpan guideSpan, Interval s0, Interval s1, out BlendStationProof.Motion motion)
    {
        motion = default;
        if (!guideSpan.TryRead(s0, s1, out var guide))
            return false;
        var velocity = guide.Derivative();
        var squared = velocity.Read(0).SquaredLength;
        if (!(squared.Low > 0 && double.IsFinite(squared.High)))
            return false;
        IntervalTaylor firstRadius = (Interval)Math.Abs(definition.First.SignedOffset);
        IntervalTaylor secondRadius = (Interval)Math.Abs(definition.Second.SignedOffset);
        if (law is not null)
        {
            if (!law.TryRead(s0, s1, out var variation) || !(variation.X[0].Low > 0))
                return false;
            firstRadius = secondRadius = variation.X;
        }
        // The plane equation is invariant under a fixed positive scale.
        var speed = Vector.Middle(Vector.SquareRoot(squared));
        motion = new(guide, velocity / (Interval)speed, firstRadius, secondRadius);
        return true;
    }

    private bool TryGuess(Interval station, out Point2d a, out Point2d b, KnotSide? side = null)
    {
        var parameter = Math.Clamp(Vector.Middle(station), domain.Min, domain.Max);
        return ExactRoundBuilder.TryFindCertificateContacts(definition, parameter,
            parameter == domain.Max ? SplineKnotSide.Left : SplineKnotSide.Right, out a, out b, side);
    }

    private static bool TryReadSeedBounds(CurveTaylorSpan[] spans, Interval range, Span<Interval> bounds)
    {
        bounds.Fill(new(double.PositiveInfinity, double.NegativeInfinity));
        foreach (var span in spans)
        {
            var lower = Math.Max(range.Low, span.Domain.Min);
            var upper = Math.Min(range.High, span.Domain.Max);
            if (lower > upper)
                continue;
            if (!span.TryReadPoint(lower, upper, out var point))
                return false;
            bounds[0] = bounds[0].Hull(point.X);
            bounds[1] = bounds[1].Hull(point.Y);
        }
        return bounds[0].Low <= bounds[0].High && bounds[1].Low <= bounds[1].High;
    }
}
