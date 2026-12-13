// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/edge.rs::radial_sector_classify_between and radial_sector_of_curve_classify.

namespace TedToolkit.Geometry;

/// <summary>The location of an oriented face relative to the two sides of a radial sector.</summary>
public enum BrepRadialFaceClass
{
    /// <summary>The face leaves the edge outside the sector.</summary>
    Outside,
    /// <summary>The face leaves the edge inside the sector.</summary>
    Inside,
    /// <summary>The face coincides with the starting face and has the same sense.</summary>
    CoincidentSector,
    /// <summary>The face coincides with the starting face and has opposite sense.</summary>
    CoincidentSectorMate,
    /// <summary>The face coincides with the radial partner and has the same sense.</summary>
    CoincidentRadial,
    /// <summary>The face coincides with the radial partner and has opposite sense.</summary>
    CoincidentRadialMate,
    /// <summary>The sector has closed to zero on the side of the starting face.</summary>
    ZeroSector,
    /// <summary>The sector has closed to zero on the opposite side of the starting face.</summary>
    ZeroSectorMate,
}

/// <summary>The departure of a directed curve relative to a radial sector.</summary>
public enum BrepRadialCurveClass
{
    /// <summary>The curve leaves the edge outside the sector.</summary>
    Outside,
    /// <summary>The curve leaves the edge inside the sector.</summary>
    Inside,
    /// <summary>The curve follows the starting face within the classifier's coincidence criteria.</summary>
    CoincidentSector,
    /// <summary>The curve follows the radial face within the classifier's coincidence criteria.</summary>
    CoincidentRadial,
}

public sealed partial class Brep
{
    private const int RadialStepLimit = 20;
    private const double NearParallel = 1e-6;
    private const double CoincidentAngle = Math.PI / 360;
    private const double StepAngle = Math.PI / 18;

    private bool TryClassifySharedSectionAtClearAngle(BrepEdgeUseReference sectorUse, BrepFaceUse sectorSide,
        BrepEdgeUseReference candidateUse, BrepFaceUse candidateSide, Brep candidateBody, out BrepRadialFaceClass classification,
        CancellationToken cancellationToken)
    {
        classification = default;
        var (neighbor, neighborSide, edge, lamina) = ReadRadialSector(sectorUse, sectorSide);
        var (_, _, candidateEdge) = candidateBody.RequireFaceEdgeUse(candidateUse, candidateSide, 0);
        if (neighbor is not { } partner || lamina || !ReferenceEquals(edge.Curve, candidateEdge.Curve) ||
            edge.Interval != candidateEdge.Interval)
            return false;

        // The native search starts at the midpoint, then tries the other interior stations.
        // A narrow face can recross its mate before a step from a nearly tangent station separates them.
        for (var station = 0; station < 10; station++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var parameter = edge.Interval.Evaluate(station == 0 ? .5 : station / 11d);
            try
            {
                if (!TryGetEdgeUseBinormal(sectorUse, parameter, sectorSide, out var first) ||
                    !TryGetEdgeUseBinormal(partner, parameter, neighborSide, out var second) ||
                    !candidateBody.TryGetEdgeUseBinormal(candidateUse, parameter, candidateSide, out var candidate) ||
                    !first.Tangent.TryNormalizeDirection(out var axis) ||
                    !TryReadSectorDirections(first.Binormal, second.Binormal, ProjectAcross(axis, candidate.Binormal),
                        out var a, out var b, out var c) ||
                    new SectorAngles(a.AngleTo(b), a.AngleTo(c), b.AngleTo(c)).NeedsMoreSteps)
                    continue;

                classification = IsDirectionInsideSector(c, a, first.FaceNormal, b)
                    ? BrepRadialFaceClass.Inside : BrepRadialFaceClass.Outside;
                return true;
            }
            catch (ArithmeticException)
            {
                // An unresolved station leaves the other stations and the stepped search available.
            }
        }
        return false;
    }

    /// <summary>Classifies a face leaving a common boundary relative to the sector of another oriented edge use.</summary>
    /// <param name="sectorUse">The first bounding occurrence in natural loop order.</param>
    /// <param name="sectorSide">The oriented side selecting the radial partner.</param>
    /// <param name="edgeFraction">A fraction in [0, 1] along the sector edge's intrinsic interval.</param>
    /// <param name="candidateUse">The classified occurrence in its face's natural loop order.</param>
    /// <param name="candidateSide">The side of the classified face.</param>
    /// <param name="classification">The classified location and orientation on success.</param>
    /// <param name="candidateBody">The classified occurrence's snapshot, or null if it belongs to this body.</param>
    /// <param name="cancellationToken">Cancels the step-off search.</param>
    /// <returns>True when the edge directions and face positions permit classification.</returns>
    /// <remarks>A distinct candidate edge is matched by closest-point projection in its trimmed interval. Nearly tangent faces
    /// are followed through increasing inward steps. A step that leaves the support can end the search at the preceding decision.</remarks>
    /// <exception cref="ArgumentException">An occurrence does not belong to its supplied face or has no spatial edge.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The fraction, an ID, or an occurrence index is invalid.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryClassifyFaceInRadialSector(BrepEdgeUseReference sectorUse, BrepFaceUse sectorSide, double edgeFraction,
        BrepEdgeUseReference candidateUse, BrepFaceUse candidateSide, out BrepRadialFaceClass classification,
        Brep? candidateBody = null, CancellationToken cancellationToken = default) =>
        TryClassifyFaceInRadialSector(sectorUse, sectorSide, edgeFraction, candidateUse, candidateSide, out classification,
            candidateBody, cancellationToken, useNativeParting: false);

    private bool TryClassifyFaceInRadialSector(BrepEdgeUseReference sectorUse, BrepFaceUse sectorSide, double edgeFraction,
        BrepEdgeUseReference candidateUse, BrepFaceUse candidateSide, out BrepRadialFaceClass classification,
        Brep? candidateBody, CancellationToken cancellationToken, bool useNativeParting)
    {
        DirectedFraction(false, edgeFraction);
        candidateBody ??= this;
        var (firstFace, firstTrim, _) = RequireFaceEdgeUse(sectorUse, sectorSide, 0);
        var (neighbor, neighborSide, edge, lamina) = ReadRadialSector(sectorUse, sectorSide);
        var (thirdFace, thirdTrim, thirdEdge) = candidateBody.RequireFaceEdgeUse(candidateUse, candidateSide, 0);
        classification = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (neighbor is not { } partner)
            return false;
        var parameter = edge.Interval.Evaluate(edgeFraction);
        var origin = edge.Curve.Evaluate(parameter, EdgeUseEvaluationSide(edgeFraction));
        var reach = edge.Tolerance + thirdEdge.Tolerance;
        if (!double.IsFinite(reach))
            return false;

        var thirdParameter = parameter;
        if (!ReferenceEquals(this, candidateBody) || firstTrim.Edge != thirdTrim.Edge)
        {
            double? matched = null;
            for (var scale = 1d; scale < 1e6 && matched is null; scale *= 10)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var tolerance = Math.Min(double.MaxValue, reach * scale);
                matched = thirdEdge.Curve is CurveOnSurface
                    ? thirdEdge.Curve.DropPoint(origin, new(CurvePointQuery.Closest, tolerance), thirdEdge.Interval).Solution?.Parameters.Min
                    : candidateBody.ClosestPointOnEdge(thirdTrim.Edge!.Value, origin, tolerance)?.EdgeParameter;
            }
            if (matched is not { } found)
                return false;
            thirdParameter = found;
        }

        var secondFace = GetFace(neighborSide.Face);
        var firstPlane = ReadSectorPlane(firstFace);
        var secondPlane = ReadSectorPlane(secondFace);
        var thirdPlane = ReadSectorPlane(thirdFace);
        var allPlanes = firstPlane.HasValue && secondPlane.HasValue && thirdPlane.HasValue;
        var distinctFaces = GetRadialEdgeUses(firstTrim.Edge!.Value).ToArray().Select(use => use.Face).Distinct().Count();
        RadialSupportRelation? firstRelation = null, secondRelation = null;
        BrepRadialFaceClass? zeroSector = null;
        var previousFirst = default(BrepEdgeUseBinormal);
        var previousSecond = default(BrepEdgeUseBinormal);
        var oldAngles = default(SectorAngles);
        var (previousGap, earlierGap, previousStep, step) = (0d, 0d, 0d, 0d);
        var lastRoundStep = 0d;
        var (coincidences, round) = (0, 0);
        var (firstLeft, secondLeft, held, inside) = (false, false, false, false);

        while (round < RadialStepLimit)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!double.IsFinite(step))
                return false;
            var roundStep = step;

            var first = previousFirst;
            var firstOff = !firstLeft && !TryGetEdgeUseBinormalStepOff(sectorUse, parameter, sectorSide, step, out first,
                origin, cancellationToken: cancellationToken);
            var sectionNormal = first.Tangent.TryNormalizeDirection(out var axis) ? axis : previousFirst.Tangent;
            if (sectionNormal == default)
                return false;
            var second = previousSecond;
            var secondOff = !secondLeft && !TryGetEdgeUseBinormalStepOff(partner, parameter, neighborSide, step, out second,
                origin, sectionNormal, cancellationToken: cancellationToken);
            var thirdOff = !candidateBody.TryGetEdgeUseBinormalStepOff(candidateUse, thirdParameter, candidateSide, step, out var third,
                origin, sectionNormal, cancellationToken: cancellationToken);

            if (round > 0 && !thirdOff && firstOff != secondOff && zeroSector is null)
            {
                if (secondOff && oldAngles.OnFirst(NearParallel) && FirstRelation() != RadialSupportRelation.Same)
                {
                    second = previousSecond;
                    secondLeft = true;
                }
                else if (firstOff && oldAngles.OnSecond(NearParallel) && SecondRelation() != RadialSupportRelation.Same)
                {
                    first = previousFirst;
                    firstLeft = true;
                }
            }

            var firstNormal = useNativeParting ? first.Tangent.Cross(first.Binormal) : first.FaceNormal;
            var secondNormal = useNativeParting ? second.Tangent.Cross(second.Binormal) : second.FaceNormal;
            var thirdNormal = useNativeParting ? third.Tangent.Cross(third.Binormal) : third.FaceNormal;
            var thirdProjected = ProjectAcross(sectionNormal, third.Binormal);
            var thirdProjectedNormal = third.Tangent.Cross(thirdProjected);
            if (round > 0 && (firstOff && !firstLeft || secondOff && !secondLeft || thirdOff))
            {
                classification = zeroSector ?? ClassWhenLeaving(oldAngles, inside, firstNormal, secondNormal, thirdNormal,
                    thirdProjectedNormal, thirdProjected);
                return true;
            }
            if (firstOff && !firstLeft || secondOff && !secondLeft || thirdOff ||
                !TryReadSectorDirections(first.Binormal, second.Binormal, thirdProjected, out var a, out var b, out var c))
                return false;

            previousFirst = first with { Tangent = sectionNormal };
            previousSecond = second;
            inside = lamina || IsDirectionInsideSector(c, a, firstNormal, b);
            var firstGap = first.Point.OffsetFrom(third.Point).Length;
            var secondGap = second.Point.OffsetFrom(third.Point).Length;
            var gap = Math.Min(firstGap, secondGap);
            if (round > 2 && gap > reach)
            {
                if (lamina)
                {
                    classification = oldAngles.FirstToCandidate > NearParallel ? BrepRadialFaceClass.Inside :
                        CoincidentFirst(firstNormal.Dot(thirdNormal) > 0);
                    return true;
                }

                if ((zeroSector.HasValue || oldAngles.Sweep < NearParallel) && distinctFaces < 3 &&
                    first.Point.OffsetFrom(second.Point).Length <= reach)
                {
                    zeroSector ??= oldAngles.FirstToCandidate > NearParallel
                        ? ZeroSector(c.Dot(firstNormal) > 0)
                        : CoincidentFirst(c.Dot(firstNormal) > 0);
                }
                else
                {
                    zeroSector = null;
                    break;
                }
            }

            var angles = new SectorAngles(a.AngleTo(b), a.AngleTo(c), b.AngleTo(c));
            var done = !angles.NeedsMoreSteps;
            if (!done)
            {
                if (lamina && angles.FirstToCandidate > StepAngle)
                {
                    classification = BrepRadialFaceClass.Inside;
                    return true;
                }
                round++;
                done = round == RadialStepLimit;
                var next = useNativeParting
                    ? NextNativeSweepFaceStep(round, reach, step, lastRoundStep, gap, previousGap, zeroSector.HasValue || held)
                    : NextFaceStep(round, reach, step, previousStep, gap - previousGap, zeroSector.HasValue || held);
                if (round > 2)
                    previousStep = step;
                step = next;
            }

            var stable = round > 2 && zeroSector is null && (StableSectorGap(gap, previousGap, earlierGap) ||
                Math.Min(angles.FirstToCandidate, angles.SecondToCandidate) < Math.PI / 18000);
            coincidences = stable ? coincidences + 1 : 0;
            if (coincidences >= 8 || (allPlanes && Math.Min(angles.FirstToCandidate, angles.SecondToCandidate) < Math.PI / 180000))
            {
                var onFirst = angles.OnFirst(CoincidentAngle);
                var onSecond = angles.OnSecond(CoincidentAngle);
                if (onFirst && (done || !HoldCoincidence(FirstRelation(), firstGap)))
                {
                    classification = CoincidentFirst(firstNormal.Dot(thirdNormal) >= 0);
                    return true;
                }
                if (onSecond && (done || !HoldCoincidence(SecondRelation(), secondGap)))
                {
                    classification = CoincidentSecond(secondNormal.Dot(thirdProjectedNormal) >= 0);
                    return true;
                }
                held |= onFirst || onSecond;
            }
            if (done || allPlanes)
                break;
            oldAngles = angles;
            lastRoundStep = roundStep;
            (earlierGap, previousGap) = (previousGap, gap);
        }

        classification = zeroSector ?? (inside || lamina ? BrepRadialFaceClass.Inside : BrepRadialFaceClass.Outside);
        return true;

        RadialSupportRelation FirstRelation() => firstRelation ??= CompareRadialSupports(sectorSide.Face, firstPlane,
            candidateBody, candidateSide.Face, thirdPlane, cancellationToken);
        RadialSupportRelation SecondRelation() => secondRelation ??= CompareRadialSupports(neighborSide.Face, secondPlane,
            candidateBody, candidateSide.Face, thirdPlane, cancellationToken);
    }

    /// <summary>Classifies where a directed curve leaves a boundary edge relative to the selected radial sector.</summary>
    /// <param name="sectorUse">The first bounding occurrence in natural loop order.</param>
    /// <param name="sectorSide">The oriented side selecting the radial partner.</param>
    /// <param name="edgeParameter">The spatial parameter of the departure on the edge's interval.</param>
    /// <param name="curve">The outgoing curve.</param>
    /// <param name="curveInterval">The part of the curve to follow from the shared edge.</param>
    /// <param name="classification">The relative location on success.</param>
    /// <param name="reverseCurve">Whether departure is from the interval's upper end towards decreasing parameters.</param>
    /// <param name="forceInsideOutside">Whether a boundary coincidence must be reported as inside or outside.</param>
    /// <param name="cancellationToken">Cancels the step-off search.</param>
    /// <returns>True when the curve's projected departure and sector can be evaluated.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The occurrence belongs to another face or has no spatial edge.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A parameter, interval, ID, or occurrence index is invalid.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryClassifyCurveInRadialSector(BrepEdgeUseReference sectorUse, BrepFaceUse sectorSide, double edgeParameter,
        ICurve3d curve, ParameterInterval curveInterval, out BrepRadialCurveClass classification, bool reverseCurve = false,
        bool forceInsideOutside = false, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        var range = CurveGapQueries.ValidateInterval(curve, curveInterval, nameof(curveInterval));
        var (neighbor, neighborSide, edge, lamina) = ReadRadialSector(sectorUse, sectorSide);
        if (!double.IsFinite(edgeParameter) || edgeParameter < edge.Interval.Min || edgeParameter > edge.Interval.Max)
            throw new ArgumentOutOfRangeException(nameof(edgeParameter));
        cancellationToken.ThrowIfCancellationRequested();
        classification = default;
        if (neighbor is not { } partner)
            return false;

        var (previousGap, earlierGap, step) = (0d, 0d, 0d);
        var inside = false;
        for (var round = 0; round < RadialStepLimit; round++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!double.IsFinite(step) ||
                !TryGetEdgeUseBinormalStepOff(sectorUse, edgeParameter, sectorSide, step, out var first, cancellationToken: cancellationToken) ||
                !TryGetEdgeUseBinormalStepOff(partner, edgeParameter, neighborSide, step, out var second, cancellationToken: cancellationToken) ||
                !first.Tangent.TryNormalizeDirection(out var axis))
                return false;

            var (point, tangent) = ReadCurveDeparture(curve, range, step, reverseCurve);
            if (!TryReadSectorDirections(first.Binormal, ProjectAcross(axis, second.Binormal), ProjectAcross(axis, tangent),
                    out var a, out var b, out var c))
                return false;
            inside = IsDirectionInsideSector(c, a, first.FaceNormal, b);
            var angles = new SectorAngles(a.AngleTo(b), a.AngleTo(c), b.AngleTo(c));
            var nextRound = round + (angles.NeedsMoreSteps ? 1 : 0);
            if (lamina && angles.NeedsMoreSteps && angles.FirstToCandidate > StepAngle)
            {
                classification = BrepRadialCurveClass.Inside;
                return true;
            }

            var gap = Math.Min(first.Point.OffsetFrom(point).Length, second.Point.OffsetFrom(point).Length);
            var separated = nextRound > 2 && gap > edge.Tolerance;
            if (separated && lamina && angles.FirstToCandidate > NearParallel)
            {
                classification = BrepRadialCurveClass.Inside;
                return true;
            }
            if (nextRound > 2 && (StableSectorGap(gap, previousGap, earlierGap) ||
                Math.Min(angles.FirstToCandidate, angles.SecondToCandidate) < BinormalEffectiveZero))
            {
                if (forceInsideOutside)
                    break;
                if (angles.FirstToCandidate < angles.SecondToCandidate && angles.FirstToCandidate < CoincidentAngle)
                {
                    classification = BrepRadialCurveClass.CoincidentSector;
                    return true;
                }
                if (angles.SecondToCandidate < angles.FirstToCandidate && angles.SecondToCandidate < CoincidentAngle)
                {
                    classification = BrepRadialCurveClass.CoincidentRadial;
                    return true;
                }
            }

            if (!angles.NeedsMoreSteps || separated)
                break;
            step = round switch { 0 => edge.Tolerance, 1 => 2 * edge.Tolerance, _ => 4 * step };
            (earlierGap, previousGap) = (previousGap, gap);
        }
        classification = inside ? BrepRadialCurveClass.Inside : BrepRadialCurveClass.Outside;
        return true;
    }

    private static (Point3d Point, Vector3d Tangent) ReadCurveDeparture(ICurve3d curve, ParameterInterval range, double step, bool reverse)
    {
        var start = reverse ? range.Max : range.Min;
        var direction = reverse ? -1 : 1;
        var initial = ReadFirstCurveDerivative(curve, start, reverse ? SplineKnotSide.Left : SplineKnotSide.Right);
        if (step < BinormalEffectiveZero)
            return (initial.Point, initial.Derivative.Scale(direction));

        var parameter = start + direction * step / initial.Derivative.Length;
        var outside = 0;
        for (var i = 0; i < 30; i++)
        {
            var t = range.Clamp(parameter);
            var (point, tangent) = ReadFirstCurveDerivative(curve, t, t == range.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
            var distance = point.OffsetFrom(initial.Point).Length;
            if ((parameter != t && ++outside > 3) || Math.Abs(distance / step - 1) < step / 100 || i == 29 || tangent == default)
                return (point, tangent.Scale(direction));
            parameter = t + direction * (step - distance) / tangent.Length;
        }
        return (initial.Point, initial.Derivative.Scale(direction));
    }

    private static bool TryReadSectorDirections(Vector3d first, Vector3d second, Vector3d candidate,
        out Vector3d a, out Vector3d b, out Vector3d c)
    {
        var firstFound = first.TryNormalizeDirection(out a);
        var secondFound = second.TryNormalizeDirection(out b);
        var candidateFound = candidate.TryNormalizeDirection(out c);
        return firstFound && secondFound && candidateFound && candidate.Length >= BinormalEffectiveZero;
    }

    private static Vector3d ProjectAcross(Vector3d axis, Vector3d direction) => axis.Cross(direction).Cross(axis);

    private static bool StableSectorGap(double gap, double previous, double earlier)
    {
        var threshold = gap / 100 + BinormalEffectiveZero;
        return Math.Abs(gap - previous) < threshold && Math.Abs(gap - earlier) < threshold;
    }

    private static double NextFaceStep(int round, double tolerance, double step, double previous, double gapChange, bool hold)
    {
        if (round < 3)
            return round * tolerance;
        if (hold)
            return 3 * step;
        if (Math.Abs(gapChange) < BinormalEffectiveZero)
            return 2 * step;
        var next = tolerance * ((step - previous) / gapChange);
        return next < 0 ? 2 * step : Math.Clamp(next, step / 3, 3 * step);
    }

    // query/edge.rs::parting_step fits a parabola through the common edge and the
    // last two measurements, then picks its first rising intersection with the target gap.
    private static double NextNativeSweepFaceStep(int round, double tolerance, double step, double previousStep,
        double gap, double previousGap, bool hold)
    {
        if (round == 1)
            return tolerance;
        if (round == 2)
            return tolerance * 2;
        if (hold)
            return 3 * step;

        var change = gap - previousGap;
        if (change < BinormalEffectiveZero || !(step > 0 && previousStep > 0) || step == previousStep)
            return 2 * step;
        var b = (gap / step - previousGap / previousStep) / (step - previousStep);
        var a = previousGap / previousStep - b * previousStep;
        var topsOut = b < 0 && a > 0;
        var target = topsOut ? Math.Min(2 * tolerance, .5 * (tolerance - a * a / (4 * b))) : 2 * tolerance;
        var discriminant = a * a + 4 * b * target;
        var next = discriminant >= 0 && a + Math.Sqrt(discriminant) > 0
            ? 2 * target / (a + Math.Sqrt(discriminant)) : topsOut ? -a / (2 * b) : -1;
        if (next < 0)
            return 2 * step;
        if (next > 3 * step)
            return 3 * step;
        return next < step / 3 ? step / 3 : next;
    }

    private static BrepRadialFaceClass ClassWhenLeaving(SectorAngles angles, bool inside, Vector3d firstNormal, Vector3d secondNormal,
        Vector3d thirdNormal, Vector3d projectedNormal, Vector3d direction)
    {
        if (angles.OnFirst(CoincidentAngle))
            return CoincidentFirst(firstNormal.Dot(thirdNormal) >= 0);
        if (angles.OnSecond(CoincidentAngle))
            return CoincidentSecond(secondNormal.Dot(projectedNormal) >= 0);
        if (angles.Sweep < CoincidentAngle)
            return ZeroSector(direction.Dot(firstNormal) > 0);
        return inside ? BrepRadialFaceClass.Inside : BrepRadialFaceClass.Outside;
    }

    private static BrepRadialFaceClass CoincidentFirst(bool sameSense) => sameSense
        ? BrepRadialFaceClass.CoincidentSector : BrepRadialFaceClass.CoincidentSectorMate;
    private static BrepRadialFaceClass CoincidentSecond(bool sameSense) => sameSense
        ? BrepRadialFaceClass.CoincidentRadial : BrepRadialFaceClass.CoincidentRadialMate;
    private static BrepRadialFaceClass ZeroSector(bool firstSide) => firstSide
        ? BrepRadialFaceClass.ZeroSector : BrepRadialFaceClass.ZeroSectorMate;

    private readonly record struct SectorAngles(double Sweep, double FirstToCandidate, double SecondToCandidate)
    {
        public bool NeedsMoreSteps => Math.Min(Sweep, Math.Min(FirstToCandidate, SecondToCandidate)) < StepAngle;
        public bool OnFirst(double limit) => FirstToCandidate <= SecondToCandidate + BinormalEffectiveZero && FirstToCandidate < limit;
        public bool OnSecond(double limit) => SecondToCandidate <= FirstToCandidate + BinormalEffectiveZero && SecondToCandidate < limit;
    }

    private static bool HoldCoincidence(RadialSupportRelation relation, double gap) =>
        relation == RadialSupportRelation.Different || relation == RadialSupportRelation.DifferentKinds && gap > BinormalEffectiveZero;

    private RadialSupportRelation CompareRadialSupports(BrepFaceId first, Plane3d? firstPlane, Brep secondBody, BrepFaceId second,
        Plane3d? secondPlane, CancellationToken cancellationToken)
    {
        if (ReferenceEquals(this, secondBody) && first == second)
            return RadialSupportRelation.Same;
        if (firstPlane is { } a && secondPlane is { } b)
        {
            return FacePlanesSeparate(first, a, secondBody, second, b, cancellationToken)
                ? RadialSupportRelation.Different : RadialSupportRelation.Same;
        }
        var firstFace = GetFace(first);
        var secondFace = secondBody.GetFace(second);
        var firstKind = ReadSectorSupportKind(firstFace, firstPlane);
        var secondKind = ReadSectorSupportKind(secondFace, secondPlane);
        if (firstKind == RadialSupportKind.ProceduralBlend || secondKind == RadialSupportKind.ProceduralBlend)
            return firstKind == secondKind ? RadialSupportRelation.Same : RadialSupportRelation.DifferentKinds;
        if (firstKind != RadialSupportKind.Unclassified && secondKind != RadialSupportKind.Unclassified &&
            firstKind != secondKind &&
            (firstKind is RadialSupportKind.Plane or RadialSupportKind.Cone ||
             secondKind is RadialSupportKind.Plane or RadialSupportKind.Cone))
            return RadialSupportRelation.Different;
        if (firstKind is not (RadialSupportKind.Unclassified or RadialSupportKind.Plane) &&
            secondKind is not (RadialSupportKind.Unclassified or RadialSupportKind.Plane) &&
            firstFace.SurfaceLabel is { } firstLabel && secondFace.SurfaceLabel is { } secondLabel)
        {
            var tolerance = Math.Max(Tolerance, secondBody.Tolerance);
            var region = GetFaceBounds(first, modelTolerance: Tolerance)
                .Union(secondBody.GetFaceBounds(second, modelTolerance: secondBody.Tolerance));
            if (region.IsValid && region.IsBounded && region.IsDefined && region.Size.IsFinite &&
                AnalyticSurfaceComparison.TryAreCoincident(firstLabel, secondLabel, region, tolerance, out var same, cancellationToken))
                return same ? RadialSupportRelation.Same : RadialSupportRelation.Different;
        }
        return firstKind == secondKind ? RadialSupportRelation.Same : RadialSupportRelation.DifferentKinds;
    }

    private static Plane3d? ReadSectorPlane(BrepFace face) =>
        face.ProceduralBlend is null && face.Surface.IsPlanar(out var plane, out _) ? plane : null;

    private static RadialSupportKind ReadSectorSupportKind(BrepFace face, Plane3d? plane) =>
        plane.HasValue ? RadialSupportKind.Plane : face.ProceduralBlend is not null ? RadialSupportKind.ProceduralBlend : face.SurfaceLabel switch
    {
        CylinderFaceLabel or ConeFaceLabel => RadialSupportKind.Cone,
        SphereFaceLabel => RadialSupportKind.Sphere,
        TorusFaceLabel => RadialSupportKind.Torus,
        _ => RadialSupportKind.Unclassified,
    };

    private enum RadialSupportRelation { Same, Different, DifferentKinds }
    private enum RadialSupportKind { Unclassified, Plane, Cone, Sphere, Torus, ProceduralBlend }
}
