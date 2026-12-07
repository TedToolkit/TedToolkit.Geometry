// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the isolated-contact and coincidence paths of SmCurve::GlobalCurveIntersect in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>An isolated contact between two bounded splines.</summary>
/// <param name="FirstParameter">The parameter on the first spline.</param>
/// <param name="SecondParameter">The parameter on the second spline.</param>
/// <param name="FirstSide">The evaluation side on the first spline.</param>
/// <param name="SecondSide">The evaluation side on the second spline.</param>
/// <param name="FirstPoint">The point on the first spline.</param>
/// <param name="SecondPoint">The point on the second spline.</param>
/// <param name="Distance">The model-space gap between the two points.</param>
/// <param name="Contact">The local tangent and separation classification.</param>
public readonly record struct SplineCurveIntersection(double FirstParameter, double SecondParameter,
    SplineKnotSide FirstSide, SplineKnotSide SecondSide, Point3d FirstPoint, Point3d SecondPoint,
    double Distance, CurveIntersectionContact Contact);

/// <summary>A coincidence interval with paired endpoints on two spline traces.</summary>
/// <param name="FirstParameters">The interval on the first spline in increasing parameter order.</param>
/// <param name="SecondStartParameter">The parameter on the second spline at the start of the first interval.</param>
/// <param name="SecondEndParameter">The parameter on the second spline at the end of the first interval.</param>
/// <param name="Distance">The constant straight separation, a control-hull gap bound, or the largest gap at curved verification samples.</param>
public readonly record struct SplineCurveOverlap(ParameterInterval FirstParameters, double SecondStartParameter,
    double SecondEndParameter, double Distance);

/// <summary>The isolated contacts and overlap intervals found by a bounded spline-pair search.</summary>
/// <param name="Points">The isolated contacts in parameter order.</param>
/// <param name="LinearOverlaps">The straight overlap spans in first-parameter order.</param>
public sealed record SplineCurveIntersections(SplineCurveIntersection[] Points, SplineCurveOverlap[] LinearOverlaps)
{
    /// <summary>Gets the curved overlap intervals in first-parameter order.</summary>
    public SplineCurveOverlap[] CurvedOverlaps { get; init; } = [];
}

public sealed partial class BSplineCurve
{
    /// <summary>Finds isolated spline contacts and coincidence intervals within tolerance.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="tolerance">A finite nonnegative model-space gap tolerance. A coordinate roundoff floor applies.</param>
    /// <param name="interval">A closed interval within the first active domain, or null for the entire domain.</param>
    /// <param name="otherInterval">A closed interval within the second active domain, or null for the entire domain.</param>
    /// <returns>Contacts and overlap intervals in the original parameterizations.</returns>
    /// <remarks>Evaluations at full positional breaks retain their side. Straight coincidence is span-wise.
    /// Curved coincidence begins with paired span endpoints and joins continuous intervals with matching traversal.
    /// A contact may be reported at a query endpoint when the intervening paired path stays within tolerance.</remarks>
    /// <exception cref="ArgumentNullException">The second spline is null.</exception>
    /// <exception cref="ArgumentException">The two operands are the same instance and the search intervals overlap.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance or interval is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or subdivision cannot be evaluated within double precision.</exception>
    public SplineCurveIntersections IntersectCurve(BSplineCurve other, double tolerance = 1e-8,
        ParameterInterval? interval = null, ParameterInterval? otherInterval = null)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var firstDomain = ValidatePairInterval(this, interval, nameof(interval));
        var secondDomain = ValidatePairInterval(other, otherInterval, nameof(otherInterval));
        if (ReferenceEquals(this, other) && firstDomain.TryIntersect(secondDomain, out _))
            throw new ArgumentException("Overlapping intervals of one spline require a self-intersection query.", nameof(other));

        return IntersectTrees(other, tolerance, CreateIntersectionTree(firstDomain), other.CreateIntersectionTree(secondDomain),
            endpointRanges: (firstDomain, secondDomain));
    }

    private SplineCurveIntersections IntersectTrees(BSplineCurve other, double tolerance,
        SpatialTree<IntersectionSpan> first, SpatialTree<IntersectionSpan> second, bool overlapsOnly = false,
        (ParameterInterval First, ParameterInterval Second)? endpointRanges = null)
    {
        var candidates = new List<IntersectionCandidate>();
        var overlaps = new List<SplineCurveOverlap>();
        var curved = new List<SplineCurveOverlap>();
        var worldScale = Math.Max(first.Root!.Bounds.MaximumMagnitude, second.Root!.Bounds.MaximumMagnitude);
        var cushion = 12 * PointQueryRoundoff * worldScale;
        var searchLimit = Math.Max(tolerance, cushion);
        var remaining = 200_000;
        var isSelfSearch = ReferenceEquals(first, second);
        new GlobalSolver<IntersectionSpan>().Traverse([first, second], new(GlobalSearchMode.Intersect, searchLimit),
            (branch, _) =>
            {
                var a = branch[0].Data!;
                var b = branch[1].Data!;
                if (isSelfSearch && (a.Domain.Max > b.Domain.Min || HasContinuousAcutePath(a, b)))
                    return default;
                var localScale = Math.Max(branch[0].Bounds.MaximumMagnitude, branch[1].Bounds.MaximumMagnitude);
                var localRoundoff = 12 * PointQueryRoundoff * localScale;
                SearchSpanPair(a, b, Math.Max(tolerance, localRoundoff), localRoundoff,
                    candidates, overlaps, curved, ref remaining, overlapsOnly);
                return default;
            });
        var hits = candidates
            .Where(candidate => !overlaps.Any(range => ContainsHit(range, candidate.Hit)) &&
                !curved.Any(range => ContainsHit(range, candidate.Hit) || AtCurvedEndpoint(range, candidate)))
            .Select(candidate => candidate.Hit)
            .OrderBy(hit => hit.FirstParameter).ThenBy(hit => hit.SecondParameter)
            .ToArray();
        if (hits.Length != 0 && endpointRanges is { } bounds && !ReferenceEquals(this, other))
        {
            var clippedTangencies = new List<SplineCurveOverlap>();
            hits = MoveContactsToCurveEnds(other, bounds.First, bounds.Second, hits, [.. overlaps, .. curved], tolerance, clippedTangencies);
            if (clippedTangencies.Count != 0)
            {
                hits = hits.Where(hit => !clippedTangencies.Any(range => ContainsHit(range, hit))).ToArray();
                curved.AddRange(clippedTangencies);
            }
        }
        overlaps.Sort(static (a, b) => a.FirstParameters.Min.CompareTo(b.FirstParameters.Min));
        // Keep block-level correspondence when filtering point pairs. Joining intervals
        // expands the parameter rectangle and can hide a distinct contact at a closed seam.
        return new(hits, overlaps.ToArray())
        {
            CurvedOverlaps = overlapsOnly ? curved.ToArray() : JoinContinuousOverlaps(curved, this, other),
        };

        bool ContainsHit(SplineCurveOverlap overlap, SplineCurveIntersection hit) =>
            Covers(this, overlap.FirstParameters, hit.FirstParameter, hit.FirstPoint) &&
            Covers(other, new(overlap.SecondStartParameter, overlap.SecondEndParameter), hit.SecondParameter, hit.SecondPoint);

        // A tangential departure can round to zero gap just outside an exact shared span.
        // Compare both parameters and positions to the same paired end at the candidate's resolution.
        bool AtCurvedEndpoint(SplineCurveOverlap overlap, IntersectionCandidate candidate)
        {
            var hit = candidate.Hit;
            if (hit.Contact.Kind == CurveIntersectionContactKind.Crossing || !SamePosition(hit.FirstPoint, hit.SecondPoint))
                return false;
            var reversed = overlap.SecondStartParameter > overlap.SecondEndParameter;
            return AtPair(overlap.FirstParameters.Min, overlap.SecondStartParameter, SplineKnotSide.Right,
                       reversed ? SplineKnotSide.Left : SplineKnotSide.Right) ||
                   AtPair(overlap.FirstParameters.Max, overlap.SecondEndParameter, SplineKnotSide.Left,
                       reversed ? SplineKnotSide.Right : SplineKnotSide.Left);

            bool AtPair(double u, double v, SplineKnotSide firstSide, SplineKnotSide secondSide)
            {
                if (Math.Abs(u - hit.FirstParameter) > candidate.FirstResolution ||
                    Math.Abs(v - hit.SecondParameter) > candidate.SecondResolution)
                    return false;
                var a = Evaluate(u, firstSide);
                var b = other.Evaluate(v, secondSide);
                return SamePosition(a, b) &&
                    MatchesTrace(u, firstSide, a, hit.FirstParameter, hit.FirstSide, hit.FirstPoint) &&
                    MatchesTrace(v, secondSide, b, hit.SecondParameter, hit.SecondSide, hit.SecondPoint);
            }

            bool MatchesTrace(double end, SplineKnotSide endSide, Point3d position,
                double parameter, SplineKnotSide side, Point3d point) =>
                parameter == end && side != endSide ? SamePosition(position, point) :
                    position.OffsetFrom(point).Length <= candidate.SpatialResolution;
        }

        static bool Covers(BSplineCurve curve, ParameterInterval domain, double parameter, Point3d point)
        {
            var resolution = 128 * PointQueryRoundoff * Math.Max(domain.Length, Math.Abs(parameter));
            if (!domain.Contains(parameter, resolution))
                return false;
            if (Math.Abs(parameter - domain.Min) <= resolution)
                return SamePosition(curve.Evaluate(domain.Min, SplineKnotSide.Right), point);
            if (Math.Abs(parameter - domain.Max) <= resolution)
                return SamePosition(curve.Evaluate(domain.Max, SplineKnotSide.Left), point);
            return true;
        }

        static bool SamePosition(Point3d a, Point3d b) =>
            a.OffsetFrom(b).Length <= 32 * PointQueryRoundoff * Math.Max(a.MaximumMagnitude, b.MaximumMagnitude);
    }

    private static ParameterInterval ValidatePairInterval(BSplineCurve curve, ParameterInterval? interval, string name)
    {
        var domain = interval ?? new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!(curve.DomainStart <= domain.Min && domain.Min <= domain.Max && domain.Max <= curve.DomainEnd &&
              double.IsFinite(domain.Length)))
            throw new ArgumentOutOfRangeException(name, "The interval must have finite width within the active domain.");
        return domain;
    }

    private SpatialTree<IntersectionSpan> CreateIntersectionTree(ParameterInterval interval, bool partitionForSelfSearch = false,
        bool partitionLinearTurns = false)
    {
        var leaves = new List<SpatialTreeNode<IntersectionSpan>>();
        IntersectionSpan? previous = null;
        if (interval.Length == 0)
        {
            var side = interval.Max == DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            var point = Evaluate(interval.Min, side);
            Add(new BSplineCurve(1, [point, point], [0, 0, 1, 1]), interval, side);
        }
        else
        {
            var refined = RefinePointQuerySpans(interval);
            var knots = new double[2 * (Degree + 1)];
            knots.AsSpan(Degree + 1).Fill(1);
            for (var i = Degree; i < refined._controlPoints.Length; i++)
            {
                var lower = refined._knots[i];
                var upper = refined._knots[i + 1];
                if (lower == upper)
                    continue;
                var points = refined.ControlPoints.Slice(i - Degree, Degree + 1);
                var weights = refined.Weights.IsEmpty ? [] : refined.Weights.Slice(i - Degree, Degree + 1);
                var curve = new BSplineCurve(Degree, points, knots, weights);
                var domain = new ParameterInterval(lower, upper);
                if (partitionForSelfSearch || partitionLinearTurns && HasCollinearControls(points))
                {
                    foreach (var (piece, pieceDomain) in PartitionSelfSearchSpan(curve, domain))
                        Add(piece, pieceDomain, SplineKnotSide.Right);
                }
                else
                    Add(curve, domain, SplineKnotSide.Right);
            }
        }
        return SpatialTree<IntersectionSpan>.FromHierarchy(Tree(0, leaves.Count));

        void Add(BSplineCurve curve, ParameterInterval domain, SplineKnotSide pointSide)
        {
            var span = new IntersectionSpan(this, curve, domain, interval, pointSide);
            if (previous is not null)
            {
                previous.Next = span;
                span.Previous = previous;
            }
            previous = span;
            leaves.Add(new(span.Hull.Bounds, span));
        }

        SpatialTreeNode<IntersectionSpan> Tree(int start, int count)
        {
            if (count == 1)
                return leaves[start];
            var split = count / 2;
            return SpatialTreeNode<IntersectionSpan>.Join(Tree(start, split), Tree(start + split, count - split));
        }
    }

    private static bool HasCollinearControls(ReadOnlySpan<Point3d> points)
    {
        if (points.Length <= 2)
            return false;
        var axis = default(Vector3d);
        foreach (var point in points[1..])
        {
            var offset = point.OffsetFrom(points[0]);
            if (offset.Length > axis.Length)
                axis = offset;
        }
        if (!axis.TryNormalizeDirection(out var unit))
            return false;
        var floor = 16 * PointQueryRoundoff * axis.Length;
        foreach (var point in points[1..])
            if (point.OffsetFrom(points[0]).Cross(unit).Length > floor)
                return false;
        return true;
    }

    private static void SearchSpanPair(IntersectionSpan first, IntersectionSpan second, double limit, double roundoff,
        List<IntersectionCandidate> hits, List<SplineCurveOverlap> overlaps, List<SplineCurveOverlap> curved,
        ref int remaining, bool overlapsOnly = false)
    {
        if (first.IsConstantRange || second.IsConstantRange)
            return;
        var sameCurve = ReferenceEquals(first.Source, second.Source);
        var solver = new IntersectionPairSolver(first, second, limit, roundoff, hits);
        if (first.IsPoint || second.IsPoint)
        {
            if (!overlapsOnly)
                solver.SolveFixedParameter(first.IsPoint, 0);
            return;
        }
        if (first.Hull.IsLinear && second.Hull.IsLinear)
        {
            var chord = ClosestChords(first.Hull, second.Hull);
            if (chord.Distance <= limit)
            {
                if (chord.IsRange && TryReadLinearOverlap(first, second, chord.Distance, roundoff, out var overlap))
                    overlaps.Add(overlap);
                else if (!overlapsOnly)
                    solver.Add(first.Hull.FromChord(chord.First), second.Hull.FromChord(chord.Second));
            }
            return;
        }
        if (TryMatchBezierControls(first.Hull.Curve, second.Hull.Curve, limit, out var full))
        {
            curved.Add(full.ToSource(first, second));
            return;
        }

        var anchors = new List<(double First, double Second)>(4);
        solver.SolveFixedParameter(firstFixed: true, 0, anchors);
        solver.SolveFixedParameter(firstFixed: true, 1, anchors);
        solver.SolveFixedParameter(firstFixed: false, 0, anchors);
        solver.SolveFixedParameter(firstFixed: false, 1, anchors);
        var paired = FindCurvedOverlaps(first.Hull, second.Hull, anchors, limit, roundoff);
        foreach (var range in paired)
            curved.Add(range.ToSource(first, second));
        if (overlapsOnly)
            return;
        if (first.Hull.IsLinear || second.Hull.IsLinear)
        {
            solver.SolveAgainstLine(first.Hull.IsLinear);
            return;
        }
        var pending = new Stack<(IntersectionHull First, IntersectionHull Second)>();
        AddUncoveredCells(first.Hull, second.Hull, paired, pending);
        while (pending.TryPop(out var pair))
        {
            if (--remaining < 0)
                throw new ArithmeticException("The isolated intersection subdivision budget was exhausted.");
            var (a, b) = pair;
            if (a.Bounds.IsDisjointFrom(b.Bounds, limit + roundoff))
                continue;
            var chord = ClosestChords(a, b);
            if (chord.Distance - a.Deviation - b.Deviation > limit + roundoff)
                continue;
            if (sameCurve && (HasFixedDistanceSlope(a, b, roundoff) || HasFixedDistanceSlope(b, a, roundoff)))
                continue;

            // A common sign for every projected edge cross product excludes a second exact crossing.
            var transverse = HaveTransverseCones(a, b);
            var resolvedFirst = a.IsLinear || a.Domain.Length <= 1d / (128 * a.Curve.Degree);
            var resolvedSecond = b.IsLinear || b.Domain.Length <= 1d / (128 * b.Curve.Degree);
            var terminal = resolvedFirst && resolvedSecond;
            var flat = a.Deviation + b.Deviation <= Math.Max(limit / 32, roundoff);
            if (transverse || terminal)
            {
                var found = solver.Solve(a, b, a.FromChord(chord.First), b.FromChord(chord.Second));
                if (found && transverse && (flat || solver.LastDistance <= roundoff))
                    continue;
                if (terminal)
                {
                    if (!transverse)
                    {
                        solver.SolveTangentNeighborhood(a, b);
                        solver.Solve(a, b, a.Domain.Evaluate(.2), b.Domain.Evaluate(.2));
                        solver.Solve(a, b, a.Domain.Evaluate(.8), b.Domain.Evaluate(.8));
                        solver.Solve(a, b, a.Domain.Evaluate(.2), b.Domain.Evaluate(.8));
                        solver.Solve(a, b, a.Domain.Evaluate(.8), b.Domain.Evaluate(.2));
                    }
                    continue;
                }
            }

            if (!resolvedFirst && (resolvedSecond || a.Rank >= b.Rank))
            {
                var (left, right) = a.Bisect();
                pending.Push((right, b));
                pending.Push((left, b));
            }
            else
            {
                var (left, right) = b.Bisect();
                pending.Push((a, right));
                pending.Push((a, left));
            }
        }
    }

    private static bool HaveTransverseCones(IntersectionHull a, IntersectionHull b)
    {
        if (!a.Chord.TryNormalizeDirection(out var x) || !b.Chord.TryNormalizeDirection(out var y) ||
            !x.Cross(y).TryNormalizeDirection(out var normal))
            return false;
        var first = a.Curve.ControlPoints;
        var second = b.Curve.ControlPoints;
        for (var i = 1; i < first.Length; i++)
        {
            if (!first[i].OffsetFrom(first[i - 1]).TryNormalizeDirection(out x))
                continue;
            for (var j = 1; j < second.Length; j++)
            {
                if (second[j].OffsetFrom(second[j - 1]).TryNormalizeDirection(out y) &&
                    x.Cross(y).Dot(normal) <= 64 * PointQueryRoundoff)
                    return false;
            }
        }
        return true;
    }

}
