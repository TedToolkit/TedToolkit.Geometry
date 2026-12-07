// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SM_SO_PROJECTED_INTERSECT in SmCurve::GlobalCurveSolve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Describes how the source parameters correspond over a projected overlap.</summary>
public enum ProjectedCurveOverlapKind
{
    /// <summary>The parameter pairs follow a shared straight trace.</summary>
    Linear,
    /// <summary>The parameter pairs follow a shared curved trace.</summary>
    Curved,
    /// <summary>The parameter intervals describe spans meeting at a projected point.</summary>
    CollapsedPoint,
}

/// <summary>An isolated projected contact with its original spatial witness.</summary>
/// <param name="Witness">Both spatial points, their source parameters, and their knot sides.</param>
/// <param name="ProjectedGap">The distance between the projected points.</param>
/// <param name="Contact">The classification and numerical gap properties of the projected traces.</param>
public readonly record struct ProjectedCurveIntersection(CurvePairWitness Witness, double ProjectedGap,
    CurveIntersectionContact Contact);

/// <summary>A bounded family of projected contacts with endpoints in the original spatial curves.</summary>
/// <param name="Start">The first paired endpoint or the lower bounds of a collapsed contact.</param>
/// <param name="End">The final paired endpoint or the upper bounds of a collapsed contact.</param>
/// <param name="ProjectedGap">The projected gap bound or the largest gap at the verification samples.</param>
/// <param name="Kind">Whether the correspondence is straight, curved, or collapsed.</param>
public readonly record struct ProjectedCurveOverlap(CurvePairWitness Start, CurvePairWitness End, double ProjectedGap,
    ProjectedCurveOverlapKind Kind)
{
    /// <summary>Gets the first curve's contact interval.</summary>
    public ParameterInterval FirstParameters => new(Start.FirstParameter, End.FirstParameter);
    /// <summary>Gets the second curve's contact interval in ascending parameter order.</summary>
    public ParameterInterval SecondParameters => new(Start.SecondParameter, End.SecondParameter);
}

/// <summary>The isolated contacts and overlap intervals of a projected spline search.</summary>
/// <param name="Points">The isolated contacts ordered by their source parameters.</param>
/// <param name="Overlaps">The overlaps ordered by their first and then their second start parameters.</param>
/// <param name="IsSelfIntersection">Whether only pairs with strictly increasing source parameters belong to the result.</param>
/// <remarks>For a collapsed overlap, the intervals define a Cartesian product, subject to the self-intersection order.</remarks>
public sealed record ProjectedCurveIntersections(ProjectedCurveIntersection[] Points, ProjectedCurveOverlap[] Overlaps,
    bool IsSelfIntersection = false);

public sealed partial class BSplineCurve
{
    /// <summary>Finds isolated contacts and overlaps between two splines in an orthogonal, rotated-plane, or perspective projection.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="projection">A parallel, rotated, or perspective plane.</param>
    /// <param name="tolerance">A finite nonnegative gap tolerance in projection-plane units.</param>
    /// <param name="interval">A closed interval of this spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval of the second spline, or null for its natural domain.</param>
    /// <returns>Projected contact data and original spatial witnesses.</returns>
    /// <remarks>
    /// Distinct spatial limits at a full knot are preserved. A span that projects to a point contributes its parameter interval.
    /// For perspective projection, every included span and its endpoints must have a finite projection.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentException">The projection is invalid or the same spline is used with overlapping intervals.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or an interval is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or subdivision cannot be resolved within double precision.</exception>
    public ProjectedCurveIntersections IntersectProjectedCurve(BSplineCurve other, PlaneProjection3d projection,
        double tolerance = 1e-8, ParameterInterval? interval = null, ParameterInterval? otherInterval = null)
    {
        ArgumentNullException.ThrowIfNull(other);
        var firstDomain = ValidatePairInterval(this, interval, nameof(interval));
        var secondDomain = ValidatePairInterval(other, otherInterval, nameof(otherInterval));
        if (ReferenceEquals(this, other) && firstDomain.TryIntersect(secondDomain, out _))
            throw new ArgumentException("Overlapping intervals of one spline require a projected self-intersection query.", nameof(other));
        return IntersectProjectedPair(other, projection, tolerance, firstDomain, secondDomain, self: false);
    }

    /// <summary>Finds contacts between distinct traversals of this spline in an orthogonal, rotated-plane, or perspective projection.</summary>
    /// <param name="projection">A parallel, rotated, or perspective plane.</param>
    /// <param name="tolerance">A finite nonnegative gap tolerance in projection-plane units.</param>
    /// <param name="interval">A closed interval within the active domain, or null for the entire spline.</param>
    /// <returns>Contacts from earlier to later source parameters, including collapsed self-contact intervals.</returns>
    /// <remarks>
    /// A point-sized interval has no self-contact. A closed seam can contribute its two distinct parameters.
    /// For perspective projection, every included span and its endpoints must have a finite projection.
    /// </remarks>
    /// <exception cref="ArgumentException">The projection is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or interval is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or subdivision cannot be resolved within double precision.</exception>
    public ProjectedCurveIntersections IntersectProjectedSelf(PlaneProjection3d projection, double tolerance = 1e-8,
        ParameterInterval? interval = null)
    {
        var domain = ValidatePairInterval(this, interval, nameof(interval));
        return IntersectProjectedPair(this, projection, tolerance, domain, domain, self: true);
    }

    private ProjectedCurveIntersections IntersectProjectedPair(BSplineCurve other, PlaneProjection3d projection, double tolerance,
        ParameterInterval firstDomain, ParameterInterval secondDomain, bool self)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (projection.Kind == PlaneProjection3d.ProjectionKind.Perspective)
            return IntersectPerspectivePair(other, projection, tolerance, firstDomain, secondDomain, self);
        // SM_PT_ROTATION preserves the two signed components in the supplied plane.
        var normal = projection.Kind == PlaneProjection3d.ProjectionKind.Rotation
            ? GetRotatedPlaneNormal(projection)
            : GetPointQueryNormal(projection);
        var metric = new PointQueryMetric(default, normal);
        if (self && firstDomain.Length == 0)
            return new([], [], true);
        var (a, b, scale) = ProjectCurvePair(this, other, Evaluate(firstDomain.Min), metric);
        var normalizedTolerance = Math.Min(4, tolerance / scale);
        return new ProjectedIntersectionSearch(this, other, metric, scale, normalizedTolerance, self).Run(a, b, firstDomain, secondDomain);
    }

    private static Vector3d GetRotatedPlaneNormal(PlaneProjection3d projection)
    {
        var axis = projection.Axis;
        var direction = projection.Auxiliary;
        if (!projection.Origin.IsFinite || !axis.IsFinite || !direction.IsFinite ||
            Math.Abs(axis.LengthSquared - 1) > Line3d.EffectiveZero ||
            Math.Abs(direction.LengthSquared - 1) > Line3d.EffectiveZero ||
            Math.Abs(axis.Dot(direction)) > Line3d.EffectiveZero ||
            !axis.Cross(direction).TryNormalizeDirection(out var normal))
            throw new ArgumentException("A rotated projection requires a finite origin and perpendicular unit directions.", nameof(projection));
        return normal;
    }

    private sealed class ProjectedIntersectionSearch(BSplineCurve originalA, BSplineCurve originalB, PointQueryMetric metric,
        double scale, double tolerance, bool self, bool measureInImage = false)
    {
        private const double Roundoff = 96 * PointQueryRoundoff;
        private readonly double _limit = Math.Max(Roundoff, tolerance);
        private readonly List<ProjectedCandidate> _points = [];
        private readonly List<ProjectedCurveOverlap> _ranges = [];
        private readonly List<IntersectionCandidate> _pairPoints = [];
        private readonly List<SplineCurveOverlap> _linear = [];
        private readonly List<SplineCurveOverlap> _curved = [];
        private double _uResolution;
        private double _vResolution;
        private int _remaining = 200_000;
        private BSplineCurve _imageA = null!;
        private BSplineCurve _imageB = null!;

        private readonly record struct ProjectedCandidate(ProjectedCurveIntersection Hit, double UResolution, double VResolution,
            double SpatialResolution, int Preference);

        public ProjectedCurveIntersections Run(BSplineCurve a, BSplineCurve b, ParameterInterval first, ParameterInterval second)
        {
            _imageA = a;
            _imageB = b;
            _uResolution = 512 * PointQueryRoundoff * first.Length;
            _vResolution = 512 * PointQueryRoundoff * second.Length;
            var treeA = self ? a.CreateIntersectionTree(first, partitionForSelfSearch: true) : CreateBoundedPairTree(a, first);
            var treeB = self ? treeA : CreateBoundedPairTree(b, second);
            new GlobalSolver<IntersectionSpan>().Traverse([treeA, treeB], new(GlobalSearchMode.Intersect, _limit),
                (branch, _) =>
                {
                    SearchPair(branch[0].Data!, branch[1].Data!);
                    return default;
                });
            var points = _points.Select(candidate => candidate.Hit).Where(hit => !_ranges.Any(range => Covers(range, hit.Witness)))
                .OrderBy(hit => hit.Witness.FirstParameter).ThenBy(hit => hit.Witness.SecondParameter)
                .ThenBy(hit => hit.Witness.FirstSide).ThenBy(hit => hit.Witness.SecondSide).ToArray();
            return new(points, JoinCurvedRanges(), self);
        }

        private void SearchPair(IntersectionSpan a, IntersectionSpan b)
        {
            var flatA = a.IsPoint || a.IsConstantRange;
            var flatB = b.IsPoint || b.IsConstantRange;
            if (self && !(ReferenceEquals(a, b) && a.IsConstantRange) &&
                (a.Domain.Max > b.Domain.Min || !flatA && !flatB && HasContinuousAcutePath(a, b)))
                return;
            if (flatA || flatB)
            {
                SearchCollapsed(a, b, flatA, flatB);
                return;
            }
            if (TryReadProjectedLinearOverlap(a, b, _limit, Roundoff, out var parallel))
            {
                AddRange(a, b, parallel, ProjectedCurveOverlapKind.Linear);
                return;
            }
            _pairPoints.Clear();
            _linear.Clear();
            _curved.Clear();
            SearchSpanPair(a, b, _limit, Roundoff, _pairPoints, _linear, _curved, ref _remaining);
            foreach (var candidate in _pairPoints)
            {
                var point = candidate.Hit;
                var pair = new CurvePairWitness(point.FirstParameter, point.SecondParameter, point.FirstSide, point.SecondSide,
                    originalA.Evaluate(point.FirstParameter, point.FirstSide), originalB.Evaluate(point.SecondParameter, point.SecondSide));
                AddPoint(pair, point.Contact, candidate.FirstResolution, candidate.SecondResolution,
                    candidate.SpatialResolution * scale, candidate.Preference);
            }
            foreach (var range in _linear)
                AddRange(a, b, range, ProjectedCurveOverlapKind.Linear);
            foreach (var range in _curved)
                AddRange(a, b, range, ProjectedCurveOverlapKind.Curved);
        }

        private void SearchCollapsed(IntersectionSpan a, IntersectionSpan b, bool flatA, bool flatB)
        {
            if (flatA && flatB)
            {
                var gap = a.Hull.Start.OffsetFrom(b.Hull.Start).Length;
                if (gap <= _limit)
                    Add(a.Hull.Domain, b.Hull.Domain, gap);
                return;
            }
            var fixedSpan = flatA ? a : b;
            var freeSpan = flatA ? b : a;
            var options = new CurvePointSearchOptions(CurvePointQuery.Intersect, DistanceTolerance: _limit);
            foreach (var contact in freeSpan.Hull.Curve.SolvePointInSpans(fixedSpan.Hull.Start, options, freeSpan.Hull.Domain))
                Add(flatA ? a.Hull.Domain : contact.Parameters, flatA ? contact.Parameters : b.Hull.Domain, contact.Distance);

            void Add(ParameterInterval u, ParameterInterval v, double gap)
            {
                var start = ReadCurvePairWitness(originalA, originalB, a, b, u.Min, v.Min);
                var end = ReadCurvePairWitness(originalA, originalB, a, b, u.Max, v.Max);
                if (start.FirstParameter == end.FirstParameter && start.SecondParameter == end.SecondParameter)
                {
                    var x = CurvePairExtremumSearch.Jet(a, u.Min);
                    var y = CurvePairExtremumSearch.Jet(b, v.Min);
                    if (!CurveIntersectionContact.TryClassify(x, y, _limit, out var contact))
                        throw new ArithmeticException("The collapsed projected contact cannot be classified.");
                    AddPoint(start, contact, _uResolution, _vResolution, Roundoff * scale, 0);
                }
                else
                    AddRange(start, end, gap, ProjectedCurveOverlapKind.CollapsedPoint);
            }
        }

        private void AddRange(IntersectionSpan a, IntersectionSpan b, SplineCurveOverlap range, ProjectedCurveOverlapKind kind)
        {
            var start = ReadCurvePairWitness(originalA, originalB, a, b, Local(a, range.FirstParameters.Min), Local(b, range.SecondStartParameter));
            var end = ReadCurvePairWitness(originalA, originalB, a, b, Local(a, range.FirstParameters.Max), Local(b, range.SecondEndParameter));
            AddRange(start, end, range.Distance, kind);

            static double Local(IntersectionSpan span, double value) =>
                value == span.Domain.Max ? 1 : Math.Clamp((value - span.Domain.Min) / span.Domain.Length, 0, 1);
        }

        private void AddRange(CurvePairWitness start, CurvePairWitness end, double gap, ProjectedCurveOverlapKind kind)
        {
            var separation = Math.Max(gap * scale, Math.Max(ProjectedGap(start), ProjectedGap(end)));
            if (!double.IsFinite(separation))
                throw new ArithmeticException("The projected overlap gap exceeds the finite coordinate range.");
            if (!_ranges.Any(previous => previous.Kind == kind && SamePair(previous.Start, start) && SamePair(previous.End, end)))
                _ranges.Add(new(start, end, separation, kind));
        }

        private void AddPoint(CurvePairWitness witness, CurveIntersectionContact contact, double resolutionA, double resolutionB,
            double spatialResolution, int preference)
        {
            if (self && witness.FirstParameter >= witness.SecondParameter)
                return;
            var next = new ProjectedCandidate(new(witness, ProjectedGap(witness), contact),
                resolutionA, resolutionB, spatialResolution, preference);
            for (var i = 0; i < _points.Count; i++)
            {
                var previous = _points[i];
                var oldWitness = previous.Hit.Witness;
                if (Math.Abs(witness.FirstParameter - oldWitness.FirstParameter) > Math.Max(resolutionA, previous.UResolution) ||
                    Math.Abs(witness.SecondParameter - oldWitness.SecondParameter) > Math.Max(resolutionB, previous.VResolution) ||
                    !SameKnotSide(witness.FirstParameter, witness.FirstSide, oldWitness.FirstParameter, oldWitness.FirstSide, originalA) ||
                    !SameKnotSide(witness.SecondParameter, witness.SecondSide, oldWitness.SecondParameter, oldWitness.SecondSide, originalB))
                    continue;
                var gap = measureInImage
                    ? Math.Max(ImagePoint(witness, true).OffsetFrom(ImagePoint(oldWitness, true)).Length,
                        ImagePoint(witness, false).OffsetFrom(ImagePoint(oldWitness, false)).Length) * scale
                    : Math.Max(metric.Between(witness.FirstPoint, oldWitness.FirstPoint).Length,
                        metric.Between(witness.SecondPoint, oldWitness.SecondPoint).Length);
                if (gap > Math.Max(spatialResolution, previous.SpatialResolution))
                    continue;
                if (preference > previous.Preference || preference == previous.Preference && next.Hit.ProjectedGap < previous.Hit.ProjectedGap)
                    _points[i] = next;
                return;
            }
            _points.Add(next);
        }

        private double ProjectedGap(CurvePairWitness witness)
        {
            var gap = measureInImage
                ? ImagePoint(witness, true).OffsetFrom(ImagePoint(witness, false)).Length * scale
                : metric.Between(witness.FirstPoint, witness.SecondPoint).Length;
            if (!double.IsFinite(gap))
                throw new ArithmeticException("The projected contact gap exceeds the finite coordinate range.");
            return gap;
        }

        private Point3d ImagePoint(CurvePairWitness witness, bool first) => first
            ? _imageA.Evaluate(witness.FirstParameter, witness.FirstSide)
            : _imageB.Evaluate(witness.SecondParameter, witness.SecondSide);

        private bool SamePair(CurvePairWitness a, CurvePairWitness b) =>
            Math.Abs(a.FirstParameter - b.FirstParameter) <= _uResolution &&
            Math.Abs(a.SecondParameter - b.SecondParameter) <= _vResolution &&
            SameKnotSide(a.FirstParameter, a.FirstSide, b.FirstParameter, b.FirstSide, originalA) &&
            SameKnotSide(a.SecondParameter, a.SecondSide, b.SecondParameter, b.SecondSide, originalB);

        private static bool SameKnotSide(double a, SplineKnotSide sideA, double b, SplineKnotSide sideB, BSplineCurve original) =>
            a != b || sideA == sideB || !original.HasPointQueryBreak(a);

        private bool Covers(ProjectedCurveOverlap range, CurvePairWitness point) =>
            InRange(point.FirstParameter, point.FirstSide, range.Start.FirstParameter, range.Start.FirstSide,
                range.End.FirstParameter, range.End.FirstSide, _uResolution, originalA) &&
            InRange(point.SecondParameter, point.SecondSide, range.Start.SecondParameter, range.Start.SecondSide,
                range.End.SecondParameter, range.End.SecondSide, _vResolution, originalB);

        private static bool InRange(double t, SplineKnotSide side, double start, SplineKnotSide startSide,
            double end, SplineKnotSide endSide, double resolution, BSplineCurve original) =>
            new ParameterInterval(start, end).Contains(t, resolution) &&
            SameKnotSide(t, side, start, startSide, original) && SameKnotSide(t, side, end, endSide, original);

        private ProjectedCurveOverlap[] JoinCurvedRanges()
        {
            var joined = new List<ProjectedCurveOverlap>();
            foreach (var range in _ranges.OrderBy(item => item.Start.FirstParameter).ThenBy(item => item.Start.SecondParameter))
            {
                var index = range.Kind == ProjectedCurveOverlapKind.Curved
                    ? joined.FindIndex(previous => previous.Kind == range.Kind && SamePair(previous.End, range.Start) &&
                        (previous.End.SecondParameter > previous.Start.SecondParameter) ==
                        (range.End.SecondParameter > range.Start.SecondParameter))
                    : -1;
                if (index < 0)
                    joined.Add(range);
                else
                    joined[index] = joined[index] with { End = range.End, ProjectedGap = Math.Max(joined[index].ProjectedGap, range.ProjectedGap) };
            }
            return joined.ToArray();
        }
    }
}
