// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the distinct patch search and closure filtering in adv_surface_intersector.rs and surface_intersector/p5.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static SplineSurfaceIntersection IntersectSelf(BSplineSurface surface, Bounds2d firstDomain, Bounds2d secondDomain, double tolerance)
    {
        ValidateSectionTolerance(tolerance);
        ValidateSplineSectionDomain(surface, firstDomain, nameof(firstDomain));
        ValidateSplineSectionDomain(surface, secondDomain, nameof(secondDomain));
        return new SplinePairSection(surface, firstDomain, surface, secondDomain, tolerance, useTrimBoundaries: false).IntersectSelf();
    }

    internal static bool IsSplineClosureSection(BSplineCurve first, BSplineCurve second, Bounds2d domain, bool closedU, bool closedV)
    {
        if (first.Degree != second.Degree || first.ControlPoints.Length != second.ControlPoints.Length ||
            !first.Knots.SequenceEqual(second.Knots) || !first.Weights.SequenceEqual(second.Weights))
            return false;
        var margin = AngularRoundoff * Math.Max(1, domain.MaximumMagnitude);
        return closedU && IsAlongEndPair(first, second, domain.U, alongU: true, margin) ||
            closedV && IsAlongEndPair(first, second, domain.V, alongU: false, margin);
    }

    private static bool IsAlongEndPair(BSplineCurve first, BSplineCurve second, ParameterInterval range, bool alongU, double margin)
    {
        var startFirst = true;
        var endFirst = true;
        for (var i = 0; i < first.ControlPoints.Length && (startFirst || endFirst); i++)
        {
            var a = first.ControlPoints[i];
            var b = second.ControlPoints[i];
            var (x, y, across) = alongU ? (a.X, b.X, a.Y - b.Y) : (a.Y, b.Y, a.X - b.X);
            if (Math.Abs(across) > margin)
                return false;
            startFirst &= Math.Abs(x - range.Min) <= margin && Math.Abs(y - range.Max) <= margin;
            endFirst &= Math.Abs(x - range.Max) <= margin && Math.Abs(y - range.Min) <= margin;
        }
        return startFirst || endFirst;
    }

    private sealed partial class SplinePairSection
    {
        internal SplineSurfaceIntersection IntersectSelf()
        {
            var combined = firstDomain.Union(secondDomain);
            var natural = first.ActiveSurfaceBounds;
            var closure = SplineClosure.GetClosedAxes(first.Extract(natural));
            if (!TryIntersectSelfRuled(combined, natural, closure) && !TryIntersectSelfAffineCells(combined))
            {
                if (firstDomain.IsDisjointFrom(secondDomain))
                {
                    var result = IntersectSplineSupports(first, firstDomain, second, secondDomain, tolerance, useTrimBoundaries: false);
                    return new(result.Curves.ToArray().Where(KeepCurve).ToArray(), result.Points.ToArray().Where(KeepPoint).ToArray(),
                        result.Overlaps.ToArray(), result.Junctions.ToArray().Where(KeepPoint).ToArray(), null, result.OverlapPolygons.ToArray());
                }
                SearchSelfCharts(combined, natural, closure);
            }
            return new(_curves.Where(KeepCurve).ToArray(), _points.Where(KeepPoint).ToArray(), _overlaps.ToArray(),
                _junctions.Where(KeepPoint).ToArray(), null, _overlapPolygons.ToArray());

            bool KeepCurve(SplineSurfaceIntersectionCurve section) =>
                !IsSplineClosureSection(section.FirstParameters, section.SecondParameters, natural, closure.U, closure.V);

            bool KeepPoint(SurfaceIntersectionSample point)
            {
                var a = point.FirstParameters;
                var b = point.SecondParameters;
                var margin = AngularRoundoff * Math.Max(1, natural.MaximumMagnitude);
                return a.DistanceTo(b) > margin &&
                    !(closure.U && AcrossEnds(a.X, b.X, natural.U, margin) && Math.Abs(a.Y - b.Y) <= margin) &&
                    !(closure.V && AcrossEnds(a.Y, b.Y, natural.V, margin) && Math.Abs(a.X - b.X) <= margin);
            }
        }

        private static bool AcrossEnds(double a, double b, ParameterInterval range, double margin) =>
            Math.Abs(Math.Min(a, b) - range.Min) <= margin && Math.Abs(Math.Max(a, b) - range.Max) <= margin;

        private bool TryIntersectSelfRuled(Bounds2d combined, Bounds2d natural, (bool U, bool V) closure)
        {
            var scale = Math.Max(1, first.GetControlNetBounds().Size.Length);
            var roundoff = Math.Min(tolerance / 256, AngularRoundoff * scale);
            foreach (var chart in ReadRulings(first, combined, roundoff))
            {
                var axis = chart.Ruling.Divide(chart.Ruling.Length);
                var projected = ProjectProfile(chart.Profile, axis);
                var contacts = projected.IntersectSelf(roundoff);
                var a = chart.Map.ToUnit(firstDomain);
                var b = chart.Map.ToUnit(secondDomain);
                var fullProfile = chart.Map.Swap ? combined.V == natural.V : combined.U == natural.U;
                var profileClosed = fullProfile && (chart.Map.Swap ? closure.V : closure.U);
                var step = chart.Ruling.Dot(axis);
                if (ReadSelfRuledBands(chart, axis, step, contacts, a, b, roundoff) is not { } bands)
                    continue;
                EmitParallelBands(chart, chart, axis, bands, profileClosed, roundoff, preserveVisitPairs: true);
                var kept = new List<(double U, double V)>();
                foreach (var contact in contacts.Points)
                {
                    var u = contact.FirstParameter;
                    var v = contact.SecondParameter;
                    if (Math.Abs(u - v) <= AngularRoundoff || profileClosed && AcrossEnds(u, v, UnitSquare.U, AngularRoundoff))
                        continue;
                    if (!a.U.Contains(u, AngularRoundoff) || !b.U.Contains(v, AngularRoundoff))
                        (u, v) = (v, u);
                    if (!a.U.Contains(u, AngularRoundoff) || !b.U.Contains(v, AngularRoundoff))
                        continue;
                    (u, v) = (a.U.Clamp(u), b.U.Clamp(v));
                    var startA = chart.Profile.Evaluate(u).OffsetFrom(_origin).Dot(axis);
                    var startB = chart.Profile.Evaluate(v).OffsetFrom(_origin).Dot(axis);
                    var stationsA = new ParameterInterval(startA + a.V.Min * step, startA + a.V.Max * step);
                    var stationsB = new ParameterInterval(startB + b.V.Min * step, startB + b.V.Max * step);
                    if (!stationsA.TryIntersect(stationsB, out var stations))
                        continue;
                    var x = SeamKey(u);
                    var y = SeamKey(v);
                    var key = (U: Math.Min(x, y), V: Math.Max(x, y));
                    if (kept.Any(prior => Math.Abs(prior.U - key.U) <= AngularRoundoff && Math.Abs(prior.V - key.V) <= AngularRoundoff))
                        continue;
                    kept.Add(key);
                    EmitParallelGenerator(chart, chart, new(startA, step, startB, step), u, v, stations, roundoff);
                }
                return true;

                double SeamKey(double value) => profileClosed && value >= 1 - AngularRoundoff ? 0 : value;
            }
            return false;
        }

        private void SearchSelfCharts(Bounds2d combined, Bounds2d natural, (bool U, bool V) closure)
        {
            if (CertifiesInjectivity(combined))
                return;
            var tiles = ReadSelfTiles(combined);
            var remaining = 100_000;
            var proofs = new Dictionary<Bounds2d, bool>();
            for (var i = 0; i < tiles.Count; i++)
            for (var j = i; j < tiles.Count; j++)
            {
                var a = tiles[i];
                var b = tiles[j];
                if (a.Domain.IsContainedBy(firstDomain) && b.Domain.IsContainedBy(secondDomain))
                    Compare(a, b, 0);
                else if (b.Domain.IsContainedBy(firstDomain) && a.Domain.IsContainedBy(secondDomain))
                    Compare(b, a, 0);
            }

            AssembleDistinctSections();
            foreach (var point in _contactCandidates)
                if (!_segments.Any(segment => SameSite(segment.Start, point) || SameSite(segment.End, point)))
                    AddContact(point);

            void Compare(BezierSectionPatch a, BezierSectionPatch b, int depth)
            {
                if (--remaining < 0)
                    throw new ArithmeticException("The self-intersection patch search did not converge.");
                var x = a.Domain;
                var y = b.Domain;
                var slack = Math.Min(tolerance / 128, AngularRoundoff * Math.Max(a.Hull.MaximumMagnitude, b.Hull.MaximumMagnitude));
                if (!a.Hull.Expand(slack).TryIntersect(b.Hull, out _) || HullsSeparated(a, b, slack))
                    return;
                if (x.IsDisjointFrom(y))
                {
                    if (!ClosureNeighbors(x, y, natural, closure))
                        Search(a, b, 0);
                    return;
                }
                if (SeparatesAtCommonEdge(a, b, alongU: true, slack) || SeparatesAtCommonEdge(a, b, alongU: false, slack))
                    return;
                var cover = x.Union(y);
                if (!proofs.TryGetValue(cover, out var injective))
                    proofs.Add(cover, injective = CertifiesInjectivity(cover));
                if (injective)
                    return;
                if (depth >= 24)
                    throw new ArithmeticException("A shared self-intersection cell could not be separated from equal parameters.");
                var same = x == y;
                var touchesU = x.U.Max == y.U.Min || y.U.Max == x.U.Min;
                var touchesV = x.V.Max == y.V.Min || y.V.Max == x.V.Min;
                var alongU = touchesU != touchesV ? touchesU : cover.Width / combined.Width >= cover.Height / combined.Height;
                if (same)
                {
                    var (low, high) = a.Split(alongU);
                    Compare(low, low, depth + 1);
                    Compare(low, high, depth + 1);
                    Compare(high, high, depth + 1);
                }
                else if ((alongU ? x.Width : x.Height) >= (alongU ? y.Width : y.Height))
                {
                    var (low, high) = a.Split(alongU);
                    Compare(low, b, depth + 1);
                    Compare(high, b, depth + 1);
                }
                else
                {
                    var (low, high) = b.Split(alongU);
                    Compare(a, low, depth + 1);
                    Compare(a, high, depth + 1);
                }
            }
        }

        private List<BezierSectionPatch> ReadSelfTiles(Bounds2d combined)
        {
            var u = ReadCuts(first.KnotsU, combined.U, firstDomain.U, secondDomain.U);
            var v = ReadCuts(first.KnotsV, combined.V, firstDomain.V, secondDomain.V);
            var tiles = new List<BezierSectionPatch>();
            foreach (var x in u)
            foreach (var y in v)
            {
                var box = new Bounds2d(x, y);
                if (box.IsContainedBy(firstDomain) || box.IsContainedBy(secondDomain))
                    tiles.Add(new(first.Extract(box).Reparameterize(UnitSquare), box));
            }
            return tiles;
        }

        private static bool SeparatesAtCommonEdge(BezierSectionPatch a, BezierSectionPatch b, bool alongU, double margin)
        {
            var first = alongU ? a.Domain.U : a.Domain.V;
            var second = alongU ? b.Domain.U : b.Domain.V;
            if (second.Max == first.Min)
                (a, b) = (b, a);
            else if (first.Max != second.Min)
                return false;

            var edge = alongU ? a.Surface.CreateIsoCurveAtU(1) : a.Surface.CreateIsoCurveAtV(1);
            var origin = edge.ControlPoints[0];
            if (!edge.ControlPoints[^1].OffsetFrom(origin).TryNormalizeDirection(out var tangent))
                return false;
            if (!ReadInward(a, out var inwardA) || !ReadInward(b, out var inwardB) ||
                !inwardA.Subtract(inwardB).TryNormalizeDirection(out var normal))
                return false;

            return ControlsOnSide(a.Surface, positive: true) && ControlsOnSide(b.Surface, positive: false);

            bool ReadInward(BezierSectionPatch patch, out Vector3d inward)
            {
                var direction = patch.Surface.Evaluate(.5, .5).OffsetFrom(origin);
                return direction.Subtract(tangent.Scale(direction.Dot(tangent))).TryNormalizeDirection(out inward);
            }

            bool ControlsOnSide(BSplineSurface patch, bool positive)
            {
                for (var i = 0; i < patch.ControlPointCountU; i++)
                for (var j = 0; j < patch.ControlPointCountV; j++)
                {
                    var position = patch.ControlPoints[i * patch.ControlPointCountV + j];
                    var distance = position.OffsetFrom(origin).Dot(normal);
                    var axis = alongU ? i : j;
                    var last = (alongU ? patch.ControlPointCountU : patch.ControlPointCountV) - 1;
                    if (axis == (positive ? last : 0))
                    {
                        if (Math.Abs(distance) > margin)
                            return false;
                    }
                    else if (!(positive ? distance > margin : distance < -margin))
                        return false;
                }
                return true;
            }
        }

        private bool CertifiesInjectivity(Bounds2d window)
        {
            var patch = first.Extract(window).Reparameterize(UnitSquare);
            var (point, u, v) = patch.EvaluateWithDerivatives(.5, .5);
            if (u.Cross(v).TryNormalizeDirection(out var normal) && ProjectionIsInjective(patch, point, u, v, normal))
                return true;
            // The secants also cover pairs that straddle a tangent break.
            var origin = patch.Evaluate(0, 0);
            var east = patch.Evaluate(1, 0);
            var north = patch.Evaluate(0, 1);
            var far = patch.Evaluate(1, 1);
            u = east.OffsetFrom(origin).Add(far.OffsetFrom(north)).Scale(.5);
            v = north.OffsetFrom(origin).Add(far.OffsetFrom(east)).Scale(.5);
            return u.Cross(v).TryNormalizeDirection(out normal) && ProjectionIsInjective(patch, origin, u, v, normal);
        }

        private static bool ClosureNeighbors(Bounds2d a, Bounds2d b, Bounds2d natural, (bool U, bool V) closed) =>
            closed.U && !a.V.IsDisjointFrom(b.V) && OppositeEnds(a.U, b.U, natural.U) ||
            closed.V && !a.U.IsDisjointFrom(b.U) && OppositeEnds(a.V, b.V, natural.V);

        private static bool OppositeEnds(ParameterInterval a, ParameterInterval b, ParameterInterval whole) =>
            a.Min == whole.Min && b.Max == whole.Max || b.Min == whole.Min && a.Max == whole.Max;

        private static ParameterInterval[] ReadCuts(ReadOnlySpan<double> knots, ParameterInterval whole, ParameterInterval a, ParameterInterval b)
        {
            var cuts = new SortedSet<double> { whole.Min, whole.Max, a.Min, a.Max, b.Min, b.Max };
            foreach (var knot in knots)
                if (whole.Contains(knot))
                    cuts.Add(knot);
            var sites = cuts.ToArray();
            var spans = new ParameterInterval[sites.Length - 1];
            for (var i = 0; i < spans.Length; i++)
                spans[i] = new(sites[i], sites[i + 1]);
            return spans;
        }
    }
}
