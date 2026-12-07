// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the slab branch of surface/surf_of_extrusion/plane_patch.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class ExtrusionPlaneCoincidence
    {
        private readonly BSplineCurve profile;
        private readonly BSplineSurface support;
        private readonly Vector3d sweep, alongDirection;
        private readonly PlanarSurface3d plane;
        private readonly Bounds2d window;
        private readonly double tolerance;
        private readonly CancellationToken cancellationToken;
        private readonly Point3d _origin;
        private readonly Vector3d _across;

        internal ExtrusionPlaneCoincidence(BSplineCurve profile, BSplineSurface support, Vector3d sweep, Vector3d alongDirection,
            PlanarSurface3d plane, Bounds2d window, double tolerance, CancellationToken cancellationToken)
        {
            this.profile = profile;
            this.support = support;
            this.sweep = sweep;
            this.alongDirection = alongDirection;
            this.plane = plane;
            this.window = window;
            this.tolerance = tolerance;
            this.cancellationToken = cancellationToken;
            _origin = plane.Evaluate(window.U.Midpoint, window.V.Midpoint);
            _across = plane.Normal.Cross(alongDirection);
        }

        private ParameterInterval Heights => support.ActiveSurfaceBounds.V;
        private double SweepSpeed => sweep.Dot(alongDirection);

        internal HashSet<ParameterInterval> Append(CurvePlaneIntersection[] hits, List<ExtrusionPlaneIntersectionCurve> curves,
            List<Bounds2d> cells)
        {
            var ranges = hits.Where(hit => hit.IsRange).Select(hit => ReadRange(hit.Parameters))
                .Where(range => range.Branches.Length != 0).OrderBy(range => range.Across.Min).ToArray();
            var contacts = hits.Where(hit => !hit.IsRange && !ranges.Any(range => range.Parameters.Contains(hit.Parameters.Min)))
                .Select(hit => Across(hit.Point)).ToArray();
            var handled = new HashSet<ParameterInterval>();
            for (var i = 0; i < ranges.Length;)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var end = i + 1;
                var across = ranges[i].Across;
                var along = ranges[i].Along;
                while (end < ranges.Length && ranges[end].Across.Min <= across.Max)
                {
                    across = across.Union(ranges[end].Across);
                    along = along.Union(ranges[end].Along);
                    end++;
                }
                var group = ranges.AsSpan(i, end - i);
                if (!contacts.Any(contact => across.Contains(contact, tolerance)) &&
                    TryBuildRegion(group, across, along, out var boundary))
                {
                    curves.AddRange(boundary);
                    foreach (var range in group)
                    {
                        handled.Add(range.Parameters);
                        var knots = ReadKnots(range.Parameters);
                        for (var k = 1; k < knots.Length; k++)
                            cells.Add(new(new(knots[k - 1], knots[k]), Heights));
                    }
                }
                i = end;
            }
            return handled;
        }

        private bool TryBuildRegion(ReadOnlySpan<SlabRange> group, ParameterInterval across, ParameterInterval along,
            out List<ExtrusionPlaneIntersectionCurve> boundary)
        {
            boundary = [];
            if (Math.Abs(sweep.Dot(plane.Normal)) > Line3d.EffectiveZero * sweep.MaximumMagnitude)
                return false;
            foreach (var range in group)
                if (!IsCoplanarGenerator(profile.Extract(range.Parameters)))
                    return false;
            if (group.Length == 1 && !group[0].IsFolded && TryBuildMonotoneRegion(group[0], out boundary))
                return true;
            var branches = group.ToArray().SelectMany(range => range.Branches).ToArray();
            return TryBuildBand(across, along, branches, out boundary);
        }

        private bool IsCoplanarGenerator(BSplineCurve generator)
        {
            var normal = plane.Normal;
            var scale = 0d;
            foreach (var point in generator.ControlPoints)
                scale = Math.Max(scale, point.MaximumMagnitude);
            var limit = Line3d.EffectiveZero * scale;
            var origin = plane.Origin;
            var error = AngularRoundoff * Math.Max(scale, origin.MaximumMagnitude);
            foreach (var point in generator.ControlPoints)
                if (!(Math.Abs(point.OffsetFrom(origin).Dot(normal)) + error <= limit))
                    return false;
            return true;
        }

        private SlabRange ReadRange(ParameterInterval range)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var branches = new List<SlabBranch>();
            var across = ParameterInterval.Empty;
            var along = ParameterInterval.Empty;
            var knots = ReadKnots(range);
            for (var i = 1; i < knots.Length; i++)
            {
                var span = new ParameterInterval(knots[i - 1], knots[i]);
                var part = profile.Extract(span).Reparameterize(new(0, 1));
                foreach (var point in part.ControlPoints)
                    along = along.Include(Along(point));
                var stations = BSplineCurve.CoordinateStationaryParameters(part, _across)
                    .Where(t => t > 0 && t < 1).Prepend(0).Append(1);
                var previous = 0d;
                var start = Across(part.Evaluate(0));
                foreach (var t in stations.Skip(1))
                {
                    var end = Across(part.Evaluate(t));
                    var domain = new ParameterInterval(span.Evaluate(previous), span.Evaluate(t));
                    across = across.Include(start).Include(end);
                    if (start != end && domain.Length > 0)
                        branches.Add(new(domain, start, end));
                    (previous, start) = (t, end);
                }
            }
            var folded = branches.Exists(branch => branch.Start < branch.End) && branches.Exists(branch => branch.Start > branch.End);
            return new(range, across, along, [.. branches], folded);
        }

        private bool TryBuildBand(ParameterInterval across, ParameterInterval along, SlabBranch[] branches,
            out List<ExtrusionPlaneIntersectionCurve> boundary)
        {
            boundary = [];
            List<Point2d> polygon = [window.Min, new(window.Max.X, window.Min.Y), window.Max, new(window.Min.X, window.Max.Y)];
            polygon = Clip(polygon, across.Min, keepAbove: true);
            polygon = Clip(polygon, across.Max, keepAbove: false);
            if (polygon.Count == 0)
                return true;
            if (polygon.Count < 3)
                return false;

            var slack = AngularRoundoff * Math.Max(across.MaximumMagnitude, across.Length);
            var heights = Heights;
            var points = polygon.Select(point => plane.Evaluate(point.X, point.Y)).ToArray();
            foreach (var point in points)
            {
                var coordinate = Along(point);
                var min = (coordinate - along.Max) / SweepSpeed;
                var max = (coordinate - along.Min) / SweepSpeed;
                var roundoff = AngularRoundoff * Math.Max(heights.MaximumMagnitude, Math.Max(Math.Abs(min), Math.Abs(max)));
                // The shared longitudinal interval covers the clipped band for every
                // generator preimage. Each selected trim is also checked in its chart.
                if (!(min >= -roundoff && max <= heights.Length + roundoff))
                    return false;
            }
            var twiceArea = 0d;
            for (var i = 1; i + 1 < points.Length; i++)
                twiceArea += points[i].OffsetFrom(points[0]).Cross(points[i + 1].OffsetFrom(points[0])).Dot(plane.Normal);
            if (!(Math.Abs(twiceArea) > 0 && double.IsFinite(twiceArea)))
                return false;

            for (var i = 0; i < points.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = points[i];
                var b = points[(i + 1) % points.Length];
                if (a == b)
                    continue;
                var lo = Across(a);
                var hi = Across(b);
                if (Math.Abs(hi - lo) <= slack)
                {
                    if (!TryAppendRuling(a, b, double.Lerp(lo, hi, .5), branches, slack, boundary))
                        return false;
                }
                else if (!TryAppendSide(a, b, lo, hi, branches, slack, boundary))
                    return false;
            }
            return boundary.Count >= 3;
        }

        private bool TryAppendRuling(Point3d a, Point3d b, double across, SlabBranch[] branches, double slack,
            List<ExtrusionPlaneIntersectionCurve> boundary)
        {
            foreach (var branch in branches)
            {
                if (!branch.Coverage.Contains(across, slack))
                    continue;
                var t = ReadParameter(branch, across);
                var point = profile.Evaluate(t);
                var va = Heights.Clamp(Heights.Min + a.OffsetFrom(point).Dot(alongDirection) / SweepSpeed);
                var vb = Heights.Clamp(Heights.Min + b.OffsetFrom(point).Dot(alongDirection) / SweepSpeed);
                var spatial = new LineSegment3d(a, b).ToBSplineCurve();
                var uv = new BSplineCurve(1, [new(t, va, 0), new(t, vb, 0)], [0, 0, 1, 1]);
                if (TryAppend(spatial, uv, boundary))
                    return true;
            }
            return false;
        }

        private bool TryAppendSide(Point3d a, Point3d b, double start, double end, SlabBranch[] branches,
            double slack, List<ExtrusionPlaneIntersectionCurve> boundary)
        {
            var direction = Math.Sign(end - start);
            if (!b.OffsetFrom(a).Cross(plane.Normal).TryNormalizeDirection(out var normal))
                return false;
            var speed = sweep.Dot(normal);
            if (speed == 0 || !double.IsFinite(speed))
                return false;
            var station = start;
            while (direction * (end - station) > 0)
            {
                cancellationToken.ThrowIfCancellationRequested();
                SlabBranch? best = null;
                var reach = station;
                foreach (var branch in branches)
                {
                    var cover = branch.Coverage;
                    var limit = direction > 0 ? cover.Max : cover.Min;
                    if (cover.Contains(station, slack) && direction * (limit - reach) > 0)
                        (best, reach) = (branch, limit);
                }
                if (best is not { } selected)
                    return false;
                var next = direction * (end - reach) <= slack ? end : reach;
                var lo = ReadParameter(selected, station);
                var hi = ReadParameter(selected, next);
                if (lo == hi)
                    return false;
                var part = profile.Extract(new(lo, hi));
                var (spatial, trim) = BuildLinearRulingSection(part, Heights.Min, sweep, a, normal, speed);
                if (hi < lo)
                    (spatial, trim) = (spatial.Reverse(), trim.Reverse());
                if (!TryAppend(spatial, trim, boundary, projectIntoPlane: true))
                    return false;
                station = next;
            }
            return true;
        }

        private bool TryAppend(BSplineCurve spatial, BSplineCurve trim, List<ExtrusionPlaneIntersectionCurve> boundary,
            bool projectIntoPlane = false)
        {
            var range = new ParameterInterval(spatial.DomainStart, spatial.DomainEnd);
            var (planeTrim, bound) = ProjectSectionToPlane(plane, spatial, tolerance);
            if (projectIntoPlane)
            {
                var uv = planeTrim.ControlPoints;
                var points = new Point3d[uv.Length];
                bound = 0;
                for (var i = 0; i < points.Length; i++)
                {
                    var parameter = new Point2d(uv[i].X, uv[i].Y);
                    points[i] = plane.Evaluate(parameter.X, parameter.Y);
                    bound = Math.Max(bound, BoundPlaneLift(plane, parameter, points[i]));
                }
                if (bound > tolerance)
                    return false;
                spatial = BSplineCurve.FromControlNet(spatial.Degree, points, spatial.Knots, spatial.Weights);
            }
            if (!spatial.TryBoundLiftGap(trim, support, out var gap, range, resolution: tolerance / 8,
                    sufficientBound: tolerance / 2, cancellationToken: cancellationToken) || gap > tolerance)
                return false;
            boundary.Add(new(spatial, trim, planeTrim, bound, ExtrusionPlaneSectionKind.CoincidentBoundary, gap));
            return true;
        }

        private double ReadParameter(SlabBranch branch, double value)
        {
            var min = branch.Parameters.Min;
            var max = branch.Parameters.Max;
            var increasing = branch.Start < branch.End;
            value = branch.Coverage.Clamp(value);
            if (value == branch.Start)
                return min;
            if (value == branch.End)
                return max;
            for (var i = 0; i < 64; i++)
            {
                var t = double.Lerp(min, max, .5);
                if (t == min || t == max)
                    break;
                var at = Across(profile.Evaluate(t));
                if (at == value)
                    return t;
                if ((at < value) == increasing)
                    min = t;
                else
                    max = t;
            }
            return double.Lerp(min, max, .5);
        }

        private List<Point2d> Clip(List<Point2d> polygon, double bound, bool keepAbove)
        {
            if (polygon.Count == 0)
                return polygon;
            var result = new List<Point2d>(polygon.Count + 1);
            var previous = polygon[^1];
            var before = Signed(previous);
            foreach (var point in polygon)
            {
                var after = Signed(point);
                if (before < 0 && after > 0 || before > 0 && after < 0)
                {
                    var fraction = before / (before - after);
                    result.Add(new(double.Lerp(previous.X, point.X, fraction), double.Lerp(previous.Y, point.Y, fraction)));
                }
                if (after >= 0)
                    result.Add(point);
                (previous, before) = (point, after);
            }
            return result;

            double Signed(Point2d uv)
            {
                var coordinate = Across(plane.Evaluate(uv.X, uv.Y));
                return keepAbove ? coordinate - bound : bound - coordinate;
            }
        }

        private double[] ReadKnots(ParameterInterval range) =>
            [range.Min, .. profile.Knots.ToArray().Where(k => k > range.Min && k < range.Max).Distinct(), range.Max];
        private double Across(Point3d point) => point.OffsetFrom(_origin).Dot(_across);
        private double Along(Point3d point) => point.OffsetFrom(_origin).Dot(alongDirection);

        private readonly record struct SlabRange(ParameterInterval Parameters, ParameterInterval Across, ParameterInterval Along,
            SlabBranch[] Branches, bool IsFolded);

        private readonly record struct SlabBranch(ParameterInterval Parameters, double Start, double End)
        {
            internal ParameterInterval Coverage => new(Start, End);
        }
    }
}
