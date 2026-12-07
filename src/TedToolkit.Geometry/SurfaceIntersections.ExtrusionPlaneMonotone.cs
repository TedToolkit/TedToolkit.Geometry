// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the monotone branch of surface/surf_of_extrusion/plane_patch.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class ExtrusionPlaneCoincidence
    {
        private bool TryBuildMonotoneRegion(SlabRange range, out List<ExtrusionPlaneIntersectionCurve> boundary)
        {
            boundary = [];
            var generator = profile.Extract(range.Parameters);
            if (!IsMonotoneGenerator(generator, range.Across))
                return false;
            var heights = Heights;
            var rates = SurfaceProjector.ProjectPlaneDisplacement(plane, sweep);
            if (rates is not { } slope || !double.IsFinite(slope.X) || !double.IsFinite(slope.Y))
                return false;
            SweepSide[] sides =
            [
                Side(window.U.Min, window.V.Midpoint, plane.AxisV, slope.X),
                Side(window.U.Max, window.V.Midpoint, plane.AxisV, slope.X),
                Side(window.U.Midpoint, window.V.Min, plane.AxisU, slope.Y),
                Side(window.U.Midpoint, window.V.Max, plane.AxisU, slope.Y),
            ];

            var cuts = new SortedSet<double> { range.Parameters.Min, range.Parameters.Max };
            foreach (var x in new[] { window.U.Min, window.U.Max })
            foreach (var y in new[] { window.V.Min, window.V.Max })
                AddRoots(plane.Evaluate(x, y), _across);
            foreach (var side in sides)
            {
                if (side.Rate == 0)
                    continue;
                AddRoots(side.Origin, side.Normal);
                AddRoots(side.Origin.Along(sweep, -heights.Length), side.Normal);
            }

            var lower = new List<SweepRun>();
            var upper = new List<SweepRun>();
            var previous = cuts.Min;
            foreach (var next in cuts)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (next == previous)
                    continue;
                var middle = double.Lerp(previous, next, .5);
                if (TryReadSlice(slope, middle, out var slice) && slice.Lower < slice.Upper)
                {
                    AppendRun(lower, previous, next, slice.LowerSide);
                    AppendRun(upper, previous, next, slice.UpperSide);
                }
                else if (!CompleteBoundary(boundary))
                    return false;
                previous = next;
            }
            return CompleteBoundary(boundary);

            void AddRoots(Point3d point, Vector3d normal)
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var hit in generator.IntersectPlane(new(point, normal)))
                {
                    cuts.Add(range.Parameters.Clamp(hit.Parameters.Min));
                    cuts.Add(range.Parameters.Clamp(hit.Parameters.Max));
                }
            }

            SweepSide Side(double u, double v, Vector3d tangent, double rate) =>
                new(plane.Evaluate(u, v), tangent.Cross(plane.Normal), rate);

            bool CompleteBoundary(List<ExtrusionPlaneIntersectionCurve> output)
            {
                if (lower.Count == 0)
                    return true;
                var first = output.Count;
                foreach (var run in lower)
                    if (!AppendBoundaryRun(run, heights.Min, reverse: false, sides, output))
                        return false;
                if (!AppendEndRuling(slope, lower[^1].Parameters.Max, reverse: false, output))
                    return false;
                for (var i = upper.Count - 1; i >= 0; i--)
                    if (!AppendBoundaryRun(upper[i], heights.Max, reverse: true, sides, output))
                        return false;
                if (!AppendEndRuling(slope, upper[0].Parameters.Min, reverse: true, output))
                    return false;
                if (output.Count - first < 2)
                    return false;
                for (var i = first; i < output.Count; i++)
                {
                    var end = output[i].Curve;
                    var start = output[i + 1 == output.Count ? first : i + 1].Curve;
                    if (end.Evaluate(end.DomainEnd, SplineKnotSide.Left).OffsetFrom(start.Evaluate(start.DomainStart)).Length > tolerance)
                        return false;
                }
                lower.Clear();
                upper.Clear();
                return true;
            }
        }

        private bool IsMonotoneGenerator(BSplineCurve generator, ParameterInterval across)
        {
            var controls = generator.ControlPoints;
            var span = Across(controls[^1]) - Across(controls[0]);
            if (!double.IsFinite(span) || span == 0)
                return false;
            var direction = Math.Sign(span);
            var slack = AngularRoundoff * Math.Max(across.MaximumMagnitude, across.Length);
            var limit = SweepSpeed * Heights.Length;
            var last = Across(controls[0]);
            var flat = new ParameterInterval(Along(controls[0]));
            foreach (var point in controls[1..])
            {
                var coordinate = Across(point);
                var step = direction * (coordinate - last);
                if (step < -slack)
                    return false;
                flat = step <= slack ? flat.Include(Along(point)) : new(Along(point));
                if (!(flat.Length < limit * (1 - AngularRoundoff)))
                    return false;
                last = coordinate;
            }
            return true;
        }

        private bool TryReadSlice(Point2d slope, double parameter, out SweepSlice result)
        {
            var uv = ProjectToPlane(plane, profile.Evaluate(parameter));
            var lo = 0d;
            var hi = Heights.Length;
            var lowerSide = -1;
            var upperSide = -1;
            var valid = ClipAxis(window.U, uv.X, slope.X, 0) && ClipAxis(window.V, uv.Y, slope.Y, 2);
            var slack = AngularRoundoff * Math.Max(Heights.Length, Math.Max(Math.Abs(lo), Math.Abs(hi)));
            result = new(lo, Math.Max(lo, hi), lowerSide, upperSide);
            return valid && lo <= hi + slack;

            bool ClipAxis(ParameterInterval bounds, double origin, double rate, int side)
            {
                if (rate == 0)
                    return bounds.Contains(origin, AngularRoundoff * Math.Max(bounds.Length,
                        Math.Max(bounds.MaximumMagnitude, Math.Abs(origin))));
                var ascending = rate > 0;
                var entry = ((ascending ? bounds.Min : bounds.Max) - origin) / rate;
                var exit = ((ascending ? bounds.Max : bounds.Min) - origin) / rate;
                if (entry > lo)
                    (lo, lowerSide) = (entry, ascending ? side : side + 1);
                if (exit < hi)
                    (hi, upperSide) = (exit, ascending ? side + 1 : side);
                return double.IsFinite(lo) && double.IsFinite(hi);
            }
        }

        private bool AppendBoundaryRun(SweepRun run, double cap, bool reverse, SweepSide[] sides,
            List<ExtrusionPlaneIntersectionCurve> boundary)
        {
            var part = profile.Extract(run.Parameters);
            BSplineCurve spatial, uv;
            var heights = Heights;
            if (run.Side < 0)
            {
                var offset = cap - heights.Min;
                var controls = part.ControlPoints.ToArray();
                for (var i = 0; i < controls.Length; i++)
                    controls[i] = controls[i].Along(sweep, offset);
                spatial = BSplineCurve.FromControlNet(part.Degree, controls, part.Knots, part.Weights);
                var (min, max) = (run.Parameters.Min, run.Parameters.Max);
                uv = new(1, [new(min, cap, 0), new(max, cap, 0)], [min, min, max, max]);
            }
            else
            {
                var side = sides[run.Side];
                (spatial, uv) = BuildLinearRulingSection(part, heights.Min, sweep, side.Origin, side.Normal, sweep.Dot(side.Normal));
                var slack = AngularRoundoff * Math.Max(heights.MaximumMagnitude, heights.Length);
                var controls = uv.ControlPoints.ToArray();
                for (var i = 0; i < controls.Length; i++)
                    if (heights.Contains(controls[i].Y, slack))
                        controls[i] = controls[i] with { Y = heights.Clamp(controls[i].Y) };
                uv = BSplineCurve.FromControlNet(uv.Degree, controls, uv.Knots, uv.Weights);
            }
            if (reverse)
                (spatial, uv) = (spatial.Reverse(), uv.Reverse());
            return TryAppend(spatial, uv, boundary, projectIntoPlane: run.Side >= 0);
        }

        private bool AppendEndRuling(Point2d slope, double parameter, bool reverse, List<ExtrusionPlaneIntersectionCurve> output)
        {
            if (!TryReadSlice(slope, parameter, out var slice))
                return false;
            var point = profile.Evaluate(parameter);
            var lower = Heights.Clamp(Heights.Min + slice.Lower);
            var upper = Heights.Clamp(Heights.Min + slice.Upper);
            if (reverse)
                (lower, upper) = (upper, lower);
            var from = point.Along(sweep, lower - Heights.Min);
            var to = point.Along(sweep, upper - Heights.Min);
            if (from.OffsetFrom(to).Length <= AngularRoundoff * (SweepSpeed * Heights.Length))
                return true;
            var spatial = new LineSegment3d(from, to).ToBSplineCurve();
            var uv = new LineSegment3d(new(parameter, lower, 0), new(parameter, upper, 0)).ToBSplineCurve();
            return TryAppend(spatial, uv, output, projectIntoPlane: true);
        }

        private static void AppendRun(List<SweepRun> runs, double min, double max, int side)
        {
            if (runs.Count != 0 && runs[^1].Side == side)
                runs[^1] = new(new(runs[^1].Parameters.Min, max), side);
            else
                runs.Add(new(new(min, max), side));
        }

        private readonly record struct SweepSide(Point3d Origin, Vector3d Normal, double Rate);
        private readonly record struct SweepRun(ParameterInterval Parameters, int Side);
        private readonly record struct SweepSlice(double Lower, double Upper, int LowerSide, int UpperSide);
    }
}
