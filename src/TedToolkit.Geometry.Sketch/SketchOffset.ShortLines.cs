// SPDX-FileCopyrightText: Copyright (c) 2026 The SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sketch_modify.rs::without_overrun_lines, cad-geom sketch.rs::line_copy and
// runs_along, and the short-line check in sketch/src/offset.rs::refresh_analytic_offsets.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    /// <summary>Finds which segments and arcs need output bindings on one side of an ordered offset.</summary>
    /// <param name="request">The source geometry before assigning any outputs.</param>
    /// <param name="sources">Distinct segments and arcs in traversal order.</param>
    /// <param name="distance">Signed offset distance, positive to the left of the walk.</param>
    /// <param name="closed">Whether the last and first spans also meet.</param>
    /// <param name="kept">The surviving sources, in input order, or an empty array on refusal.</param>
    /// <param name="cancellationToken">The token to observe while examining the chain.</param>
    /// <returns>True if the offset has room for its surviving lines.</returns>
    /// <remarks>Call once per side before assigning stable outputs in <see cref="SketchOffsetChain2d"/>.
    /// A line with reversed or coincident joints can drop when its two neighbors survive and intersect.
    /// A later solve refuses a stored association when the omitted segment has room again.
    /// Round joins, explicit output bindings and crossing checks are handled by <see cref="SolveWithOffsetChains"/>.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An address, source count or distance is invalid.</exception>
    /// <exception cref="ArgumentException">A source occurs more than once.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static bool TryReduceOffsetChain(SketchSolveRequest2d request, ReadOnlySpan<SketchOffsetSource2d> sources,
        double distance, bool closed, out ImmutableArray<SketchOffsetSource2d> kept, CancellationToken cancellationToken = default) =>
        OffsetGeometry.TryReduce(request, sources, distance, closed, out kept, cancellationToken);

    private sealed partial class OffsetGeometry
    {
        private const double ShortLineTolerance = 1e-7;

        public static bool TryReduce(SketchSolveRequest2d request, ReadOnlySpan<SketchOffsetSource2d> sources,
            double distance, bool closed, out ImmutableArray<SketchOffsetSource2d> kept, CancellationToken cancellationToken)
        {
            cancellationToken.ThrowIfCancellationRequested();
            kept = [];
            if (sources.Length < (closed ? 3 : 2) || sources.Length > 10_000)
                throw new ArgumentOutOfRangeException(nameof(sources));
            if (!(Math.Abs(distance) > ResidualTolerance && Math.Abs(distance) <= MaximumCoordinate))
                throw new ArgumentOutOfRangeException(nameof(distance));

            var points = request.Points.ToArray();
            var walk = new List<(SketchOffsetSource2d Source, OffsetSpan Copy)>(sources.Length);
            var seen = new HashSet<SketchCurveRef2d>();
            foreach (var source in sources)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (source.Curve.Kind is not (SketchCurveKind2d.Segment or SketchCurveKind2d.Arc) || !ContainsCurve(request, source.Curve))
                    throw new ArgumentOutOfRangeException(nameof(sources));
                if (!seen.Add(source.Curve))
                    throw new ArgumentException("Each offset source must appear once.", nameof(sources));
                var binding = Binding(request, source.Curve);
                var value = new SketchOffset2d(source.Curve, default, distance, source.Forward);
                if (!TryBuildSpan(points, value, binding, out _, out var copy))
                    return false;
                walk.Add((source, copy));
            }

            // Remove one line at a time. Reconsider both new joints before
            // choosing the next line. Keep the old refusal on a complete collapse.
            while (walk.Count > (closed ? 3 : 2))
            {
                var drop = -1;
                for (var i = 0; i < walk.Count; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var previous = (i + walk.Count - 1) % walk.Count;
                    var next = (i + 1) % walk.Count;
                    if (Overrun(i) && !Overrun(previous) && !Overrun(next) &&
                        Nearest(walk[previous].Copy, walk[next].Copy, out _))
                    {
                        drop = i;
                        break;
                    }
                }
                if (drop < 0)
                    break;
                walk.RemoveAt(drop);
            }

            for (var i = 0; i < walk.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (Overrun(i))
                    return false;
            }
            kept = [.. walk.Select(piece => piece.Source)];
            return true;

            bool Overrun(int index)
            {
                if (!closed && (index == 0 || index == walk.Count - 1))
                    return false;
                var line = walk[index].Copy;
                if (line.Radius != 0)
                    return false;
                var prior = walk[(index + walk.Count - 1) % walk.Count].Copy;
                var next = walk[(index + 1) % walk.Count].Copy;
                return Joint(prior, line, out var start) && Joint(line, next, out var end) &&
                    end.OffsetFrom(start).Dot(line.Direction) <= ShortLineTolerance * line.Direction.Length;
            }

            static bool Joint(OffsetSpan previous, OffsetSpan next, out Point2d point)
            {
                point = previous.End;
                return point.DistanceTo(next.Start) < 10 * ShortLineTolerance || Nearest(previous, next, out point);
            }
        }

        private static bool Nearest(OffsetSpan previous, OffsetSpan next, out Point2d point)
        {
            Span<Point2d> roots = stackalloc Point2d[2];
            var count = FindOffsetCrossings(previous, next, roots);
            point = count == 0 ? default : roots[0];
            if (count == 2)
            {
                var guess = new Line2d(previous.End, next.Start.OffsetFrom(previous.End)).Evaluate(.5);
                if (roots[1].DistanceTo(guess) < roots[0].DistanceTo(guess))
                    point = roots[1];
            }
            return count > 0;
        }

        // The association stores only the surviving sources. Recover a skipped
        // segment by its two endpoint positions, even if it was drawn backwards.
        private static bool HasRevivedLine(Point2d end, Point2d start, double distance, OffsetSpan before,
            OffsetSpan after, SketchPoint2d[] points, ReadOnlySpan<SketchSegment2d> segments, CancellationToken cancellationToken)
        {
            const double near = 1e-6;
            var gap = start.OffsetFrom(end);
            if (gap.Length <= near || !gap.TryUnitize(out var direction))
                return false;
            for (var i = 0; i < segments.Length; i++)
            {
                if ((i & 255) == 0)
                    cancellationToken.ThrowIfCancellationRequested();
                var segment = segments[i];
                var a = points[segment.Start].Position;
                var b = points[segment.End].Position;
                if (!(a.DistanceTo(end) <= near && b.DistanceTo(start) <= near ||
                    b.DistanceTo(end) <= near && a.DistanceTo(start) <= near))
                    continue;

                var normal = SketchAngles2d.Perpendicular(direction);
                var shift = normal * distance;
                var copy = new OffsetSpan(SketchCurveMeasurements2d.Add(end, shift), SketchCurveMeasurements2d.Add(start, shift));
                return Nearest(before, copy, out var first) && Nearest(copy, after, out var last) &&
                    last.OffsetFrom(first).Dot(direction) > ShortLineTolerance;
            }
            return false;
        }
    }
}
