// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts arc unfolding and graph assembly from ssi/src/intersect.rs.

namespace TedToolkit.Geometry;

/// <summary>An ordered chain of two-surface witnesses.</summary>
public sealed class SurfaceIntersectionTrace
{
    internal SurfaceIntersectionTrace(SurfaceIntersectionTracePoint[] points, bool isClosed) =>
        (Points, IsClosed) = (points, isClosed);

    /// <summary>The witnesses and their original patch indices. A closed trace stores its first point once.</summary>
    public ReadOnlyMemory<SurfaceIntersectionTracePoint> Points { get; }

    /// <summary>Whether the last witness connects to the first.</summary>
    public bool IsClosed { get; }
}

public static partial class SurfaceIntersections
{
    /// <summary>Joins oriented surface intersection arcs and traces each straight-through branch at a junction.</summary>
    /// <param name="arcs">The local arcs in traversal orientation, each with its model and patch parameters.</param>
    /// <param name="junctions">Known spatial vertices where intersection branches cross or meet.</param>
    /// <param name="linkTolerance">The positive finite model-space distance within which two endpoints match.</param>
    /// <param name="resolution">The positive finite size below which open fragments touching junctions are discarded.</param>
    /// <param name="cancellationToken">Cancels collection and connection of the arcs.</param>
    /// <returns>The distinct, positive-length traces. Junctions may lie inside a trace.</returns>
    /// <remarks>
    /// Ordinary joins respect traversal orientation. At a junction the most nearly opposite outgoing directions
    /// are paired first and a branch may be reversed. A copy of an arc may be removed in either orientation.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The arc sequence is null.</exception>
    /// <exception cref="ArgumentException">A witness has a nonfinite coordinate or a negative patch index, or a junction is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The link tolerance or resolution is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SurfaceIntersectionTrace[] JoinSplineIntersectionArcs(IEnumerable<ReadOnlyMemory<SurfaceIntersectionTracePoint>> arcs,
        ReadOnlySpan<Point3d> junctions, double linkTolerance, double resolution, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(arcs);
        if (!(linkTolerance > 0 && double.IsFinite(linkTolerance)))
            throw new ArgumentOutOfRangeException(nameof(linkTolerance));
        if (!(resolution > 0 && double.IsFinite(resolution)))
            throw new ArgumentOutOfRangeException(nameof(resolution));
        cancellationToken.ThrowIfCancellationRequested();
        foreach (var point in junctions)
            if (!point.IsFinite)
                throw new ArgumentException("Junction coordinates must be finite.", nameof(junctions));
        return new SplineArcAssembly(junctions.ToArray(), linkTolerance, resolution, cancellationToken).Join(arcs);
    }

    private sealed class SplineArcAssembly(Point3d[] junctions, double link, double resolution, CancellationToken cancellationToken)
    {
        private readonly ArcEndpointIndex _starts = new(link * 4);
        private readonly List<AssemblyArc> _arcs = [];

        internal SurfaceIntersectionTrace[] Join(IEnumerable<ReadOnlyMemory<SurfaceIntersectionTracePoint>> arcs)
        {
            var curves = Assemble(arcs, fitted: false);
            var result = new List<SurfaceIntersectionTrace>(curves.Count);
            foreach (var curve in curves)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (curve.Points.Count < 2)
                    continue;
                var first = curve.Start;
                var diameter = 0d;
                foreach (var point in curve.Points)
                    diameter = Math.Max(diameter, point.Sample.Point.OffsetFrom(first).Length);
                if (diameter < link || diameter < resolution && !curve.Closed && (IsJunction(first) || IsJunction(curve.End)))
                    continue;
                result.Add(new(curve.Points.ToArray(), curve.Closed));
            }
            return result.ToArray();
        }

        internal (FittedArcUse[] Uses, bool Closed)[] JoinFitted(IEnumerable<ReadOnlyMemory<SurfaceIntersectionTracePoint>> arcs)
        {
            var curves = Assemble(arcs, fitted: true);
            return curves.ConvertAll(static curve => (curve.Uses!.ToArray(), curve.Closed)).ToArray();
        }

        private List<ArcChain> Assemble(IEnumerable<ReadOnlyMemory<SurfaceIntersectionTracePoint>> arcs, bool fitted)
        {
            var sourceIndex = -1;
            foreach (var arc in arcs)
            {
                sourceIndex++;
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var witness in arc.Span)
                    if (witness.FirstPatch < 0 || witness.SecondPatch < 0 || !witness.Sample.Point.IsFinite ||
                        !witness.Sample.FirstParameters.IsFinite || !witness.Sample.SecondParameters.IsFinite)
                        throw new ArgumentException("Every arc requires finite coordinates and nonnegative patch indices.", nameof(arcs));
                if (arc.Length < 2)
                    continue;
                var distinct = fitted ? arc : Unfold(arc);
                if (HasTwin(distinct.Span, fitted ? 4 * link : 1e3 * link))
                    continue;
                _starts.Add(distinct.Span[0].Sample.Point, _arcs.Count);
                _arcs.Add(new(distinct, sourceIndex));
            }

            var curves = CollectChains(fitted);
            JoinOpenChains(curves);
            PairBranches(curves);
            return curves;
        }

        private List<ArcChain> CollectChains(bool fitted)
        {
            var used = new bool[_arcs.Count];
            var curves = new List<ArcChain>();
            for (var i = 0; i < _arcs.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (used[i])
                    continue;
                var curve = new ArcChain(fitted);
                var next = i;
                do
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    used[next] = true;
                    var arc = _arcs[next];
                    Append(curve.Points, arc.Points.Span);
                    curve.Uses?.Add(new(arc.SourceIndex, false));
                    next = fitted && Linked(curve.Start, curve.End) ? -1 : Following(curve.End);
                } while (next >= 0);
                CloseIfJoined(curve);
                curves.Add(curve);
            }
            return curves;

            int Following(Point3d end)
            {
                if (IsJunction(end))
                    return -1;
                var next = int.MaxValue;
                foreach (var candidate in _starts.Near(end))
                    if (!used[candidate] && candidate < next && Linked(_arcs[candidate].Points.Span[0].Sample.Point, end))
                        next = candidate;
                return next == int.MaxValue ? -1 : next;
            }
        }

        private void JoinOpenChains(List<ArcChain> curves)
        {
            // A chain encountered first may have started in the middle of a longer trace.
            var starts = new ArcEndpointIndex(link * 4);
            for (var i = 0; i < curves.Count; i++)
                if (!curves[i].Closed)
                    starts.Add(curves[i].Start, i);
            var consumed = new bool[curves.Count];
            for (var i = 0; i < curves.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (consumed[i])
                    continue;
                var from = curves[i];
                while (!from.Closed && !IsJunction(from.End))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var next = int.MaxValue;
                    var end = from.End;
                    foreach (var index in starts.Near(end))
                        if (index != i && index < next && !consumed[index] && !curves[index].Closed && Linked(end, curves[index].Start))
                            next = index;
                    if (next == int.MaxValue)
                        break;
                    from.AppendChain(curves[next]);
                    consumed[next] = true;
                    CloseIfJoined(from);
                }
            }
            var retained = 0;
            for (var i = 0; i < curves.Count; i++)
                if (!consumed[i])
                    curves[retained++] = curves[i];
            curves.RemoveRange(retained, curves.Count - retained);
        }

        private void PairBranches(List<ArcChain> curves)
        {
            var ends = new List<BranchEnd>();
            while (true)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var score = -Math.Sqrt(.5);
                (BranchEnd Head, BranchEnd Tail)? best = null;
                foreach (var vertex in junctions)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    ends.Clear();
                    for (var i = 0; i < curves.Count; i++)
                    {
                        var curve = curves[i];
                        if (curve.Closed)
                            continue;
                        if (Linked(curve.Start, vertex))
                            ends.Add(new(i, false, Away(curve, false)));
                        if (Linked(curve.End, vertex))
                            ends.Add(new(i, true, Away(curve, true)));
                    }
                    for (var i = 0; i < ends.Count; i++)
                    for (var j = i + 1; j < ends.Count; j++)
                    {
                        var dot = ends[i].Away.Dot(ends[j].Away);
                        if (dot < score)
                        {
                            score = dot;
                            best = (ends[i], ends[j]);
                        }
                    }
                }
                if (best is not { } pair)
                    return;
                var head = curves[pair.Head.Index];
                if (pair.Head.Index == pair.Tail.Index)
                {
                    head.Close();
                    continue;
                }
                var tail = curves[pair.Tail.Index];
                if (!pair.Head.AtEnd)
                    head.Reverse();
                if (pair.Tail.AtEnd)
                    tail.Reverse();
                head.AppendChain(tail);
                curves.RemoveAt(pair.Tail.Index);
            }
        }

        private Vector3d Away(ArcChain curve, bool atEnd)
        {
            var points = curve.Points;
            var end = atEnd ? curve.End : curve.Start;
            for (var i = 1; i < points.Count; i++)
            {
                var point = points[atEnd ? points.Count - 1 - i : i].Sample.Point;
                var offset = point.OffsetFrom(end);
                if ((offset.Length > 16 * link || i == points.Count - 1) && offset.TryNormalizeDirection(out var direction))
                    return direction;
            }
            return default;
        }

        private bool HasTwin(ReadOnlySpan<SurfaceIntersectionTracePoint> arc, double midTolerance)
        {
            var first = arc[0].Sample.Point;
            var last = arc[^1].Sample.Point;
            var middle = arc[arc.Length / 2].Sample.Point;
            return Matches(first, last) || Matches(last, first);

            bool Matches(Point3d start, Point3d end)
            {
                foreach (var i in _starts.Near(start))
                {
                    var other = _arcs[i].Points.Span;
                    if (Linked(other[0].Sample.Point, start) && Linked(other[^1].Sample.Point, end) &&
                        other[other.Length / 2].Sample.Point.OffsetFrom(middle).Length < midTolerance)
                        return true;
                }
                return false;
            }
        }

        private ReadOnlyMemory<SurfaceIntersectionTracePoint> Unfold(ReadOnlyMemory<SurfaceIntersectionTracePoint> arc)
        {
            var points = arc.Span;
            var origin = points[0].Sample.Point;
            if (arc.Length < 5 || !Linked(origin, points[^1].Sample.Point))
                return arc;

            var far = 0;
            var maxDistance = 0d;
            for (var i = 1; i < points.Length; i++)
            {
                var distance = points[i].Sample.Point.OffsetFrom(origin).Length;
                if (distance >= maxDistance)
                    (far, maxDistance) = (i, distance);
            }
            if (far == 0 || far == points.Length - 1)
                return arc;
            var forward = points[..(far + 1)];
            var backward = points[far..];
            var distanceOut = PathLength(forward);
            var distanceBack = PathLength(backward);
            if (!(distanceOut > 0 && double.IsFinite(distanceOut) && double.IsFinite(distanceBack)))
                return arc;
            var tolerance = Math.Max(link, 1e-3 * distanceOut);
            for (var i = 1; i <= 3; i++)
            {
                var fraction = i * .25;
                var a = SamplePath(forward, fraction * distanceOut, reverse: false);
                var b = SamplePath(backward, fraction * distanceBack, reverse: true);
                if (!(a.OffsetFrom(b).Length <= tolerance))
                    return arc;
            }
            return arc[..(far + 1)];
        }

        private static double PathLength(ReadOnlySpan<SurfaceIntersectionTracePoint> points)
        {
            var length = 0d;
            for (var i = 1; i < points.Length; i++)
                length += points[i].Sample.Point.OffsetFrom(points[i - 1].Sample.Point).Length;
            return length;
        }

        private static Point3d SamplePath(ReadOnlySpan<SurfaceIntersectionTracePoint> points, double distance, bool reverse)
        {
            var step = reverse ? -1 : 1;
            var index = reverse ? points.Length - 1 : 0;
            var end = reverse ? 0 : points.Length - 1;
            var previous = points[index].Sample.Point;
            while (index != end)
            {
                index += step;
                var next = points[index].Sample.Point;
                var chord = next.OffsetFrom(previous);
                var length = chord.Length;
                if (length > 0 && distance <= length)
                    return previous.Along(chord, distance / length);
                distance -= length;
                previous = next;
            }
            return previous;
        }

        private static void Append(List<SurfaceIntersectionTracePoint> points, ReadOnlySpan<SurfaceIntersectionTracePoint> arc)
        {
            foreach (var point in points.Count == 0 ? arc : arc[1..])
                points.Add(point);
        }

        private void CloseIfJoined(ArcChain curve)
        {
            if (Linked(curve.Start, curve.End))
                curve.Close();
        }

        private bool Linked(Point3d a, Point3d b) => a.OffsetFrom(b).Length < link;

        private bool IsJunction(Point3d point)
        {
            foreach (var junction in junctions)
                if (Linked(point, junction))
                    return true;
            return false;
        }

        private sealed class ArcChain(bool fitted)
        {
            internal List<SurfaceIntersectionTracePoint> Points { get; } = [];
            internal List<FittedArcUse>? Uses { get; } = fitted ? [] : null;
            internal Point3d Start => Points[0].Sample.Point;
            internal Point3d End => Points[^1].Sample.Point;
            internal bool Closed { get; private set; }

            internal void AppendChain(ArcChain tail)
            {
                Append(Points, System.Runtime.InteropServices.CollectionsMarshal.AsSpan(tail.Points));
                if (Uses is not null)
                    Uses.AddRange(tail.Uses!);
            }

            internal void Reverse()
            {
                Points.Reverse();
                if (Uses is null)
                    return;
                Uses.Reverse();
                for (var i = 0; i < Uses.Count; i++)
                    Uses[i] = Uses[i] with { Reversed = !Uses[i].Reversed };
            }

            internal void Close()
            {
                Closed = true;
                Points.RemoveAt(Points.Count - 1);
            }
        }

        private readonly record struct BranchEnd(int Index, bool AtEnd, Vector3d Away);
        private readonly record struct AssemblyArc(ReadOnlyMemory<SurfaceIntersectionTracePoint> Points, int SourceIndex);
    }

    private readonly record struct FittedArcUse(int Index, bool Reversed);

    private sealed class ArcEndpointIndex(double cell)
    {
        private readonly Dictionary<(long X, long Y, long Z), List<int>> _buckets = [];

        internal void Add(Point3d point, int index)
        {
            var key = Key(point);
            if (!_buckets.TryGetValue(key, out var arcs))
                _buckets[key] = arcs = [];
            arcs.Add(index);
        }

        internal IEnumerable<int> Near(Point3d point)
        {
            var (x, y, z) = Key(point);
            for (var i = -1; i <= 1; i++)
            for (var j = -1; j <= 1; j++)
            for (var k = -1; k <= 1; k++)
                if (_buckets.TryGetValue((x + i, y + j, z + k), out var bucket))
                    foreach (var index in bucket)
                        yield return index;
        }

        private (long, long, long) Key(Point3d p) => (Coordinate(p.X), Coordinate(p.Y), Coordinate(p.Z));

        private long Coordinate(double value) => Math.Clamp(long.CreateSaturating(Math.Floor(value / cell)), long.MinValue + 1, long.MaxValue - 1);
    }
}
