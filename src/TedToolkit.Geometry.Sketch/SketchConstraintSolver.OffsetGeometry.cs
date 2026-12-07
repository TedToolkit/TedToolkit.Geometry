// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts analytic offset refresh from SolidCraft's crates/sketch/src/offset.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private sealed record OffsetHolds(bool[] Points, bool[] Radii, bool[] Arcs);

    private readonly record struct OffsetBinding(int Center, int Start, int End);

    private readonly record struct OffsetPiece(SketchOffset2d Value, OffsetBinding Source, OffsetBinding Output);

    private readonly record struct OffsetRound(int After, SketchCurveRef2d Curve, OffsetBinding Binding);

    private sealed record OffsetWork(OffsetPiece[] Pieces, OffsetRound[] Rounds, bool Closed);

    private sealed partial class OffsetGeometry
    {
        private readonly OffsetWork[] _ordered;
        private readonly HashSet<SketchCurveRef2d> _outputs = [];
        private readonly HashSet<(int, int)> _parallel = [];

        public OffsetGeometry(SketchSolveRequest2d request, ReadOnlySpan<SketchOffset2d> offsets,
            ReadOnlySpan<SketchOffsetChain2d> chains, CancellationToken cancellationToken)
        {
            var outputPoints = new bool[request.Points.Length];
            var outputRadii = new bool[request.Circles.Length];
            var outputArcs = new bool[request.Arcs.Length];
            OutputHolds = new(outputPoints, outputRadii, outputArcs);
            var pointOwner = new Dictionary<int, int>();
            var curveOwner = new Dictionary<SketchCurveRef2d, int>();
            var work = new OffsetWork[offsets.Length + chains.Length];
            for (var index = 0; index < offsets.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                work[index] = new([AddPiece(request, offsets[index], index, nameof(offsets))], [], false);
            }

            for (var index = 0; index < chains.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var chain = chains[index];
                if (chain is null || chain.Pieces.IsDefaultOrEmpty || chain.Pieces.Length < (chain.Closed ? 2 : 1) || chain.Pieces.Length > 10_000)
                    throw new ArgumentOutOfRangeException(nameof(chains), "An offset chain must have a valid number of pieces.");
                var owner = index + offsets.Length;
                var pieces = new OffsetPiece[chain.Pieces.Length];
                for (var pieceIndex = 0; pieceIndex < pieces.Length; pieceIndex++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var piece = chain.Pieces[pieceIndex];
                    if (piece.Source.Kind == SketchCurveKind2d.Circle)
                        throw new ArgumentOutOfRangeException(nameof(chains), "Use a single offset for a whole circle.");
                    pieces[pieceIndex] = AddPiece(request, new(piece.Source, piece.Output, chain.Distance, piece.Forward), owner, nameof(chains));
                }

                var rounds = new OffsetRound[chain.Rounds.IsDefault ? 0 : chain.Rounds.Length];
                var seen = new HashSet<int>();
                for (var roundIndex = 0; roundIndex < rounds.Length; roundIndex++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var round = chain.Rounds[roundIndex];
                    var output = new SketchCurveRef2d(SketchCurveKind2d.Arc, round.Arc);
                    if ((uint)round.AfterPiece >= (uint)(chain.Closed ? pieces.Length : pieces.Length - 1) || !ContainsCurve(request, output))
                        throw new ArgumentOutOfRangeException(nameof(chains), "A bound round needs an output arc and an internal joint.");
                    var binding = Binding(request, output);
                    var preceding = pieces[round.AfterPiece];
                    if (!seen.Add(round.AfterPiece) || binding.Center != (preceding.Value.Forward ? preceding.Source.End : preceding.Source.Start))
                        throw new ArgumentException("Each round must use the preceding source endpoint as its center and own a distinct joint.", nameof(chains));
                    AddOutput(output, binding, owner, nameof(chains));
                    rounds[roundIndex] = new(round.AfterPiece, output, binding);
                }

                work[owner] = new(pieces, rounds, chain.Closed);
            }

            _ordered = new OffsetWork[work.Length];
            var ready = new Queue<int>();
            var children = new List<int>?[work.Length];
            var dependencies = new int[work.Length];
            var sourceHolds = new OffsetHolds((bool[])outputPoints.Clone(), (bool[])outputRadii.Clone(), outputArcs);
            CompleteHolds = sourceHolds;
            for (var index = 0; index < work.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var parents = new HashSet<int>();
                foreach (var piece in work[index].Pieces)
                {
                    if (piece.Value.Source.Kind == SketchCurveKind2d.Circle)
                        sourceHolds.Radii[piece.Value.Source.Index] = true;
                    HoldSourcePoint(piece.Source.Center);
                    HoldSourcePoint(piece.Source.Start);
                    HoldSourcePoint(piece.Source.End);
                    if (curveOwner.TryGetValue(piece.Value.Source, out var owner))
                        parents.Add(owner);
                }

                foreach (var parent in parents)
                    (children[parent] ??= []).Add(index);
                dependencies[index] = parents.Count;
                if (parents.Count == 0)
                    ready.Enqueue(index);

                void HoldSourcePoint(int point)
                {
                    if (point < 0)
                        return;
                    sourceHolds.Points[point] = true;
                    if (pointOwner.TryGetValue(point, out var parent))
                        parents.Add(parent);
                }
            }

            var count = 0;
            while (ready.TryDequeue(out var index))
            {
                cancellationToken.ThrowIfCancellationRequested();
                _ordered[count++] = work[index];
                if (children[index] is { } dependents)
                    foreach (var child in dependents)
                        if (--dependencies[child] == 0)
                            ready.Enqueue(child);
            }
            if (count != work.Length)
                throw new ArgumentException("An offset cannot depend on its own output through a curve or point.", nameof(offsets));

            OffsetPiece AddPiece(SketchSolveRequest2d geometry, SketchOffset2d offset, int owner, string parameter)
            {
                if (!(Math.Abs(offset.Distance) > ResidualTolerance && Math.Abs(offset.Distance) <= MaximumCoordinate) ||
                    !ContainsCurve(geometry, offset.Source) || !ContainsCurve(geometry, offset.Output) ||
                    offset.Source.Kind != offset.Output.Kind || offset.Source == offset.Output)
                    throw new ArgumentOutOfRangeException(parameter, "An offset needs a nonzero signed distance and two distinct curves of the same kind.");
                var source = Binding(geometry, offset.Source);
                var output = Binding(geometry, offset.Output);
                if (source.Center != output.Center)
                    throw new ArgumentException("A circular offset shares its source center.", parameter);
                if (offset.Output.Kind == SketchCurveKind2d.Segment)
                    _parallel.Add(SegmentPair(offset.Source.Index, offset.Output.Index));
                AddOutput(offset.Output, output, owner, parameter);
                return new(offset, source, output);
            }

            void AddOutput(SketchCurveRef2d curve, OffsetBinding output, int owner, string parameter)
            {
                if (!curveOwner.TryAdd(curve, owner))
                    throw new ArgumentException("Each offset output has one driver.", parameter);
                _outputs.Add(curve);
                if (curve.Kind == SketchCurveKind2d.Circle)
                {
                    outputRadii[curve.Index] = true;
                    return;
                }
                if (curve.Kind == SketchCurveKind2d.Arc)
                    outputArcs[curve.Index] = true;
                AddEndpoint(output.Start);
                AddEndpoint(output.End);

                void AddEndpoint(int point)
                {
                    if (pointOwner.TryGetValue(point, out var existing) && existing != owner)
                        throw new ArgumentException("An offset endpoint has one driver or is a shared joint in one chain.", parameter);
                    pointOwner[point] = owner;
                    outputPoints[point] = true;
                }
            }
        }

        public OffsetHolds OutputHolds { get; }
        public OffsetHolds CompleteHolds { get; }

        public bool OwnsPoint(int point) => (uint)point < (uint)OutputHolds.Points.Length && OutputHolds.Points[point];

        public bool OwnsCurve(SketchCurveRef2d curve) => _outputs.Contains(curve);

        public bool IsOffsetParallel(SegmentRelation2d relation) => relation.Kind == SegmentRelationKind.Parallel &&
            _parallel.Contains(SegmentPair(relation.First, relation.Second));

        public SketchCurveRef2d? Refresh(SketchPoint2d[] points, ReadOnlySpan<SketchSegment2d> segments,
            SketchCircle2d[] circles, ReadOnlySpan<SketchArc2d> arcs, CancellationToken cancellationToken)
        {
            foreach (var work in _ordered)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var first = work.Pieces[0].Value;
                if (first.Source.Kind == SketchCurveKind2d.Circle)
                {
                    if (!TryOffsetRadius(circles[first.Source.Index].Radius, first.Distance, out var radius))
                        return first.Output;
                    circles[first.Output.Index] = circles[first.Output.Index] with { Radius = radius };
                    continue;
                }

                if (work.Pieces.Length == 1)
                {
                    var source = Bind(segments, circles, arcs, first.Source);
                    var output = Bind(segments, circles, arcs, first.Output);
                    var reversedArc = first.Source.Kind == SketchCurveKind2d.Arc && !first.Forward;
                    if (!TryBuildSpan(points, first, source, out _, out var offset) ||
                        !Write(points, output.Start, reversedArc ? offset.End : offset.Start) ||
                        !Write(points, output.End, reversedArc ? offset.Start : offset.End))
                        return first.Output;
                    continue;
                }

                if (RefreshChain(work, points, segments, circles, arcs, cancellationToken) is { } failed)
                    return failed;
            }

            return null;
        }

        public SketchCurveRef2d? FindDrift(SketchSolveResult2d result, SketchPoint2d[] regeneratedPoints,
            SketchCircle2d[] regeneratedCircles)
        {
            foreach (var work in _ordered)
            {
                foreach (var piece in work.Pieces)
                {
                    var output = piece.Value.Output;
                    if (output.Kind == SketchCurveKind2d.Circle
                        ? Math.Abs(result.Circles[output.Index].Radius - regeneratedCircles[output.Index].Radius) > ResidualTolerance
                        : Changed(piece.Output.Start) || Changed(piece.Output.End))
                        return output;
                }
                foreach (var round in work.Rounds)
                    if (Changed(round.Binding.Start) || Changed(round.Binding.End))
                        return round.Curve;
            }

            return null;

            bool Changed(int index) => result.Points[index].Position.DistanceTo(regeneratedPoints[index].Position) > ResidualTolerance;
        }

        public static OffsetBinding Binding(SketchSolveRequest2d request, SketchCurveRef2d curve)
        {
            var binding = Bind(request.Segments, request.Circles, request.Arcs, curve);
            if ((binding.Center >= request.Points.Length) || (binding.Start >= request.Points.Length) ||
                (binding.End >= request.Points.Length) ||
                (curve.Kind == SketchCurveKind2d.Segment && (binding.Start < 0 || binding.End < 0 || binding.Start == binding.End)) ||
                (curve.Kind == SketchCurveKind2d.Arc && (binding.Center < 0 || binding.Start < 0 || binding.End < 0 ||
                    binding.Center == binding.Start || binding.Center == binding.End || binding.Start == binding.End)) ||
                (curve.Kind == SketchCurveKind2d.Circle && binding.Center < 0))
                throw new ArgumentOutOfRangeException(nameof(request), "An offset curve has invalid point bindings.");
            return binding;
        }

        private static OffsetBinding Bind(ReadOnlySpan<SketchSegment2d> segments, ReadOnlySpan<SketchCircle2d> circles,
            ReadOnlySpan<SketchArc2d> arcs, SketchCurveRef2d curve) => curve.Kind switch
        {
            SketchCurveKind2d.Segment => new(-1, segments[curve.Index].Start, segments[curve.Index].End),
            SketchCurveKind2d.Circle => new(circles[curve.Index].Center, -1, -1),
            SketchCurveKind2d.Arc => new(arcs[curve.Index].Center, arcs[curve.Index].Start, arcs[curve.Index].End),
            _ => throw new ArgumentOutOfRangeException(nameof(curve), "This offset needs a segment, circle, or arc."),
        };

        private static (int, int) SegmentPair(int first, int second) => first < second ? (first, second) : (second, first);

        private static bool Write(SketchPoint2d[] points, int index, Point2d position)
        {
            if (!IsCoordinateValid(position.X) || !IsCoordinateValid(position.Y))
                return false;
            points[index] = points[index] with { Position = position };
            return true;
        }

        private static bool TryBuildSpan(SketchPoint2d[] points, SketchOffset2d item, OffsetBinding binding,
            out OffsetSpan source, out OffsetSpan offset)
        {
            offset = default;
            var start = points[item.Forward ? binding.Start : binding.End].Position;
            var end = points[item.Forward ? binding.End : binding.Start].Position;
            source = new(start, end);
            if (item.Source.Kind == SketchCurveKind2d.Arc)
            {
                var center = points[binding.Center].Position;
                var a = start.OffsetFrom(center);
                var b = end.OffsetFrom(center);
                var radius = item.Forward ? a.Length : b.Length;
                if (!a.TryUnitize(out var first) || !b.TryUnitize(out var second) ||
                    !TryOffsetRadius(radius, item.Forward ? item.Distance : -item.Distance, out var changed))
                    return false;
                source = new(start, end, center, radius, item.Forward);
                offset = new(new Line2d(center, first).Evaluate(changed), new Line2d(center, second).Evaluate(changed), center, changed, item.Forward);
                return true;
            }

            var along = end.OffsetFrom(start);
            if (along.LengthSquared <= ResidualTolerance || !LineSegment3d.TryCreate(Lift(start), Lift(end), out var segment))
                return false;
            try
            {
                var (curve, _) = CurveOffsets.CreateSimple(segment, -item.Distance);
                if (curve is not LineSegment3d line || along.Dot(new(line.End.X - line.Start.X, line.End.Y - line.Start.Y)) <= ResidualTolerance)
                    return false;
                offset = new(new(line.Start.X, line.Start.Y), new(line.End.X, line.End.Y));
                return true;
            }
            catch (ArithmeticException)
            {
                return false;
            }
        }

        private static Point3d Lift(Point2d point) => new(point.X, point.Y, 0);

        private static bool TryOffsetRadius(double start, double distance, out double radius)
        {
            radius = 0;
            if (!(start - distance > ResidualTolerance && start - distance <= MaximumCoordinate) ||
                !Circle3d.TryCreate(default, start, out var circle))
                return false;
            var (curve, _) = CurveOffsets.CreateSimple(circle, -distance, ResidualTolerance);
            if (curve is not Circle3d offset)
                return false;
            radius = offset.Radius;
            return true;
        }
    }
}
