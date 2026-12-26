// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class PlanarProfileBoolean
{
    private sealed partial class ProfileArrangement
    {
        // solidcore-kernel/src/prism/sheet.rs::loops_apart, holes_apart and
        // solidcore-ops/src/prism.rs::apart_regions_working, apart_face_working.
        // Only replace a Boolean when at least two simple loops are certified.
        private const double Clearance = .1;
        private const double Padding = Clearance / 100;

        private bool[] IsolatedLoops(IReadOnlyList<PlanarProfileLoop> loops)
        {
            var boxes = loops.Select(LoopBounds).ToArray();
            var order = Enumerable.Range(0, boxes.Length).OrderBy(i => boxes[i].Min.X).ToArray();
            var free = new bool[loops.Count];
            Array.Fill(free, true);
            for (var i = 0; i < order.Length; i++)
            {
                var a = order[i];
                for (var j = i + 1; j < order.Length; j++)
                {
                    CheckWork();
                    var b = order[j];
                    if (boxes[b].Min.X > boxes[a].Max.X + Clearance)
                        break;
                    if (CellGridBoundaryIndex.Overlaps(boxes[a], boxes[b], Clearance))
                        free[a] = free[b] = false;
                }
            }
            return free;
        }

        private static Bounds2d PaddedBounds(PlanarProfileSegment segment)
        {
            var bounds = new ProfileEdge(segment).Bounds;
            return new(bounds.Min.X - Padding, bounds.Min.Y - Padding, bounds.Max.X + Padding, bounds.Max.Y + Padding);
        }

        private static Bounds2d LoopBounds(PlanarProfileLoop loop)
        {
            var box = Bounds2d.Empty;
            foreach (var segment in loop.Segments)
            {
                var bounds = PaddedBounds(segment);
                box = box.Include(bounds.Min).Include(bounds.Max);
            }
            return box;
        }

        private ImmutableArray<PlanarProfileRegion> JoinRegions(List<ImmutableArray<PlanarProfileRegion>> operands)
        {
            if (_join > Clearance || operands.Count < 2 || operands.Any(part => part.Length != 1 || !part[0].Holes.IsDefaultOrEmpty))
                return Unite(operands);

            var loops = operands.Select(part => part[0].Outer).ToArray();
            var free = IsolatedLoops(loops);
            var separate = ImmutableArray.CreateBuilder<PlanarProfileRegion>();
            var rest = new List<ImmutableArray<PlanarProfileRegion>>();
            for (var i = 0; i < loops.Length; i++)
            {
                if (free[i] && loops[i].HasSelfIntersections(_contact, cancellationToken: _cancellation) == false)
                    separate.Add(operands[i][0]);
                else
                    rest.Add(operands[i]);
            }
            if (separate.Count < 2)
                return Unite(operands);
            rest.Insert(0, separate.ToImmutable());
            return Unite(rest);
        }

        private ImmutableArray<PlanarProfileRegion> SubtractHoles(ImmutableArray<PlanarProfileRegion> positive,
            ImmutableArray<PlanarProfileLoop> holes)
        {
            if (_join > Clearance || positive.Length != 1 || !positive[0].Holes.IsDefaultOrEmpty || holes.Length < 2)
                return Subtract(positive, holes);

            var outer = positive[0].Outer;
            var sides = outer.Segments.Select(PaddedBounds).ToArray();
            var free = IsolatedLoops(holes);
            var separate = new List<PlanarProfileLoop>();
            var rest = new List<PlanarProfileLoop>();
            for (var i = 0; i < holes.Length; i++)
            {
                var hole = holes[i];
                CheckWork();
                var box = LoopBounds(hole);
                if (free[i] && sides.All(side => !CellGridBoundaryIndex.Overlaps(side, box, Clearance)) &&
                    outer.Contains(hole.Segments[0].Start) == true &&
                    hole.HasSelfIntersections(_contact, cancellationToken: _cancellation) == false)
                    separate.Add(hole);
                else
                    rest.Add(hole);
            }
            if (separate.Count < 2 || outer.HasSelfIntersections(_contact, cancellationToken: _cancellation) != false)
                return Subtract(positive, holes);
            var sheet = new PlanarProfileRegion(outer, [.. separate.Select(AsHole)]);
            return Subtract([sheet], rest);
        }

        private ImmutableArray<PlanarProfileRegion> Subtract(ImmutableArray<PlanarProfileRegion> material,
            IEnumerable<PlanarProfileLoop> remaining)
        {
            var negative = Unite(remaining.Select(AsOperand).ToList());
            return Combine(material, negative, PlanarBooleanOperation.Difference);
        }

        private PlanarProfileLoop AsHole(PlanarProfileLoop hole)
        {
            var expanded = AsOperand(hole)[0].Outer;
            return new([.. expanded.Segments.Reverse().Select(segment =>
            {
                var reversed = segment.Reverse();
                _history?.Copy(segment, reversed);
                return reversed;
            })]);
        }
    }
}
