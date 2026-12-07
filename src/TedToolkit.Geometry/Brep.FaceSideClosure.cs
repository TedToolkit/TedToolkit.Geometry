// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts SolidCore's topology/topology_traverser.rs::closure_traversal_from_both_sides.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Determines whether the radial traversal from a face side stays separate from its opposite side.</summary>
    /// <param name="faceUse">Either orientation of a face in this snapshot.</param>
    /// <param name="cancellationToken">Cancels the radial traversal.</param>
    /// <returns>False if the starting face has an open boundary edge or the two radial walks meet.</returns>
    /// <remarks>Neighbors are determined by the radial edge-use cycles. A shared vertex alone creates no connection.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="InvalidOperationException">A visited edge occurrence is missing from its radial cycle.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool IsFaceSideClosed(BrepFaceUse faceUse, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (HasLaminaEdge(faceUse.Face))
            return false;

        BrepFaceUse mate = new(faceUse.Face, !faceUse.IsReversed);
        Queue<BrepFaceUse> first = new([faceUse]);
        Queue<BrepFaceUse> second = new([mate]);
        var reached = new byte[checked(2 * _faces.Length)];
        reached[SideIndex(faceUse)] = 1;
        reached[SideIndex(mate)] = 2;

        while (first.TryDequeue(out var side))
        {
            if (!Expand(side, first, 1))
                return false;
            if (!second.TryDequeue(out side))
                return true;
            if (!Expand(side, second, 2))
                return false;
        }
        return true;

        bool Expand(BrepFaceUse side, Queue<BrepFaceUse> queue, byte from)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loops = GetFace(side.Face).Loops;
            for (var i = 0; i < loops.Length; i++)
            {
                var loop = GetLoop(loops[i]);
                for (var j = 0; j < loop.TrimCount; j++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var trimIndex = side.IsReversed ? loop.TrimCount - 1 - j : j;
                    var trim = loop.GetTrim(trimIndex);
                    if (trim.Edge is not { } edge)
                        continue;
                    var cycle = GetRadialEdgeUses(edge);
                    var position = cycle.IndexOf(new BrepEdgeUseReference(side.Face, i, trimIndex, trim.IsReversed));
                    if (position < 0)
                        throw new InvalidOperationException("The face occurrence is missing from its edge's radial cycle.");

                    // Each sector pairs the first side of an occurrence with the opposite side of the next one.
                    var forward = side.IsReversed == trim.IsReversed;
                    var next = position == cycle.Length - 1 ? 0 : position + 1;
                    var previous = position == 0 ? cycle.Length - 1 : position - 1;
                    var adjacent = cycle[forward ? next : previous];
                    BrepFaceUse neighbor = new(adjacent.Face, adjacent.IsUpper != forward);
                    var index = SideIndex(neighbor);
                    if (reached[index] == from)
                        continue;
                    if (reached[index] != 0)
                        return false;
                    reached[index] = from;
                    queue.Enqueue(neighbor);
                }
            }
            return true;
        }

        static int SideIndex(BrepFaceUse use) => 2 * use.Face.Index + (use.IsReversed ? 1 : 0);
    }
}
