// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p7.rs::merge_shells and topology/shell.rs::transfer_children.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    // Sweep-local ownership uses physical face sides so changing a UV chart cannot reorder a shell.
    // Each shell ID keeps its producer identity until the final kernel snapshot is compacted.
    internal sealed class SweepShellWalk(BrepRegionId exterior)
    {
        private readonly Dictionary<BrepShellId, Shell> _shells = [];
        private readonly Dictionary<BrepFaceUse, BrepShellId> _owners = [];
        private readonly Dictionary<BrepRegionId, List<BrepShellId>> _regionShells = [];

        internal void Add(BrepShellId shell, BrepRegionId region, ReadOnlySpan<BrepFaceUse> members)
        {
            if (_shells.ContainsKey(shell) || members.ToArray().Distinct().Count() != members.Length)
                throw new InvalidOperationException("A source shell or face side appears more than once.");
            foreach (var member in members)
                if (_owners.ContainsKey(member))
                    throw new InvalidOperationException("A source face side already belongs to a shell.");
            _shells.Add(shell, new(region, [.. members]));
            if (!_regionShells.TryGetValue(region, out var inRegion))
                _regionShells.Add(region, inRegion = []);
            inRegion.Add(shell);
            foreach (var member in members)
                _owners.Add(member, shell);
        }

        // The supplied coedges come from one successfully glued edge in native paired-list order.
        // The caller retains the orientation of each physical side before UV chart swaps.
        internal void Glue(ReadOnlySpan<(BrepFaceUse Use, BrepFaceUse RadialPartner)> glued,
            Func<BrepShellId, bool> isInnerShell)
        {
            foreach (var (use, radial) in glued)
            {
                var remove = _owners[use];
                var keep = _owners[radial];
                if (remove == keep)
                    continue;
                // A transfer changes the subsequent coedges' shell owners; look them up for
                // each step and preserve the exact argument addressing of GlueEdgesGeneral.
                if (_shells[keep].Region != exterior && (_shells[remove].Region == exterior || isInnerShell(keep)))
                    (remove, keep) = (keep, remove);
                Transfer(remove, keep);
            }
        }

        internal void GlueAtVertices(ReadOnlySpan<BrepFaceUse> survivor, ReadOnlySpan<BrepFaceUse> donor)
        {
            var firstShells = ReadShells(survivor);
            var otherShells = ReadShells(donor);
            var pairs = new List<(BrepShellId Keep, BrepShellId Remove)>();
            foreach (var keep in firstShells)
                foreach (var remove in otherShells)
                    if (_shells[keep].Region == _shells[remove].Region)
                    {
                        pairs.Add((keep, remove));
                        break;
                    }
            if (pairs.Count == 0)
                throw new InvalidOperationException("A source vertex glue requires a common region.");

            // p5::glue_with_notification_identity first transfers the last common-region pair.
            // Earlier pairs transfer in discovery order unless they share that donor shell.
            var last = pairs[^1];
            if (last.Keep != last.Remove)
                Transfer(last.Remove, last.Keep);
            for (var i = 0; i < pairs.Count - 1; i++)
            {
                var pair = pairs[i];
                if (pair.Keep != pair.Remove && pair.Remove != last.Remove)
                    Transfer(pair.Remove, pair.Keep);
            }

            List<BrepShellId> ReadShells(ReadOnlySpan<BrepFaceUse> uses)
            {
                var ordered = new List<BrepShellId>();
                var seen = new HashSet<BrepShellId>();
                foreach (var use in uses)
                    if (seen.Add(_owners[use]))
                        ordered.Add(_owners[use]);
                return ordered;
            }
        }

        internal void RemoveFace(BrepFaceId face)
        {
            Remove(new(face, false));
            Remove(new(face, true));

            void Remove(BrepFaceUse use)
            {
                var owner = _owners[use];
                _shells[owner].Members.Remove(use);
                _owners.Remove(use);
            }
        }

        internal void Split(BrepShellId shell, BrepRegionId region, ReadOnlySpan<BrepFaceUse> orderedMoves)
        {
            // The source supplies the face-use traversal of the side isolated by region closing.
            // Validate all recorded ownership before moving any item, like move_faceuses_to_shell.
            var moves = orderedMoves.ToArray().Distinct().ToArray();
            if (_shells.ContainsKey(shell) || moves.Any(use => !_owners.ContainsKey(use)))
                throw new InvalidOperationException("A closed source shell has inconsistent face-side ownership.");
            foreach (var use in moves)
            {
                var owner = _owners[use];
                _shells[owner].Members.Remove(use);
                _owners.Remove(use);
            }
            Add(shell, region, moves);
        }

        internal ImmutableArray<BrepFaceUse> ReadSame(BrepShellId shell, ReadOnlySpan<bool> swappedCharts)
        {
            var sides = ImmutableArray.CreateBuilder<BrepFaceUse>();
            foreach (var use in _shells[shell].Members)
                if (use.IsReversed == swappedCharts[use.Face.Index])
                    sides.Add(use);
            return sides.ToImmutable();
        }

        internal ImmutableArray<BrepShellId> ReadExteriorShells() => [.. _regionShells[exterior]];

        internal ImmutableArray<BrepFaceUse> ReadMembers(BrepShellId shell) => [.. _shells[shell].Members];

        private void Transfer(BrepShellId remove, BrepShellId keep)
        {
            var moves = _shells[remove].Members;
            _shells[keep].Members.AddRange(moves);
            foreach (var use in moves)
                _owners[use] = keep;
            _regionShells[_shells[remove].Region].Remove(remove);
            _shells.Remove(remove);
        }

        private sealed record Shell(BrepRegionId Region, List<BrepFaceUse> Members);
    }
}
