// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sweep/topology_sweep.rs::{set_same,set_higher,select_topology_to_keep}.

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    internal enum SweepEntityKind { Vertex, Edge, Face }

    internal readonly record struct SweepEntityIdentity(SweepEntityKind Kind, int Index)
    {
        internal SweepEntityIdentity(BrepVertexId vertex) : this(SweepEntityKind.Vertex, vertex.Index) { }
        internal SweepEntityIdentity(BrepEdgeId edge) : this(SweepEntityKind.Edge, edge.Index) { }
        internal SweepEntityIdentity(BrepFaceId face) : this(SweepEntityKind.Face, face.Index) { }
    }

    internal sealed class SweepJoinChoices
    {
        private readonly Dictionary<SweepEntityIdentity, SweepEntityIdentity> _toSame = [];
        private readonly Dictionary<SweepEntityIdentity, SweepEntityIdentity> _fromSame = [];
        private readonly Dictionary<SweepEntityIdentity, SweepEntityIdentity> _toHigher = [];
        private readonly Dictionary<SweepEntityIdentity, SweepEntityIdentity> _fromLower = [];

        internal void MarkSame(SweepEntityIdentity source, SweepEntityIdentity image)
        {
            if (_toSame.TryAdd(source, image))
                _fromSame[image] = source;
        }

        internal void MarkHigher(SweepEntityIdentity source, SweepEntityIdentity image)
        {
            if (source.Kind == SweepEntityKind.Vertex && _toHigher.ContainsKey(source))
                return;
            _toHigher[source] = image;
            _fromLower[image] = source;
        }

        internal bool KeepFirst(SweepEntityIdentity first, SweepEntityIdentity second)
        {
            if (_toSame.TryGetValue(first, out var imageOfFirst))
            {
                if (_toSame.ContainsKey(second))
                    throw new InvalidOperationException("Both stitch operands carry a swept image.");
                ResolveSelfImage(first, second, imageOfFirst);
                return true;
            }
            if (_toSame.TryGetValue(second, out var imageOfSecond))
            {
                ResolveSelfImage(second, first, imageOfSecond);
                return false;
            }
            if (Choose(_fromSame, "Both stitch operands are images of swept topology.") is { } cap)
                return cap;
            if (Choose(_fromLower, "Both stitch operands have a lower source.") is { } rail)
                return rail;
            return Choose(_toHigher, "Both stitch operands carry a higher image.") ?? true;

            void ResolveSelfImage(SweepEntityIdentity source, SweepEntityIdentity donor, SweepEntityIdentity image)
            {
                if (donor == image)
                {
                    _toSame.Remove(source);
                    _fromSame.Remove(donor);
                    MarkSame(source, source);
                }
            }

            bool? Choose(Dictionary<SweepEntityIdentity, SweepEntityIdentity> map, string ambiguous)
            {
                var hasFirst = map.ContainsKey(first);
                var hasSecond = map.ContainsKey(second);
                if (hasFirst && hasSecond)
                    throw new InvalidOperationException(ambiguous);
                return hasFirst || hasSecond ? hasFirst : null;
            }
        }
    }
}
