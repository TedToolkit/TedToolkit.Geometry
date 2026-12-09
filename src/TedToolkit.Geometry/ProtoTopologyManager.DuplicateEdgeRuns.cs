// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts classified duplicate edge runs in boolean/topology_intersector/duplicate_edge_run.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    // Batches supplied traces before publishing any station from this face pair.
    internal ProtoFaceIntersectionResult RelateFaceIntersectionRuns(
        ReadOnlySpan<(ICurve3d Curve, ProtoFaceTrace First, ProtoFaceTrace Second)> traces,
        double tolerance, CancellationToken cancellationToken = default)
    {
        ValidateTolerance(tolerance, nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        if (traces.IsEmpty)
            return new(ReadOnlyMemory<ProtoEdgeId>.Empty, ReadOnlyMemory<ProtoVertexId>.Empty, null);
        var first = (traces[0].First.Body, traces[0].First.Face);
        var second = (traces[0].Second.Body, traces[0].Second.Face);
        var pair = new PreparedFacePair(first, second, [], []);
        foreach (var (curve, a, b) in traces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((a.Body, a.Face) != first || (b.Body, b.Face) != second)
                throw new ArgumentException("All supplied traces must have the same ordered face pair.", nameof(traces));
            pair.Sections.Add((PrepareFaceIntersection(curve, a, b, tolerance, cancellationToken), false));
        }
        DropDuplicateEdgeRuns(pair, tolerance, cancellationToken);
        return ApplyFacePair(pair, tolerance, cancellationToken);
    }

    private static void DropDuplicateEdgeRuns(PreparedFacePair pair, double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (pair.Sections.Count < 2 || pair.Sections.Any(section => section.Coincident))
            return;

        var full = new Dictionary<(bool IsFirst, BrepEdgeId Id), List<DuplicateRunMate>>();
        foreach (var (section, _) in pair.Sections)
            for (var i = 0; i < section.Pieces.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var piece = section.Pieces[i];
                if (TryReadDuplicateRun(pair.First, section, piece, true, out var a) && a.IsWhole)
                    AddMate(true, a, section, i);
                if (TryReadDuplicateRun(pair.Second, section, piece, false, out var b) && b.IsWhole)
                    AddMate(false, b, section, i);
            }

        var drops = new List<(PreparedFaceIntersection Section, HashSet<PreparedFaceEdge> Pieces)>();
        foreach (var (section, _) in pair.Sections)
        {
            var rejected = new HashSet<PreparedFaceEdge>();
            foreach (var piece in section.Pieces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (CanDrop(section, piece, true, pair.First, pair.Second) ||
                    CanDrop(section, piece, false, pair.Second, pair.First))
                    rejected.Add(piece);
            }
            if (rejected.Count != 0)
                drops.Add((section, rejected));
        }

        // A whole-edge mate cannot itself be dropped. Keep a removed piece's
        // endpoint if another interval of that trace still needs it.
        foreach (var (section, pieces) in drops)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var unused = new HashSet<FaceIntersectionStation>();
            foreach (var piece in pieces)
            {
                unused.Add(piece.Start);
                unused.Add(piece.End);
            }
            section.Pieces.RemoveAll(pieces.Contains);
            foreach (var piece in section.Pieces)
            {
                unused.Remove(piece.Start);
                unused.Remove(piece.End);
            }
            foreach (var station in unused)
                section.Contacts.Remove(station);
        }

        void AddMate(bool first, DuplicateRunOnEdge run, PreparedFaceIntersection section, int index)
        {
            var key = (first, run.Edge);
            if (!full.TryGetValue(key, out var mates))
                full.Add(key, mates = []);
            mates.Add(new(section, index, run));
        }

        bool CanDrop(PreparedFaceIntersection section, PreparedFaceEdge piece, bool first,
            (Brep Body, BrepFaceId Face) owner, (Brep Body, BrepFaceId Face) peer)
        {
            if (!TryReadDuplicateRun(owner, section, piece, first, out var run) || run.IsWhole ||
                IsVertexEdgeVertex(section, piece, !first) ||
                !full.TryGetValue((first, run.Edge), out var mates))
                return false;
            var edge = owner.Body.GetEdge(run.Edge);
            try
            {
                foreach (var mate in mates)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!ReferenceEquals(section, mate.Section) &&
                        KeepsDuplicateRunPeer(section, piece, mate, owner, peer, first) &&
                        CertifiesDuplicateRun(owner, peer, section, piece, edge, run, mate, first, tolerance, cancellationToken))
                        return true;
                }
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }
            return false;
        }
    }

    private static bool TryReadDuplicateRun((Brep Body, BrepFaceId Face) owner, PreparedFaceIntersection section,
        PreparedFaceEdge piece, bool first, out DuplicateRunOnEdge run)
    {
        run = default;
        var middle = ReadSide(piece.Sources, first);
        var start = ReadSide(section.Contacts[piece.Start].Sources, first);
        var end = ReadSide(section.Contacts[piece.End].Sources, first);
        if (!IsOwnedBy(middle, owner) || !IsOwnedBy(start, owner) || !IsOwnedBy(end, owner) ||
            middle.Witness.Vertex.HasValue || middle.Witness.Edge is not { } id ||
            !owner.Body.GetFaceEdgeIds(owner.Face).Contains(id))
            return false;
        var edge = owner.Body.GetEdge(id);
        if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b ||
            !(edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length)) ||
            !ReadEnd(start, out var from) || !ReadEnd(end, out var to) || from == to ||
            middle.Witness.EdgeParameter is not { } center || !IsInterior(new(from, to), center))
            return false;
        run = new(id, from, to, start.Witness.Vertex.HasValue && end.Witness.Vertex.HasValue);
        return true;

        bool ReadEnd(ProtoBoundaryContact contact, out double station)
        {
            station = 0;
            if (contact.Witness.Vertex is { } vertex)
            {
                if (vertex != a && vertex != b)
                    return false;
                station = vertex == a ? edge.Interval.Min : edge.Interval.Max;
                return true;
            }
            if (contact.Witness.Edge != id || contact.Witness.EdgeParameter is not { } parameter ||
                !IsInterior(edge.Interval, parameter))
                return false;
            station = parameter;
            return true;
        }
    }

    private static bool KeepsDuplicateRunPeer(PreparedFaceIntersection section, PreparedFaceEdge piece,
        DuplicateRunMate mate, (Brep Body, BrepFaceId Face) owner, (Brep Body, BrepFaceId Face) peer, bool first)
    {
        var other = ReadSide(piece.Sources, !first);
        var whole = mate.Section.Pieces[mate.Index];
        var otherWhole = ReadSide(whole.Sources, !first);
        if (!IsOwnedBy(other, peer) || !IsOwnedBy(otherWhole, peer) || !other.HasSameEntity(otherWhole) ||
            other.Witness.Vertex.HasValue)
            return false;

        return KeepsEnd(piece.Start) && KeepsEnd(piece.End);

        bool KeepsEnd(FaceIntersectionStation station)
        {
            var end = section.Contacts[station];
            var target = ReadSide(end.Sources, !first);
            if (!IsOwnedBy(target, peer))
                return false;
            if (target.IsOnFace)
                return true;
            // Only the whole mate's own endpoints are guaranteed to survive
            // the batch. A neighboring partial interval can also be dropped.
            return Matches(whole.Start) || Matches(whole.End);

            bool Matches(FaceIntersectionStation site)
            {
                var contact = mate.Section.Contacts[site];
                var existing = ReadSide(contact.Sources, !first);
                if (!IsOwnedBy(existing, peer) || !target.HasSameEntity(existing))
                    return false;
                if (target.Witness.Vertex.HasValue)
                    return true;
                if (target.Witness.Edge is not { } id || !peer.Body.GetFaceEdgeIds(peer.Face).Contains(id))
                    return false;
                var edge = peer.Body.GetEdge(id);
                if (CurveGapQueries.TryBoundPointDistance(end.Guide, contact.Guide, out var separation) && separation <= edge.Tolerance)
                    return true;

                var a = ReadSide(end.Sources, first);
                var b = ReadSide(contact.Sources, first);
                if (!IsOwnedBy(a, owner) || !IsOwnedBy(b, owner) || a.Witness.Vertex is not { } vertex || b.Witness.Vertex != vertex)
                    return false;
                var source = owner.Body.GetVertex(vertex);
                return CurveGapQueries.TryBoundPointDistance(end.Guide, source.Point, out var runGap) && runGap <= source.Tolerance &&
                    CurveGapQueries.TryBoundPointDistance(contact.Guide, source.Point, out var wholeGap) && wholeGap <= source.Tolerance;
            }
        }
    }

    private static bool CertifiesDuplicateRun((Brep Body, BrepFaceId Face) owner, (Brep Body, BrepFaceId Face) peer,
        PreparedFaceIntersection section, PreparedFaceEdge piece, BrepEdge edge, DuplicateRunOnEdge run,
        DuplicateRunMate mate, bool first, double tolerance, CancellationToken cancellationToken)
    {
        var whole = mate.Section.Pieces[mate.Index];
        var direction = mate.Run.From < mate.Run.To;
        var from = MateStation(run.From);
        var to = MateStation(run.To);
        var covered = new ParameterInterval(from, to);
        var mid = tolerance / 8;
        if (!(mid > 0 && covered.Length > 0) || !whole.Interval.Contains(covered.Min) || !whole.Interval.Contains(covered.Max) ||
            !mate.Section.Curve.TryBoundCorrespondenceGap(whole.Interval, edge.Curve, edge.Interval, out var full,
                reverseSecond: !direction, cancellationToken: cancellationToken) || full > mid ||
            !section.Curve.TryBoundCorrespondenceGap(piece.Interval, edge.Curve, new(run.From, run.To), out var partial,
                reverseSecond: run.From > run.To, cancellationToken: cancellationToken) || partial > mid ||
            !section.Curve.TryBoundCorrespondenceGap(piece.Interval, mate.Section.Curve, covered, out var common,
                reverseSecond: from > to, cancellationToken: cancellationToken) || common > mid)
            return false;

        // Exact paired affine UV charts prevent a spatially coincident curve
        // on a different sheet of the same face from authorizing the drop.
        return CarriesSameTrace(owner, first) && CarriesSameTrace(peer, !first);

        double MateStation(double parameter)
        {
            var fraction = (parameter - edge.Interval.Min) / edge.Interval.Length;
            return whole.Interval.Evaluate(direction ? fraction : 1 - fraction);
        }

        bool CarriesSameTrace((Brep Body, BrepFaceId Face) face, bool isFirst)
        {
            var support = face.Body.GetFace(face.Face);
            if (support.ProceduralBlend is not null || support.ProceduralSweep is not null ||
                support.DraftedSurface is not null || support.OffsetDefinition is not null ||
                (isFirst ? section.FirstTrim : section.SecondTrim) is not ICurve3d runUv ||
                (isFirst ? mate.Section.FirstTrim : mate.Section.SecondTrim) is not ICurve3d wholeUv ||
                !TryReadAffineDuplicateUv(runUv, piece.Interval, out var a, out var b) ||
                !TryReadAffineDuplicateUv(wholeUv, covered, out var c, out var d) ||
                (from < to ? a != c || b != d : a != d || b != c))
                return false;

            return HasPairedClipLift(section.Curve, support.Surface, support.Plane, runUv, piece.Interval, mid, cancellationToken) &&
                HasPairedClipLift(mate.Section.Curve, support.Surface, support.Plane, wholeUv, covered, mid, cancellationToken);
        }
    }

    private static bool TryReadAffineDuplicateUv(ICurve3d curve, ParameterInterval interval, out Point3d a, out Point3d b)
    {
        a = default;
        b = default;
        // Prepared polynomial UVs use the planar wrapper whose homogeneous
        // embedding stores explicit unit weights, even for an affine line.
        if (curve is not BSplineCurve2d { Degree: 1 } polynomial ||
            polynomial.EmbeddedCurve.Extract(interval).ControlPoints is not
                [{ Weight: 1, Numerator: var start }, { Weight: 1, Numerator: var end }] || start == end ||
            start.Z != 0 || end.Z != 0)
            return false;
        a = new(start.X, start.Y, start.Z);
        b = new(end.X, end.Y, end.Z);
        return true;
    }

    private static bool IsVertexEdgeVertex(PreparedFaceIntersection section, PreparedFaceEdge piece, bool first) =>
        ReadSide(piece.Sources, first).Witness.Edge.HasValue &&
        ReadSide(section.Contacts[piece.Start].Sources, first).Witness.Vertex.HasValue &&
        ReadSide(section.Contacts[piece.End].Sources, first).Witness.Vertex.HasValue;

    private static bool IsOwnedBy(ProtoBoundaryContact contact, (Brep Body, BrepFaceId Face) owner) =>
        ReferenceEquals(contact.Body, owner.Body) && contact.Witness.Face == owner.Face;

    private readonly record struct DuplicateRunOnEdge(BrepEdgeId Edge, double From, double To, bool IsWhole);
    private readonly record struct DuplicateRunMate(PreparedFaceIntersection Section, int Index, DuplicateRunOnEdge Run);
}
