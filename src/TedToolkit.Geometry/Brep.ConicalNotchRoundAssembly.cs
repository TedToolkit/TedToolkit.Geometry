// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replaces the sharp notch rim with the paired section turns of blend/fillet_executive/p3.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryAssembleConicalNotchRound(BrepFaceId cap, BrepFaceId cone, BrepFaceId notch, BrepEdgeId coneGuide,
        IReadOnlyList<BrepEdgeId> notchGuides, BrepEdgeId notchMiddle, BrepEdgeId firstSide, BrepEdgeId secondSide,
        double radius, double tolerance, [NotNullWhen(true)] out Brep? result, CancellationToken cancellationToken = default)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            !_regions.All(region => region.Shells.Length == 1) || _shells.Length != 2 ||
            _shells.Any(shell => shell.Faces.Length != _faces.Length || shell.AuthoredFaces.Length != shell.Faces.Length ||
                !shell.WireEdges.IsEmpty || shell.Vertex.HasValue) ||
            (uint)cap.Index >= (uint)_faces.Length || (uint)cone.Index >= (uint)_faces.Length ||
            (uint)notch.Index >= (uint)_faces.Length || (uint)coneGuide.Index >= (uint)_edges.Length ||
            (uint)firstSide.Index >= (uint)_edges.Length || (uint)secondSide.Index >= (uint)_edges.Length ||
            notchGuides.Count < 1 || notchGuides.Any(edge => (uint)edge.Index >= (uint)_edges.Length) ||
            !notchGuides.Contains(notchMiddle) || GetFace(cap).Loops.Length != 1)
            return false;

        try
        {
            if (!ExactRoundBuilder.TryPrepareConicalNotchTurns(this, cap, cone, notch, coneGuide, notchMiddle, firstSide,
                    secondSide, radius, tolerance, out var turns, cancellationToken) ||
                !TryPrepareConicalNotchRetainedCap(cap, cone, notch, coneGuide, notchGuides.ToArray(), turns, tolerance,
                    out var capOpening, cancellationToken) ||
                !TryPrepareConicalNotchWallRails(cone, notch, coneGuide, notchMiddle, turns, tolerance,
                    out var wallRails, cancellationToken) ||
                !TryPrepareConicalNotchRetainedSide(cap, cone, notch, turns.First.HeldSide, out var first, cancellationToken) ||
                !TryPrepareConicalNotchRetainedSide(cap, cone, notch, turns.Second.HeldSide, out var second, cancellationToken))
                return false;

            var zone = Math.Min(tolerance, Tolerance);
            var vertices = _vertices.ToList();
            var edges = _edges.ToList();
            var loops = _loops.ToList();
            var faces = _faces.ToList();
            var a = AddTurn(turns.First, first);
            var b = AddTurn(turns.Second, second);
            var capConeRail = AddEdge(capOpening.ConeRail.CreateEdge(a.X, b.X, zone));
            var capNotchRail = AddEdge(capOpening.NotchRail.CreateEdge(a.X, b.X, zone));
            var coneRail = AddWallRail(wallRails.Cone, a.P, b.P);
            var notchRail = AddWallRail(wallRails.Notch, a.S, b.S);
            if (!TryRewriteConicalNotchRetainedWallLoops(cap, cone, notch, coneGuide, notchGuides, turns, wallRails,
                    first, second, a.S, b.S,
                    new(a.Lower, turns.First.BetweenConeAndNotchRound.FirstTrim),
                    new(b.Lower, turns.Second.BetweenConeAndNotchRound.FirstTrim),
                    [new(coneRail, wallRails.Cone.WallTrim)], [new(notchRail, wallRails.Notch.WallTrim)], edges, zone,
                    out var walls, cancellationToken))
                return false;

            var capLoop = capOpening.CreateLoop(capConeRail, capNotchRail);
            var coneUse = ReadOutwardFaceUse(cone);
            var notchUse = ReadOutwardFaceUse(notch);
            var firstRoundLoop = new BrepLoopId(loops.Count);
            var secondRoundLoop = new BrepLoopId(loops.Count + 1);
            if (!TryPrepareConicalNotchRoundFaces(turns, edges,
                    [
                        RoundRail(capLoop, capConeRail, capOpening.ConeRail.RoundTrim, capOpening.Outward),
                        RoundRail(walls.Cone.Loop, coneRail, wallRails.Cone.RoundTrim, coneUse),
                    ],
                    [
                        RoundRail(capLoop, capNotchRail, capOpening.NotchRail.RoundTrim, capOpening.Outward),
                        RoundRail(walls.Notch.Loop, notchRail, wallRails.Notch.RoundTrim, notchUse),
                    ],
                    new(a.Upper, a.Lower, RunsForward(ReadTrim(walls.Cone.Loop, a.Lower), coneUse)),
                    new(b.Upper, b.Lower, RunsForward(ReadTrim(walls.Cone.Loop, b.Lower), coneUse)),
                    firstRoundLoop, secondRoundLoop, cancellationToken, out var roundFaces) ||
                roundFaces is null)
                return false;

            loops[capOpening.Loop.Index] = capLoop;
            loops[walls.Cone.Id.Index] = walls.Cone.Loop;
            loops[walls.Notch.Id.Index] = walls.Notch.Loop;
            loops.Add(roundFaces.ConeLoop);
            loops.Add(roundFaces.NotchLoop);
            var coneRound = new BrepFaceId(faces.Count);
            faces.Add(roundFaces.ConeFace);
            var notchRound = new BrepFaceId(faces.Count);
            faces.Add(roundFaces.NotchFace);

            var shells = _shells.Select(shell =>
            {
                var material = !_regions[shell.Region.Index].IsVoid;
                return new BrepShell(shell.Region,
                    [.. shell.Faces,
                        new(coneRound, roundFaces.ConeFace.FirstSideIsReversed ^ material),
                        new(notchRound, roundFaces.NotchFace.FirstSideIsReversed ^ material)]);
            }).ToArray();
            var radial = new BrepEdgeUseReference[]?[edges.Count];
            var consumed = notchGuides.Append(coneGuide).ToHashSet();
            for (var i = 0; i < _edges.Length; i++)
            {
                if (consumed.Contains(new(i)) || GetAuthoredRadialUses(i) is not { } original)
                    continue;
                radial[i] = new BrepEdgeUseReference[original.Length];
                for (var j = 0; j < original.Length; j++)
                {
                    var use = original[j];
                    var id = GetFace(use.Face).Loops[use.LoopIndex];
                    var trimSlot = id == walls.Cone.Id ? walls.Cone.OldTrimSlots[use.TrimIndex] :
                        id == walls.Notch.Id ? walls.Notch.OldTrimSlots[use.TrimIndex] : use.TrimIndex;
                    if (trimSlot < 0)
                        return false;
                    var held = loops[id.Index].GetTrim(trimSlot);
                    if (held.Edge != new BrepEdgeId(i) || held.IsReversed != use.IsUpper)
                        return false;
                    radial[i]![j] = use with { TrimIndex = trimSlot };
                }
            }
            var staged = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells,
                _regions, radial, tolerance: Tolerance);
            var closed = BrepStitcher.KeepFaces(staged, Enumerable.Repeat(true, faces.Count).ToArray(),
                out var edgeMap, out _, keepRadialOrder: true).ReanchorAuthoredRadialUses(cancellationToken);
            if (consumed.Any(edgeMap.ContainsKey) || closed.GetMaterialCensus() != (1, 0) ||
                !closed.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !closed.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;
            result = closed;
            return true;

            (BrepVertexId X, BrepVertexId P, BrepVertexId S, BrepEdgeId Upper, BrepEdgeId Lower) AddTurn(
                ExactRoundBuilder.ConicalNotchTurn turn, ConicalNotchRetainedSide held)
            {
                var upper = turn.BetweenRounds.Curve;
                var lower = turn.BetweenConeAndNotchRound.Curve;
                var x = AddVertex(upper.ControlPoints[0], zone);
                var p = AddVertex(upper.ControlPoints[^1], zone);
                var s = AddVertex(turn.HeldSide.Point, Math.Min(Tolerance, held.Parent.Tolerance > 0 ?
                    held.Parent.Tolerance : Tolerance));
                edges[held.Source.Index] = held.EdgeAt(s);
                var top = AddEdge(new(upper, new(upper.DomainStart, upper.DomainEnd), x, p) { Tolerance = zone });
                var bottom = AddEdge(new(lower, new(lower.DomainStart, lower.DomainEnd), p, s) { Tolerance = zone });
                return (x, p, s, top, bottom);
            }

            BrepVertexId AddVertex(Point3d point, double vertexZone)
            {
                var id = new BrepVertexId(vertices.Count);
                vertices.Add(new(point) { Tolerance = vertexZone });
                return id;
            }

            BrepEdgeId AddEdge(BrepEdge edge)
            {
                var id = new BrepEdgeId(edges.Count);
                edges.Add(edge);
                return id;
            }

            BrepEdgeId AddWallRail(ConicalNotchWallRail rail, BrepVertexId from, BrepVertexId to) =>
                AddEdge(new(rail.Curve, rail.Interval, rail.StartsAtFirst ? from : to, rail.StartsAtFirst ? to : from)
                    { Tolerance = zone });

            static ConicalNotchRoundRail RoundRail(BrepLoop owner, BrepEdgeId id, BSplineCurve2d parameters, BrepFaceUse outward)
            {
                var trim = ReadTrim(owner, id);
                return new(trim with { ParameterCurve = parameters }, RunsForward(trim, outward));
            }

            static BrepTrim ReadTrim(BrepLoop loop, BrepEdgeId id) =>
                Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).Single(trim => trim.Edge == id);

            static bool RunsForward(BrepTrim trim, BrepFaceUse outward) => trim.IsReversed == outward.IsReversed;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }
}
