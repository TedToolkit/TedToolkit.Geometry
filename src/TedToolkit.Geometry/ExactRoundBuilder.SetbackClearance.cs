// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts springs_on_faces and pieces_hold in blend/blend_corner/setback.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record SetbackFaceObstacles(BrepEdgeId[] Edges, SetbackPieceObstacle[] Geometry, BrepEdgeId? Unresolved);

    private static SetbackFaceObstacles[] ReadSetbackFaceObstacles(Brep body, BrepFaceId[] faces, BrepVertexId vertex, double tolerance)
    {
        var result = new SetbackFaceObstacles[faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            var edges = new List<BrepEdgeId>();
            var obstacles = new List<SetbackPieceObstacle>();
            var seen = new HashSet<BrepEdgeId>();
            BrepEdgeId? unresolved = null;
            foreach (var loop in body.GetFace(faces[i]).Loops)
            foreach (var use in body.GetLoop(loop).Edges)
            {
                var edge = body.GetEdge(use.Edge);
                if (!seen.Add(use.Edge) || Touches(edge, vertex))
                    continue;
                if (!SetbackPieceObstacle.TryCreate(edge, tolerance + edge.Tolerance, out var obstacle))
                {
                    unresolved ??= use.Edge;
                    continue;
                }
                edges.Add(use.Edge);
                obstacles.Add(obstacle);
            }
            result[i] = new(edges.ToArray(), obstacles.ToArray(), unresolved);
        }
        return result;
    }

    private static bool CheckSetbackFaceClearance(SetbackPlacement placement, SetbackFace[] faces, BrepFaceId[] faceIds,
        SetbackSpring[] springs, SetbackFaceObstacles[] obstacles, double tolerance, out CurvedSetbackLimit? limit)
    {
        limit = null;
        var cycle = placement.Cycle;
        for (var i = 0; i < cycle.Length; i++)
        {
            var supportIndex = cycle[i].FaceIndex;
            var face = obstacles[supportIndex];
            if (face.Unresolved is { } unknown)
            {
                limit = new(CurvedSetbackLimitKind.SpringLeaves, unknown, 0) { Face = faceIds[supportIndex] };
                return false;
            }
            for (var j = 0; j < face.Geometry.Length; j++)
            {
                var obstacle = face.Geometry[j];
                var spring = springs[i];
                if (!SetbackBoundaryClearance.IsClear(spring.FromFirst.Curve.ControlPoints, obstacle.Pieces, obstacle.Gap) ||
                    !SetbackBoundaryClearance.IsClear(spring.FromSecond.Curve.ControlPoints, obstacle.Pieces, obstacle.Gap))
                {
                    limit = new(CurvedSetbackLimitKind.SpringLeaves, face.Edges[j], 0) { Face = faceIds[supportIndex] };
                    return false;
                }
            }
        }

        for (var i = 0; i < cycle.Length; i++)
        {
            var side = cycle[i];
            var previous = cycle[(i + cycle.Length - 1) % cycle.Length];
            var face = obstacles[side.FaceIndex];
            var piece = ReadSetbackPiece(faces[side.FaceIndex], placement.Runs[side.RoundIndex], placement.Runs[previous.RoundIndex],
                springs[i], tolerance);
            if (piece is null)
                return false;
            if (piece.Decide(face.Geometry, out var rejected) == SetbackPieceDecision.Clear)
                continue;
            if (rejected >= 0)
                limit = new(CurvedSetbackLimitKind.PieceHoldsEdge, face.Edges[rejected], 0) { Face = faceIds[side.FaceIndex] };
            return false;
        }
        return true;
    }

    private static SetbackCornerPiece? ReadSetbackPiece(SetbackFace support, SetbackEdgeRun after, SetbackEdgeRun before,
        SetbackSpring spring, double tolerance)
    {
        var first = spring.FromFirst.Curve;
        var second = spring.FromSecond.Curve;
        if (!TryReadSetbackTrace(support, after, first.Evaluate(0), tolerance, out var firstTrace) ||
            !TryReadSetbackTrace(support, before, second.Evaluate(0), tolerance, out var secondTrace))
            return null;
        var piece = new SetbackCornerPiece(spring.Plane);
        Array.Reverse(secondTrace.Controls);
        return AddRun(after, reverse: false) && piece.TryAdd(firstTrace.Controls, firstTrace.PositionError) &&
            piece.TryAdd(first.ControlPoints) && piece.TryAdd(second.Reverse().ControlPoints) &&
            piece.TryAdd(secondTrace.Controls, secondTrace.PositionError) && AddRun(before, reverse: true) ? piece : null;

        bool AddRun(SetbackEdgeRun run, bool reverse)
        {
            var flipped = run.Reversed ^ reverse;
            var parts = run.Path.Pieces;
            for (var i = 0; i < parts.Length; i++)
                if (!piece.TryAddSpan(parts[flipped ? parts.Length - 1 - i : i], flipped, run.Path.Gap))
                    return false;
            return true;
        }
    }

    private static bool TryReadSetbackTrace(SetbackFace support, SetbackEdgeRun run, Point3d contact,
        double tolerance, out SetbackSectionTrace trace)
    {
        var normal = run.Tangent;
        var chord = contact.OffsetFrom(run.Station);
        var axial = chord.Dot(normal);
        // The conical contact of a ball on a curved spine can leave the sharp guide's station plane.
        // Join the actual endpoints in the nearest section plane containing the chord.
        if (support.Surface is ConeSurface3d && Math.Abs(axial) > tolerance &&
            chord.TryNormalizeDirection(out var direction))
            normal = normal.Subtract(direction.Scale(normal.Dot(direction)));
        return SetbackSectionTrace.TryCreate(support, normal, run.Station, contact, tolerance, out trace);
    }
}
