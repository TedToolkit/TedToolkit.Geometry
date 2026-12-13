// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the zero-setback ConcaveNByN corner in blend/fillet_corner/topology/concave_nxn.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundAllConcaveLPrismEdges(Brep source, ReadOnlySpan<BrepEdgeRound> rounds, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        if ((source.Faces.Length, source.Edges.Length, source.Vertices.Length) != (8, 18, 12) || rounds.Length != 18)
            return false;
        var radius = rounds[0].Radius;
        Span<bool> selected = stackalloc bool[18];
        selected.Clear();
        foreach (var round in rounds)
        {
            if (round.Radius != radius || (uint)round.Edge.Index >= (uint)selected.Length || selected[round.Edge.Index])
                return false;
            selected[round.Edge.Index] = true;
        }
        var allowance = Math.Max(source.Tolerance, tolerance);
        foreach (var vertex in source.Vertices)
        {
            if (vertex.MassAttribute is not null)
                return false;
            allowance = Math.Max(allowance, vertex.Tolerance);
        }
        foreach (var edge in source.Edges)
        {
            if (edge is not { CurveLabel: null, MassAttribute: null })
                return false;
            allowance = Math.Max(allowance, edge.Tolerance);
        }
        foreach (var face in source.Faces)
            allowance = Math.Max(allowance, face.Tolerance);
        if (!(radius * (Math.Sqrt(2) - 1) > allowance))
            return false;

        try
        {
            if (!TryReadTaperFaces(source, tolerance, out var faces) ||
                faces.Any(face => source.GetFace(face.Id) is not
                    { Plane: not null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null }) ||
                !source.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !source.CheckOutwardSolid(cancellationToken: token).IsOutward ||
                !TryReadConcaveLPrism(source, faces, radius, allowance, token, out var prism) ||
                !TryInsertOpenRound(source, prism.ReflexGuide, radius, out var upright, out var band, tolerance) ||
                upright.GetFace(band) is not { SurfaceLabel: CylinderFaceLabel cylinder } uprightFace)
                return false;

            return source.TryAssembleAllConcaveLPrismRounds(prism, radius, tolerance, uprightFace.NurbsForm, cylinder, token, out rounded);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadConcaveLPrism(Brep source, PlanarTaperFace[] faces, double radius, double allowance,
        CancellationToken token, [NotNullWhen(true)] out ConcaveLPrismOutline? prism)
    {
        prism = null;
        if (faces.Where(face => face.Corners.Length == 6).ToArray() is not [var near, var far] ||
            faces.Any(face => face.Id != near.Id && face.Id != far.Id && face.Corners.Length != 4))
            return false;
        var axis = near.Inward;
        var height = far.Corners[0].OffsetFrom(near.Corners[0]).Dot(axis);
        var diameter = 2 * radius;
        if (!(height - diameter > allowance) || -far.Inward.Dot(axis) < 1 - AngularRoundoff)
            return false;

        var outline = (Point3d[])near.Corners.Clone();
        if (!outline.All(point => far.Corners.Count(end => Near(point.Along(axis, height), end)) == 1) ||
            !far.Corners.All(point => outline.Count(start => Near(start.Along(axis, height), point)) == 1))
            return false;
        var tangents = new Vector3d[outline.Length];
        if (!ReadTurns())
            return false;
        var negativeTurns = Enumerable.Range(0, outline.Length).Count(i => Turn(i) < 0);
        if (negativeTurns == outline.Length - 1)
        {
            Array.Reverse(outline);
            if (!ReadTurns())
                return false;
        }
        else if (negativeTurns != 1)
            return false;
        var reflex = Enumerable.Range(0, 6).Where(i => Turn(i) < 0).ToArray();
        if (reflex is not [var at])
            return false;

        var walls = new BrepFaceId[6];
        var usedWalls = new HashSet<BrepFaceId>();
        for (var i = 0; i < outline.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var a = outline[i];
            var b = outline[(i + 1) % outline.Length];
            var into = axis.Cross(tangents[i]);
            var topA = a.Along(axis, height);
            var topB = b.Along(axis, height);
            if (faces.Where(face => face.Corners.Length == 4 && face.Inward.Dot(into) >= 1 - AngularRoundoff &&
                    HasCorner(face, a) && HasCorner(face, b) && HasCorner(face, topA) && HasCorner(face, topB)).ToArray()
                is not [var wall] || !usedWalls.Add(wall.Id))
                return false;
            walls[i] = wall.Id;
        }

        var before = walls[(at + walls.Length - 1) % walls.Length];
        var after = walls[at];
        var corner = outline[at];
        var tip = corner.Along(axis, height);
        var guides = new List<BrepEdgeId>();
        foreach (var first in faces[before.Index].Uses)
        {
            var edge = source.GetEdge(first.Edge);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                !faces[after.Index].Uses.Any(use => use.Edge == first.Edge))
                continue;
            var a = source.GetVertex(start).Point;
            var b = source.GetVertex(end).Point;
            if (Near(a, corner) && Near(b, tip) || Near(b, corner) && Near(a, tip))
                guides.Add(first.Edge);
        }
        if (guides is not [var guide])
            return false;
        prism = new(outline, walls, near.Id, far.Id, axis, height, guide);
        return true;

        bool ReadTurns()
        {
            for (var i = 0; i < outline.Length; i++)
            {
                var step = outline[(i + 1) % outline.Length].OffsetFrom(outline[i]);
                if (!(step.Length - diameter > allowance) || !step.TryNormalizeDirection(out tangents[i]) ||
                    Math.Abs(tangents[i].Dot(axis)) > AngularRoundoff)
                    return false;
            }
            return Enumerable.Range(0, 6).All(i => Math.Abs(Turn(i)) >= 1 - AngularRoundoff);
        }

        double Turn(int i) => tangents[(i + tangents.Length - 1) % tangents.Length].Cross(tangents[i]).Dot(axis);
        bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= allowance;
        bool HasCorner(PlanarTaperFace face, Point3d corner) => face.Corners.Count(point => Near(point, corner)) == 1;
    }
}

internal sealed record ConcaveLPrismOutline(Point3d[] Corners, BrepFaceId[] Walls, BrepFaceId NearCap, BrepFaceId FarCap,
    Vector3d Axis, double Height, BrepEdgeId ReflexGuide);
