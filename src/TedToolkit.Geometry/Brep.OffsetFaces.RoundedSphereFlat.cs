// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rounded spherical flat move in SolidCore #22811.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryMoveRoundedSphericalFlat(BrepFaceId face, double distance, double tolerance,
        CancellationToken cancellationToken, SupportOffsetLineage? lineage)
    {
        if (!ExactRoundBuilder.TryReadRoundedFlatSphere(this, face, tolerance, cancellationToken, out var sphere, out var round,
                out var pole) || ReadAxialCapPlane(GetFace(face), tolerance, allowCapRoundoff: true) is not { } cap ||
            ReadRoundPlane(face, sphere.Frame.Origin, tolerance) is not { } support ||
            support.Normal.Dot(sphere.Frame.ZAxis) <= 0 || support.Normal.Cross(sphere.Frame.ZAxis).Length * sphere.Radius > tolerance / 8)
            return null;
        var sourceTopology = ReadRoundedFlatTopology(this, face, sphere.Frame, tolerance / 8);
        if (sourceTopology is null)
            return null;

        var height = support.Level + distance;
        if (!double.IsFinite(height) || height == support.Level)
            throw new ArithmeticException("The rounded spherical flat displacement cannot be resolved.");
        var originalProjection = SphericalDiskProjection(GetFace(face).Surface, cap.Origin, support.Normal);
        if (height >= sphere.Radius - tolerance)
        {
            var geometry = new SphericalPlanarCapMove(sphere.Frame, sphere.Radius, -support.Level, false, cap.Origin,
                support.Normal, originalProjection);
            var largest = sphere.Radius - support.Level;
            var message = FormattableString.Invariant($"The displaced rounded flat reaches the opposite pole. The distance to that pole is {largest:R}.");
            if (IsPastSphericalSide(geometry, distance, Tolerance > 0 ? Tolerance : tolerance))
                throw new BrepOffsetPastSideException(message, face, distance, largest);
            throw new NotSupportedException(message);
        }

        if (height <= -sphere.Radius + tolerance)
            throw new InvalidOperationException("The displaced rounded flat consumes the spherical cell.");
        if (!ExactRoundBuilder.TryBuildRoundedFlatSphere(sphere, height, round, tolerance,
                cancellationToken, out var moved))
            throw new NotSupportedException("The displaced spherical flat cannot retain its complete round.");

        var represented = SphericalDiskProjection(moved.GetFace(new(1)).Surface, cap.Origin, support.Normal);
        if (!represented.IsFinite || !originalProjection.IsFinite ||
            (distance > 0 ? represented.Low <= originalProjection.High : represented.High >= originalProjection.Low))
            throw new ArithmeticException("The rounded spherical flat displacement cannot be resolved in world coordinates.");

        var targetTopology = ReadRoundedFlatTopology(moved, new(1), sphere.Frame, tolerance / 8);
        if (targetTopology is null)
            throw new NotSupportedException("The displaced spherical flat cannot preserve the source boundary roles.");

        // Carry each authored zone along its corresponding support, rail, seam, or junction.
        var faces = moved.Faces.ToArray();
        var faceOrigins = lineage is null ? null : new int[faces.Length][];
        for (var i = 0; i < faces.Length; i++)
        {
            var id = targetTopology.Faces[i].Index;
            var original = sourceTopology.Faces[i];
            faces[id] = faces[id].WithTolerance(GetFace(original).Tolerance);
            if (faceOrigins is not null)
                faceOrigins[id] = [original.Index];
        }
        var edges = moved.Edges.ToArray();
        var edgeOrigins = lineage is null ? null : new int[edges.Length][];
        for (var i = 0; i < edges.Length; i++)
        {
            var id = targetTopology.Edges[i].Index;
            var original = sourceTopology.Edges[i];
            edges[id] = edges[id] with { Tolerance = GetEdge(original).Tolerance };
            if (edgeOrigins is not null)
                edgeOrigins[id] = [original.Index];
        }
        if (GetEdge(sourceTopology.Meridian).CurveLabel is Circle3d meridian)
        {
            var id = targetTopology.Meridian.Index;
            if (!ExactRoundBuilder.MatchesRoundedFlatCircle(edges[id], meridian))
                throw new NotSupportedException("The displaced spherical flat cannot preserve the authored meridian circle.");
            edges[id] = edges[id] with { CurveLabel = meridian };
        }

        // The stationary pole survives even when the meridian has to be extended into a new chart.
        var vertices = moved.Vertices.ToArray();
        var poleId = targetTopology.Vertices[0].Index;
        if (pole.Point.OffsetFrom(vertices[poleId].Point).Length > tolerance / 8)
            throw new NotSupportedException("The displaced spherical flat cannot preserve the retained pole.");
        vertices[poleId] = pole;
        for (var i = 1; i < vertices.Length; i++)
        {
            var id = targetTopology.Vertices[i].Index;
            var authored = GetVertex(sourceTopology.Vertices[i]).Tolerance;
            // The measured meridian junction may need the bounded roundoff zone of the new construction.
            vertices[id] = vertices[id] with { Tolerance = id == targetTopology.MeridianJunction.Index
                ? Math.Max(authored, vertices[id].Tolerance) : authored };
        }
        var radial = new BrepEdgeUseReference[]?[moved.Edges.Length];
        for (var i = 0; i < radial.Length; i++)
            radial[i] = moved.GetAuthoredRadialUses(i);
        var held = new Brep(vertices, edges, moved.Loops.ToArray(), faces, moved.Shells.ToArray(),
            moved.Regions.ToArray(), radial, tolerance: Tolerance);
        if (!held.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            throw new NotSupportedException("The displaced spherical flat cannot preserve the source tolerances.");
        // The two bands and their shared ribs have the same neighboring faces. The signed
        // boundary roles above carry their distinct origins in the respective record orders.
        lineage?.Set(faceOrigins!, edgeOrigins!);
        return held;
    }

    private sealed record RoundedFlatTopology(BrepFaceId[] Faces, BrepEdgeId[] Edges, BrepVertexId[] Vertices,
        BrepEdgeId Meridian, BrepVertexId MeridianJunction);

    private static RoundedFlatTopology? ReadRoundedFlatTopology(Brep body, BrepFaceId cap, Frame3d frame, double resolution)
    {
        var dome = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => body.GetFace(id).SurfaceLabel is SphereFaceLabel);
        var domeEdges = body.GetFaceEdgeIds(dome);
        var seamId = domeEdges.Single(id => body.GetRadialEdgeUses(id) is [var a, var b] && a.Face == dome && b.Face == dome);
        if (domeEdges.Where(id => id != seamId).ToArray() is not [var first, var second])
            return null;
        var firstSide = SignedMidpoint(first);
        var secondSide = SignedMidpoint(second);
        if (firstSide < -resolution && secondSide > resolution)
            (first, second) = (second, first);
        else if (!(firstSide > resolution && secondSide < -resolution))
            return null;

        var firstBand = body.GetRadialEdgeUses(first).ToArray().Single(use => use.Face != dome).Face;
        var secondBand = body.GetRadialEdgeUses(second).ToArray().Single(use => use.Face != dome).Face;
        var firstEdges = body.GetFaceEdgeIds(firstBand);
        var secondEdges = body.GetFaceEdgeIds(secondBand);
        var capEdges = body.GetFaceEdgeIds(cap);
        var firstCap = firstEdges.Intersect(capEdges).Single();
        var secondCap = secondEdges.Intersect(capEdges).Single();
        var seam = body.GetEdge(seamId);
        var rail = body.GetEdge(first);
        if (firstEdges.Intersect(secondEdges).ToArray() is not [var firstRib, var secondRib] ||
            rail.StartVertex is not { } start || rail.EndVertex is not { } end ||
            seam.StartVertex is not { } seamStart || seam.EndVertex is not { } seamEnd)
            return null;
        var at = start == seamStart || start == seamEnd ? start : end;
        var opposite = at == start ? end : start;
        var pole = at == seamStart ? seamEnd : seamStart;
        if (OtherVertex(firstRib, at) is null)
            (firstRib, secondRib) = (secondRib, firstRib);
        if (OtherVertex(firstRib, at) is not { } capAt || OtherVertex(secondRib, opposite) is not { } capOpposite ||
            body.GetEdge(firstRib).CurveLabel is not null || body.GetEdge(secondRib).CurveLabel is not null)
            return null;
        return new([dome, cap, firstBand, secondBand], [first, second, seamId, firstCap, secondCap, firstRib, secondRib],
            [pole, at, opposite, capAt, capOpposite], seamId, at);

        double SignedMidpoint(BrepEdgeId id)
        {
            var edge = body.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(frame.Origin).Dot(frame.YAxis);
        }

        BrepVertexId? OtherVertex(BrepEdgeId id, BrepVertexId common)
        {
            var edge = body.GetEdge(id);
            return edge.StartVertex == common ? edge.EndVertex : edge.EndVertex == common ? edge.StartVertex : null;
        }
    }
}
