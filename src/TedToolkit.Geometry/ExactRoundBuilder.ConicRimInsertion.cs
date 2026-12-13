// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rail replacement and local stitch in SolidCore's blend/fillet_executive/session/insertion.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Rounds a complete rim whose offset supports meet in an ellipse or an elliptical branch of a conic pair.</summary>
    /// <param name="body">The closed manifold solid containing the rim.</param>
    /// <param name="edges">All sharp edges of the rim, in any order.</param>
    /// <param name="radius">The positive ball radius in model units.</param>
    /// <param name="rounded">The solid with the inserted exact round faces on success.</param>
    /// <param name="tolerance">The positive geometric tolerance in model units.</param>
    /// <returns>True when the exact rounds, contact rails and adjoining trims can be inserted in the original shell.</returns>
    /// <remarks>The rim can contain a single closed edge or several arcs between the same support faces.
    /// An adjoining seam must follow a ruling on its cylinder or cone.</remarks>
    /// <exception cref="ArgumentNullException">The solid is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius, tolerance or an edge ID is outside its valid range.</exception>
    public static bool TryInsertExactConicRim(Brep body, ReadOnlySpan<BrepEdgeId> edges, double radius,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-8)
        => TryInsertExactConicRim(body, edges, radius, null, out rounded, tolerance);

    /// <summary>Rounds a complete conic rim and records its exact round faces in target order on success.</summary>
    public static bool TryInsertExactConicRim(Brep body, ReadOnlySpan<BrepEdgeId> edges, double radius,
        BrepBlendFaceLog? log, [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        return TryInsertConicRim(body, edges, null, radius, radius, circular: true, tolerance, log, out rounded);
    }

    /// <summary>Inserts a straight-section chamfer around a complete elliptical rim.</summary>
    /// <param name="body">The closed manifold solid containing the sharp rim.</param>
    /// <param name="edges">All edges of the rim between the same two supports, in any order.</param>
    /// <param name="firstSupport">The face that receives the first normal offset.</param>
    /// <param name="firstNormalOffset">The positive normal distance for the named support in model units.</param>
    /// <param name="secondNormalOffset">The positive normal distance for the other support in model units.</param>
    /// <param name="chamfered">The solid with the ruled chamfer faces on success.</param>
    /// <param name="tolerance">The finite positive model-space distance used to build and join the trims.</param>
    /// <returns>True when the offset supports give an ellipse and the resulting edits form a closed shell.</returns>
    /// <remarks>The material side of the edge determines the sign of each offset. An adjoining seam must follow a ruling on its support.</remarks>
    /// <exception cref="ArgumentNullException">The solid is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face or edge ID, offset or tolerance is outside its valid range.</exception>
    public static bool TryInsertExactConicChamferRim(Brep body, ReadOnlySpan<BrepEdgeId> edges, BrepFaceId firstSupport,
        double firstNormalOffset, double secondNormalOffset, [NotNullWhen(true)] out Brep? chamfered, double tolerance = 1e-8)
        => TryInsertExactConicChamferRim(body, edges, firstSupport, firstNormalOffset, secondNormalOffset, null, out chamfered, tolerance);

    /// <summary>Chamfers a complete conic rim and records its linear-section faces in target order on success.</summary>
    public static bool TryInsertExactConicChamferRim(Brep body, ReadOnlySpan<BrepEdgeId> edges, BrepFaceId firstSupport,
        double firstNormalOffset, double secondNormalOffset, BrepBlendFaceLog? log, [NotNullWhen(true)] out Brep? chamfered,
        double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)firstSupport.Index >= (uint)body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(firstSupport));
        if (!(firstNormalOffset > 0 && double.IsFinite(firstNormalOffset)))
            throw new ArgumentOutOfRangeException(nameof(firstNormalOffset));
        if (!(secondNormalOffset > 0 && double.IsFinite(secondNormalOffset)))
            throw new ArgumentOutOfRangeException(nameof(secondNormalOffset));
        return TryInsertConicRim(body, edges, firstSupport, firstNormalOffset, secondNormalOffset, circular: false, tolerance, log, out chamfered);
    }

    private static bool TryInsertConicRim(Brep body, ReadOnlySpan<BrepEdgeId> edges, BrepFaceId? firstSupport,
        double firstDistance, double secondDistance, bool circular, double tolerance, BrepBlendFaceLog? log, [NotNullWhen(true)] out Brep? result)
    {
        if (!(tolerance > 0 && tolerance <= SurfaceParameterCurves.MaximumTolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var selected = new HashSet<BrepEdgeId>();
        foreach (var id in edges)
        {
            if ((uint)id.Index >= (uint)body.Edges.Length)
                throw new ArgumentOutOfRangeException(nameof(edges));
            selected.Add(id);
        }

        result = null;
        if (selected.Count == 0 || selected.Count != edges.Length || !body.IsManifoldSolid || Math.Min(firstDistance, secondDistance) <= tolerance)
            return false;
        try
        {
            return TryPrepareConicRim(body, selected, firstSupport, firstDistance, secondDistance, circular, tolerance, out var rim) &&
                TryAssembleConicRim(body, rim, tolerance, log, circular ? BrepBlendFaceKind.ExactRound : BrepBlendFaceKind.Chamfer, out result);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            return false;
        }
    }

    private static bool TryPrepareConicRim(Brep body, HashSet<BrepEdgeId> selected, BrepFaceId? firstSupportId,
        double firstDistance, double secondDistance, bool circular, double tolerance, [NotNullWhen(true)] out ConicRim? rim)
    {
        rim = null;
        if (!TryReadConicRimCycle(body, selected, out var sharp, out var incident))
            return false;
        var ringEdge = sharp[0];
        var pair = body.GetRadialEdgeUses(ringEdge);
        if (pair.Length != 2 || pair[0].Face == pair[1].Face)
            return false;
        var firstRadial = firstSupportId == pair[1].Face ? 1 : 0;
        var firstFace = pair[firstRadial].Face;
        var secondFace = pair[1 - firstRadial].Face;
        if (firstSupportId is { } requested && requested != firstFace ||
            !TryTraceCenter(ringEdge, out var seed, out var seedOffsets))
            return false;
        if (body.ReadExactSpineContact(pair[firstRadial], seedOffsets.First) is not { } first ||
            body.ReadExactSpineContact(pair[1 - firstRadial], seedOffsets.Second) is not { } second ||
            ReadRoundContact(first) is not { } firstSupport || ReadRoundContact(second) is not { } secondSupport ||
            !TryReadRevolvedSupport(firstSupport.Surface, out var p) || !TryReadRevolvedSupport(secondSupport.Surface, out var c) ||
            !TryOffsetQuadric(p, firstSupport.SignedOffset, tolerance, out var firstOffset, out var firstSign) ||
            !TryOffsetQuadric(c, secondSupport.SignedOffset, tolerance, out var secondOffset, out var secondSign) ||
            ClassifyCanal(firstOffset, secondOffset, firstSign, secondSign, seed.Center, secondDistance, tolerance,
                out var section, out _) is not (ExactRoundClass.Conic or ExactRoundClass.ConicPair) ||
            !TryReadCanalSection(section, firstOffset.IsAxial ? firstOffset : secondOffset, out var conic) || conic.Kind != CanalSectionKind.Ellipse)
            return false;

        if (!TryReadConicRimSeams(body, selected, incident, firstFace, secondFace, out var seams))
            return false;
        var centers = new Dictionary<BrepVertexId, Point3d>();
        foreach (var (id, owner) in seams)
        {
            var edge = body.GetEdge(id);
            var support = owner == firstFace ? firstOffset : secondOffset;
            if (!support.IsAxial || !AddIfOnRim(edge.StartVertex!.Value, support) || !AddIfOnRim(edge.EndVertex!.Value, support))
                return false;
        }

        var segments = new List<ConicRimSegment>(selected.Count);
        foreach (var id in sharp)
        {
            var radial = body.GetRadialEdgeUses(id);
            var original = body.GetEdge(id);
            var start = original.StartVertex!.Value;
            var end = original.EndVertex!.Value;
            var fromFirst = radial.Length > 0 && radial[0].Face == firstFace;
            var axis = firstOffset.IsAxial ? firstOffset : secondOffset;
            if (radial.Length != 2 || radial[fromFirst ? 0 : 1].Face != firstFace || radial[fromFirst ? 1 : 0].Face != secondFace ||
                !FindCenter(start, axis, out var a) || !FindCenter(end, axis, out var b))
                return false;
            var witness = seed;
            if (id != ringEdge && !TryTraceCenter(id, out witness, out _))
                return false;
            var derivative = original.Curve.EvaluateJet(original.Interval.Min, SplineKnotSide.Right).FirstDerivative;
            var beginning = new RollingBallSpineSample(a, derivative, default, default, default, default);
            var finish = beginning with { Center = b };
            BSplineSurface surface;
            IBrepFaceLabel? label;
            if (circular)
            {
                if (!TryBuildExactRationalRound(first, second, beginning, witness, finish, start == end, firstDistance, tolerance,
                        allowNodal: false, out var patch))
                    return false;
                (surface, label) = (patch.Surface, patch.Definition);
            }
            else
            {
                if (!TryBuildExactRationalChamfer(first, second, beginning, witness, finish, start == end, tolerance, out var patch))
                    return false;
                (surface, label) = (patch.Surface, null);
            }
            var occurrence = radial[fromFirst ? 0 : 1];
            var trim = body.GetLoop(body.GetFace(firstFace).Loops[occurrence.LoopIndex]).GetTrim(occurrence.TrimIndex);
            segments.Add(new(id, trim.IsReversed, start, end, surface, label));
        }
        rim = new(firstFace, secondFace, segments.ToArray(), seams);
        return true;

        bool TryTraceCenter(BrepEdgeId id, out RollingBallSpineSample sample, out (double First, double Second) offsets)
        {
            sample = default;
            offsets = default;
            var uses = body.GetRadialEdgeUses(id);
            if (uses.Length != 2)
                return false;
            var forward = uses[0].Face == firstFace;
            var (a, b) = forward ? (firstDistance, secondDistance) : (secondDistance, firstDistance);
            if (!body.TryTraceEdgeOffsetSpine(id, a, b, out var trace, tolerance) ||
                !trace.TryEvaluate(double.Lerp(trace.DomainStart, trace.DomainEnd, .5), out sample))
                return false;
            var signed = trace.SignedOffsets;
            offsets = forward ? signed : (signed.Second, signed.First);
            return true;
        }

        bool AddIfOnRim(BrepVertexId vertex, CanalQuadric axial)
        {
            if (!incident.ContainsKey(vertex))
                return true;
            if (!TryCenter(vertex, axial, out var center))
                return false;
            if (centers.TryGetValue(vertex, out var other))
                return other.OffsetFrom(center).Length <= tolerance;
            centers.Add(vertex, center);
            return true;
        }

        bool FindCenter(BrepVertexId vertex, CanalQuadric axial, out Point3d center) =>
            centers.TryGetValue(vertex, out center) || TryCenter(vertex, axial, out center);

        bool TryCenter(BrepVertexId vertex, CanalQuadric axial, out Point3d center)
        {
            center = default;
            var delta = body.GetVertex(vertex).Point.OffsetFrom(axial.Origin);
            var radial = delta.Subtract(axial.Axis.Scale(delta.Dot(axial.Axis)));
            if (!radial.TryNormalizeDirection(out var unit))
                return false;
            var (sine, cosine) = Math.SinCos(axial.Angle);
            var normal = unit.Scale(cosine).Subtract(axial.Axis.Scale(sine));
            if (!axial.TryContactLocus(normal, out var ruling))
                return false;
            // A seam keeps its original ruling. Intersect the offset ruling with the selected conic plane.
            var distance = section.Origin.OffsetFrom(ruling.Origin).Dot(section.Normal) / ruling.Direction.Dot(section.Normal);
            center = ruling.Evaluate(distance);
            return center.IsFinite;
        }
    }

    private static bool TryReadConicRimCycle(Brep body, HashSet<BrepEdgeId> selected, out BrepEdgeId[] ordered,
        out Dictionary<BrepVertexId, List<BrepEdgeId>> incident)
    {
        ordered = new BrepEdgeId[selected.Count];
        incident = [];
        foreach (var id in selected)
        {
            var edge = body.GetEdge(id);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b)
                return false;
            if (!incident.TryGetValue(a, out var from))
                incident.Add(a, from = []);
            from.Add(id);
            if (!incident.TryGetValue(b, out var to))
                incident.Add(b, to = []);
            to.Add(id);
        }
        if (incident.Values.Any(edges => edges.Count != 2))
            return false;
        var first = selected.MinBy(id => id.Index);
        var vertex = body.GetEdge(first).StartVertex!.Value;
        var idAtVertex = first;
        for (var i = 0; i < ordered.Length; i++)
        {
            if (i > 0 && idAtVertex == first)
                return false;
            ordered[i] = idAtVertex;
            var edge = body.GetEdge(idAtVertex);
            vertex = (edge.StartVertex == vertex ? edge.EndVertex : edge.StartVertex)!.Value;
            var adjacent = incident[vertex];
            idAtVertex = adjacent[0] == idAtVertex ? adjacent[1] : adjacent[0];
        }
        return idAtVertex == first;
    }

    private static bool TryReadConicRimSeams(Brep body, HashSet<BrepEdgeId> selected,
        Dictionary<BrepVertexId, List<BrepEdgeId>> incident, BrepFaceId first, BrepFaceId second,
        out Dictionary<BrepEdgeId, BrepFaceId> seams)
    {
        seams = [];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (selected.Contains(id))
                continue;
            var edge = body.GetEdge(id);
            if (!(edge.StartVertex is { } a && incident.ContainsKey(a) || edge.EndVertex is { } b && incident.ContainsKey(b)))
                continue;
            var uses = body.GetRadialEdgeUses(id);
            if (uses.Length != 2 || uses[0].Face != uses[1].Face || uses[0].Face != first && uses[0].Face != second ||
                !edge.StartVertex.HasValue || !edge.EndVertex.HasValue)
                return false;
            seams.Add(id, uses[0].Face);
        }
        return true;
    }

    private sealed record ConicRim(BrepFaceId First, BrepFaceId Second, ConicRimSegment[] Segments,
        Dictionary<BrepEdgeId, BrepFaceId> Seams);
    private sealed record ConicRimSegment(BrepEdgeId Edge, bool FirstSideIsReversed, BrepVertexId Start, BrepVertexId End,
        BSplineSurface Surface, IBrepFaceLabel? Label);
}
