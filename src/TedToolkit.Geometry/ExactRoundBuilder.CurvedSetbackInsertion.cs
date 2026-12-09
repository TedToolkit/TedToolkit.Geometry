// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the retained face cuts and setback attachment in blend/fillet_executive/session/insertion.

using System.Diagnostics.CodeAnalysis;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Rounds the guides at a curved corner and closes their junction with a G1 setback.</summary>
    /// <param name="body">The input solid with one material shell and its matching exterior shell.</param>
    /// <param name="corner">The setback vertex in the input snapshot.</param>
    /// <param name="rounds">The three incident guides and their constant radii. Include the equal-radius continuation
    /// when a spherical or conical rim crosses a support seam.</param>
    /// <param name="rounded">The closed rounded solid on success.</param>
    /// <param name="tolerance">The positive model-space tolerance, up to 1000 units, for the fill and trim lifts.</param>
    /// <returns>Whether the selected edges can be rounded, trimmed, and sewn into a solid within the tolerance.</returns>
    /// <remarks>
    /// A cylindrical or conical corner has one circular guide and two straight guides. A spherical corner has
    /// two circular guides and one straight guide. Distant ends can meet planar caps, including a pocket opening.
    /// A circular guide can meet a narrower straight round on a perpendicular wall. On a split conical rim the
    /// generator round reaches a transverse cap and the rim continues to the diameter round. On a spherical rim
    /// the continuation keeps both uses of the periodic seam. The replaced boundary uses form one loop on each
    /// support at the corner. Setback stations follow the constant-radius spacing rule.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The input solid is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The corner, an edge, a radius, or the tolerance is invalid.</exception>
    public static bool TryInsertCurvedSetback(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> rounds,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-8) =>
        TryInsertCurvedSetbackCore(body, corner, rounds, null, out rounded, out _, tolerance, findCurvatureLimit: false);

    /// <summary>Inserts a G1 setback at a specified distance along the three sharp guides of a curved corner.</summary>
    /// <param name="body">The input solid with one material shell and its matching exterior shell.</param>
    /// <param name="corner">The setback vertex in the input snapshot.</param>
    /// <param name="rounds">The three incident guides and their constant radii. Include the equal-radius continuation
    /// when a spherical or conical rim crosses a support seam.</param>
    /// <param name="setback">The finite positive model distance from the corner along each original guide.</param>
    /// <param name="rounded">The closed rounded solid on success.</param>
    /// <param name="tolerance">The positive model-space tolerance, up to 1000 units, for the fill and trim lifts.</param>
    /// <returns>Whether the requested stations, retained rounds, and certified fill form a closed solid.</returns>
    /// <remarks>The requested distance applies to both straight and circular guides. Each station must stay on the retained
    /// section of both rails. The bounds of a pocket or bore can further restrict the distance.</remarks>
    /// <exception cref="ArgumentNullException">The input solid is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The corner, an edge, a radius, the setback, or the tolerance is invalid.</exception>
    public static bool TryInsertCurvedSetback(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> rounds,
        double setback, [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-8) =>
        TryInsertCurvedSetbackCore(body, corner, rounds, setback, out rounded, out _, tolerance, findCurvatureLimit: false);

    /// <summary>Inserts a curved G1 setback and reports a diagnosed distance restriction.</summary>
    /// <param name="body">The input solid with one material shell and its matching exterior shell.</param>
    /// <param name="corner">The setback vertex in the input snapshot.</param>
    /// <param name="rounds">The three incident guides and their constant radii. Include the equal-radius continuation
    /// when a spherical or conical rim crosses a support seam.</param>
    /// <param name="setback">The finite positive model distance from the corner along each original guide.</param>
    /// <param name="rounded">The closed rounded solid on success.</param>
    /// <param name="limit">The diagnosed distance restriction on failure, when a distance can be determined.</param>
    /// <param name="tolerance">The positive model-space tolerance, up to 1000 units, for the fill and trim lifts.</param>
    /// <returns>Whether the requested stations, retained rounds, and certified fill form a closed solid.</returns>
    /// <remarks>Guide and rail limits reserve 1000 times the limiting edge's tolerance, or twice the operation
    /// tolerance for an exact edge. Face limits identify a shorter station with certified boundary clearance.
    /// Curvature limits identify a larger station with a certified fill and retained boundary.</remarks>
    /// <exception cref="ArgumentNullException">The input solid is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The corner, an edge, a radius, the setback, or the tolerance is invalid.</exception>
    public static bool TryInsertCurvedSetback(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> rounds,
        double setback, [NotNullWhen(true)] out Brep? rounded, out CurvedSetbackLimit? limit, double tolerance = 1e-8) =>
        TryInsertCurvedSetbackCore(body, corner, rounds, setback, out rounded, out limit, tolerance, findCurvatureLimit: true);

    internal static bool TryInsertCurvedSetbackWithRailPriority(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> rounds,
        double setback, [NotNullWhen(true)] out Brep? rounded, out CurvedSetbackLimit? limit, double tolerance,
        Func<Brep, CancellationToken, bool> validateCurvatureCandidate, CancellationToken cancellationToken) =>
        TryInsertCurvedSetbackCore(body, corner, rounds, setback, out rounded, out limit, tolerance, findCurvatureLimit: true,
            preferFarRailLimit: true, validateCurvatureCandidate: validateCurvatureCandidate, cancellationToken: cancellationToken);

    private static bool TryInsertCurvedSetbackCore(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> rounds,
        double? setback, [NotNullWhen(true)] out Brep? rounded, out CurvedSetbackLimit? limit, double tolerance, bool findCurvatureLimit,
        bool preferFarRailLimit = false, Func<Brep, CancellationToken, bool>? validateCurvatureCandidate = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)corner.Index >= body.Vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(corner));
        if (setback is { } distance && !(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(setback));
        if (!(tolerance > 0 && tolerance <= SurfaceParameterCurves.MaximumTolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        foreach (var (edge, radius) in rounds)
            if ((uint)edge.Index >= body.Edges.Length || !(radius > 0 && double.IsFinite(radius)))
                throw new ArgumentOutOfRangeException(nameof(rounds));

        rounded = null;
        limit = null;
        if (rounds.Length is not (3 or 4) || !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
            return false;
        Span<BrepEdgeRound> incident = stackalloc BrepEdgeRound[3];
        BrepEdgeRound? continuation = null;
        var count = 0;
        foreach (var round in rounds)
        {
            var touchesCorner = Touches(body.GetEdge(round.Edge), corner);
            if (touchesCorner && count < incident.Length)
                incident[count++] = round;
            else if (!touchesCorner && continuation is null)
                continuation = round;
            else
                return false;
        }
        if (count != incident.Length)
            return false;
        Span<double> stations = stackalloc double[setback.HasValue ? incident.Length : 0];
        if (setback is { } supplied)
            stations.Fill(supplied);
        if (!TryPrepareSetback(body, corner, incident, tolerance, out var prepared, out limit, stations,
                useSetbackRule: !setback.HasValue, preferFarRailLimit: preferFarRailLimit))
            return false;
        var survivingSourceVertices = new List<BrepVertexId>();
        if (!TryBuildCurvedSetbackShell(body, corner, incident, prepared, tolerance, out var shell, out var fill, out var uncertified,
                continuation, survivingSourceVertices))
        {
            if (findCurvatureLimit && uncertified)
            {
                cancellationToken.ThrowIfCancellationRequested();
                TryPrepareSetback(body, corner, incident, tolerance, out _, out limit, stations, useSetbackRule: false,
                    findCurvatureLimit: true, continuation: continuation, validateCurvatureCandidate: validateCurvatureCandidate,
                    cancellationToken: cancellationToken);
            }
            return false;
        }

        try
        {
            return fill.TryClosePreparedShell(shell, out rounded, survivingSourceVertices, body.Tolerance);
        }
        catch (ArgumentException)
        {
            return false;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    internal static bool TryBuildCurvedSetbackShell(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> selected,
        SetbackPreparation preparation, double tolerance, [NotNullWhen(true)] out Brep? shell,
        [NotNullWhen(true)] out SetbackFillDefinition3d? definition, out bool uncertified, BrepEdgeRound? continuation = null,
        List<BrepVertexId>? survivingSourceVertices = null)
    {
        shell = null;
        definition = null;
        uncertified = false;
        if (selected.Length != 3 || preparation.Rounds.Length != selected.Length ||
            body.Shells.Length != 2 || body.GetMaterialCensus() != (1, 0) || !body.IsManifoldSolid ||
            (uint)corner.Index >= body.Vertices.Length || !(tolerance > 0 && tolerance <= SurfaceParameterCurves.MaximumTolerance))
            return false;

        try
        {
            return new CurvedSetbackAttachment(body, corner, selected.ToArray(), preparation, tolerance, continuation)
                .TryBuild(out shell, out definition, out uncertified, survivingSourceVertices);
        }
        catch (ArgumentException)
        {
            return false;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private sealed partial class CurvedSetbackAttachment(Brep host, BrepVertexId corner, BrepEdgeRound[] selected,
        SetbackPreparation input, double tolerance, BrepEdgeRound? continuation)
    {
        private readonly record struct RailEnd(BrepVertexId Vertex, double U);
        private readonly record struct AttachmentEdge(BrepEdgeId Edge, ICurve3d? Trim = null);
        private readonly record struct EdgeCut(BrepVertexId Vertex, double Parameter);

        private readonly List<BrepVertex> _vertices = [];
        private readonly List<BrepEdge> _edges = [];
        private readonly List<BrepFace> _faces = [];
        private readonly List<BrepLoop> _loops = [];
        private readonly Dictionary<BrepVertexId, BrepVertexId> _oldVertices = [];
        private readonly Dictionary<BrepEdgeId, BrepEdgeId> _oldEdges = [];
        private readonly Dictionary<(BrepEdgeId Edge, BrepVertexId End), EdgeCut> _cuts = [];
        private readonly HashSet<BrepEdgeId> _selected = [.. selected.Select(item => item.Edge)];
        private readonly Dictionary<BrepLoopId, List<AttachmentEdge>> _attachments = [];
        private readonly BrepVertexId[,] _near = new BrepVertexId[selected.Length, 2];

        internal bool TryBuild([NotNullWhen(true)] out Brep? shell, [NotNullWhen(true)] out SetbackFillDefinition3d? definition,
            out bool uncertified, List<BrepVertexId>? survivingSourceVertices)
        {
            shell = null;
            definition = null;
            uncertified = false;
            // An explicit station can leave the far miter outside the round's chart.
            // Finish the rail cuts before solving an uncertified fill.
            if (!TryBuildRounds())
                return false;
            var boundary = SetbackCurvedBoundary.Create(input.Faces, input.Rounds, tolerance);
            var fill = input.CurvedFill ?? SetbackCurvedGraph.Create(boundary, tolerance, out uncertified);
            if (fill is null || !TryAddSprings(fill))
                return false;
            for (var i = 0; i < host.Faces.Length; i++)
                if (!TryKeepFace(new(i)))
                    return false;

            var incidence = new int[_edges.Count];
            foreach (var loop in _loops)
            foreach (var use in loop.Edges)
                incidence[use.Edge.Index]++;
            if (incidence.Any(count => count is < 1 or > 2) || incidence.Count(count => count == 1) != 3 * selected.Length)
                return false;
            var cycle = Array.ConvertAll(boundary.Cycle, side => side.FaceIndex);
            var bound = SetbackCurvedContainment.ReadBound(fill.Patches, input.Faces, cycle, boundary.Convex);
            if (!(bound <= tolerance))
                return false;

            var sides = new BrepFaceUse[2 * _faces.Count];
            for (var i = 0; i < _faces.Count; i++)
            {
                sides[i] = new(new(i), false);
                sides[_faces.Count + i] = new(new(i), true);
            }
            var committedFill = new SetbackFillDefinition3d([.. input.Faces], [.. input.Rounds], 1, tolerance, boundary.Convex, bound, fill);
            shell = new(_vertices.ToArray(), _edges.ToArray(), _loops.ToArray(), _faces.ToArray(),
                [new(new(0), sides)], [new(true, [new(0)])]);
            definition = committedFill;
            survivingSourceVertices?.AddRange(_oldVertices.Values);
            return true;
        }

        private bool TryBuildRounds()
        {
            var straight = -1;
            var circular = -1;
            for (var i = 0; i < selected.Length; i++)
                if (input.RoundLabels[i] is TorusFaceLabel)
                {
                    if (circular >= 0)
                        return continuation is { } spherical && TryBuildSphericalRim(circular, i, spherical);
                    circular = i;
                }
            if (circular < 0 || Remote(circular) is not { } far)
                return false;
            if (continuation is { } continued)
                return TryBuildConicalRim(circular, far, continued);
            for (var i = 0; i < selected.Length; i++)
                if (i != circular && Remote(i) == far)
                {
                    if (straight >= 0)
                        return false;
                    straight = i;
                }
            if (straight < 0)
            {
                for (var i = 0; i < selected.Length; i++)
                    if (!TryCapRound(i))
                        return false;
                return true;
            }

            if (!TryReadMixedSetbackMiter(host, corner, selected, straight, circular, input, tolerance, out var miter) ||
                !TryReadSector(host, selected[straight].Edge, out var straightSector) ||
                !TryReadSector(host, selected[circular].Edge, out var circularSector) ||
                !TryCommonFace(straightSector, circularSector, out var top))
                return false;

            var wall = straightSector.Other(top);
            var side = circularSector.Other(top);
            var topEnd = AddVertex(miter.BetweenRounds.Curve.Evaluate(0));
            var wallEnd = AddVertex(miter.BetweenRounds.Curve.Evaluate(1));
            var sideEnd = AddVertex(miter.AlongWall.Curve.Evaluate(1));
            var between = AddEdge(miter.BetweenRounds.Curve, topEnd, wallEnd);
            var alongWall = AddEdge(miter.AlongWall.Curve, wallEnd, sideEnd);
            if (!TrySideEdge(wall, far, out var sharp, out var adjacent) || adjacent != side ||
                !TryFindLoop(wall, selected[straight].Edge, out var wallLoop) ||
                !TryCut(sharp, far, sideEnd))
                return false;
            Attach(wallLoop, new(alongWall, miter.AlongWall.FirstTrim));

            var straightEnds = new Dictionary<BrepFaceId, RailEnd>
            {
                [top] = new(topEnd, miter.BetweenRounds.FirstTrim.Evaluate(0).X),
                [wall] = new(wallEnd, miter.BetweenRounds.FirstTrim.Evaluate(1).X),
            };
            var circularEnds = new Dictionary<BrepFaceId, RailEnd>
            {
                [top] = new(topEnd, miter.BetweenRounds.SecondTrim.Evaluate(0).X),
                [side] = new(sideEnd, miter.AlongWall.SecondTrim.Evaluate(1).X),
            };
            var capped = Enumerable.Range(0, selected.Length).Single(i => i != straight && i != circular);
            return TryKeepRound(straight, input.Rounds[straight].Surface, straightEnds, [new(between, miter.BetweenRounds.FirstTrim)]) &&
                TryKeepRound(circular, miter.CircularChart, circularEnds,
                    [new(between, miter.BetweenRounds.SecondTrim), new(alongWall, miter.AlongWall.SecondTrim)]) &&
                TryCapRound(capped);
        }

        private bool TryCapRound(int round)
        {
            if (Remote(round) is not { } far)
                return false;
            var supports = Supports(round);
            var surface = input.Rounds[round].Surface;
            return TryCapRoundEnd(supports, far, surface, input.RoundLabels[round], out var ends, out var rim) &&
                TryKeepRound(round, surface, ends, [rim]);
        }

        private bool TryCapRoundEnd((BrepFaceId First, BrepFaceId Second) supports, BrepVertexId far, BSplineSurface surface,
            IBrepFaceLabel? label, [NotNullWhen(true)] out Dictionary<BrepFaceId, RailEnd>? ends, out AttachmentEdge rim)
        {
            ends = null;
            rim = default;
            var (first, second) = supports;
            if (!TrySideEdge(first, far, out var firstEdge, out var cap) ||
                !TrySideEdge(second, far, out var secondEdge, out var otherCap) || cap != otherCap ||
                !TryFindLoop(cap, firstEdge, out var capLoop) ||
                !TryFindLoop(cap, secondEdge, out var secondLoop) || capLoop != secondLoop)
                return false;
            var capSurface = host.GetFace(cap).Surface;
            if (!AffineSurfaceChart.TryCreate(capSurface, out var capChart))
                return false;
            var u = surface.DomainU.End;
            var v = surface.DomainV;
            var section = surface.CreateIsoCurveAtU(u);
            ICurve3d roundTrim;
            ICurve3d? capTrim = null;
            if (label is CylinderFaceLabel || IsCoplanarSection())
            {
                roundTrim = UvLine(u, v.Start, u, v.End);
            }
            else
            {
                var found = label is TorusFaceLabel torus
                    ? TryReadTangentSetbackEnd(surface, far, first, torus, capSurface, capChart, out var trace)
                    : TryReadTransverseSetbackEnd(surface, capSurface, tolerance, out trace);
                if (!found || trace is null)
                    return false;
                section = trace.Curve;
                roundTrim = trace.FirstTrim;
                capTrim = trace.SecondTrim;
            }
            var start = roundTrim.Evaluate(roundTrim.DomainStart);
            var end = roundTrim.Evaluate(roundTrim.DomainEnd);
            var a = AddVertex(section.Evaluate(section.DomainStart));
            var b = AddVertex(section.Evaluate(section.DomainEnd));
            if (!TryCut(firstEdge, far, a) || !TryCut(secondEdge, far, b))
                return false;
            var edge = AddEdge(section, a, b);
            Attach(capLoop, new(edge, capTrim));
            ends = new() { [first] = new(a, start.X), [second] = new(b, end.X) };
            rim = new(edge, roundTrim);
            return true;

            bool IsCoplanarSection()
            {
                foreach (var control in section.ControlPoints)
                    if (!(Math.Abs(capChart.Frame.ToLocal(control).Z) <= tolerance / 32))
                        return false;
                return true;
            }
        }

        private bool TryReadTangentSetbackEnd(BSplineSurface round, BrepVertexId far, BrepFaceId first, TorusFaceLabel torus,
            BSplineSurface cap, AffineSurfaceChart capChart, [NotNullWhen(true)] out SetbackTrimTrace? trace)
        {
            trace = null;
            var axis = torus.Frame.ZAxis;
            var vertex = host.GetVertex(far).Point;
            var offset = vertex.OffsetFrom(torus.Frame.Origin);
            var height = offset.Dot(axis);
            var radial = offset.Subtract(axis.Scale(height));
            var inner = torus.MajorRadius - torus.MinorRadius;
            if (!(inner > tolerance) || Math.Abs(Math.Abs(height) - torus.MinorRadius) > tolerance / 8 ||
                Math.Abs(radial.Length - inner) > tolerance / 8 || !radial.TryNormalizeDirection(out var outward) ||
                outward.Cross(capChart.Frame.ZAxis).Length > 1e-10 || Math.Abs(capChart.Frame.ToLocal(vertex).Z) > tolerance / 8)
                return false;
            var up = axis.Scale(Math.Sign(height));
            var inward = outward.Cross(axis);
            var tangent = torus.Frame.Origin.Along(outward, inner);
            var cylinderFirst = input.Faces[Array.IndexOf(input.FaceIds, first)].Surface is CylinderSurface3d;
            return TryFitSetbackTrim(Section, round, cap, tolerance, out trace);

            Point3d Section(double t)
            {
                var angle = Math.PI / 2 * (cylinderFirst ? t : 1 - t);
                return tangent.Along(inward, SurfaceIntersections.InnerTorusTangentOffset(inner, torus.MinorRadius, angle))
                    .Along(up, torus.MinorRadius * Math.Sin(angle));
            }
        }

        private bool TryKeepRound(int round, BSplineSurface surface, Dictionary<BrepFaceId, RailEnd> ends, AttachmentEdge[] remote)
        {
            if (!TryKeepRoundSegment(selected[round].Edge, Supports(round), surface, input.RoundLabels[round],
                    ends, remote, null, out var opening))
                return false;
            var edge = _edges[opening.Index];
            _near[round, 0] = edge.StartVertex!.Value;
            _near[round, 1] = edge.EndVertex!.Value;
            return true;
        }

        private bool TryKeepRoundSegment(BrepEdgeId guide, (BrepFaceId First, BrepFaceId Second) supports, BSplineSurface surface,
            IBrepFaceLabel? label, Dictionary<BrepFaceId, RailEnd> ends, AttachmentEdge[] remote, BrepEdgeId? near, out BrepEdgeId opening)
        {
            opening = default;
            var (first, second) = supports;
            var u = surface.DomainU.Start;
            var v = surface.DomainV;
            if (!TryFindLoop(first, guide, out var firstLoop) || !TryFindLoop(second, guide, out var secondLoop) ||
                !ends.TryGetValue(first, out var a) || !ends.TryGetValue(second, out var b) ||
                !(a.U > u && a.U <= surface.DomainU.End && b.U > u && b.U <= surface.DomainU.End))
                return false;
            if (!Matches(a, v.Start) || !Matches(b, v.End))
                return false;

            var firstPoint = surface.Evaluate(u, v.Start);
            var secondPoint = surface.Evaluate(u, v.End);
            if (firstPoint.OffsetFrom(_vertices[a.Vertex.Index].Point).Length <= tolerance ||
                secondPoint.OffsetFrom(_vertices[b.Vertex.Index].Point).Length <= tolerance)
                return false;
            var start = near is { } shared ? _edges[shared.Index].StartVertex!.Value : AddVertex(firstPoint);
            var end = near is { } existing ? _edges[existing.Index].EndVertex!.Value : AddVertex(secondPoint);
            if (firstPoint.OffsetFrom(_vertices[start.Index].Point).Length > tolerance / 4 ||
                secondPoint.OffsetFrom(_vertices[end.Index].Point).Length > tolerance / 4)
                return false;
            var railA = AddEdge(surface.CreateIsoCurveAtV(v.Start, new(u, a.U)), start, a.Vertex);
            var railB = AddEdge(surface.CreateIsoCurveAtV(v.End, new(u, b.U)), end, b.Vertex);
            var section = near ?? AddEdge(surface.CreateIsoCurveAtU(u), start, end);
            var path = new BrepEdgeUse[remote.Length + 3];
            path[0] = new(railA, false, UvLine(u, v.Start, a.U, v.Start));
            var from = a.Vertex;
            var reversePath = !Touches(_edges[remote[0].Edge.Index], from);
            for (var i = 0; i < remote.Length; i++)
            {
                var item = remote[reversePath ? remote.Length - i - 1 : i];
                var edge = _edges[item.Edge.Index];
                if (!Touches(edge, from))
                    return false;
                path[i + 1] = new(item.Edge, edge.EndVertex == from, item.Trim!);
                from = Other(edge, from);
            }
            if (from != b.Vertex)
                return false;
            path[^2] = new(railB, true, UvLine(u, v.End, b.U, v.End));
            path[^1] = new(section, true, UvLine(u, v.Start, u, v.End));
            _faces.Add(new(surface, [new(_loops.Count)], false, surfaceLabel: label));
            _loops.Add(new(path));
            Attach(firstLoop, new(railA));
            Attach(secondLoop, new(railB));
            opening = section;
            return true;

            bool Matches(RailEnd endOfRail, double across) =>
                surface.Evaluate(endOfRail.U, across).OffsetFrom(_vertices[endOfRail.Vertex.Index].Point).Length <= tolerance / 4;
        }

        private bool TryAddSprings(SetbackFill fill)
        {
            var cycle = input.Cycle;
            for (var i = 0; i < cycle.Length; i++)
            {
                var j = (i + cycle.Length - 1) % cycle.Length;
                var (outer, previous) = (fill.Patches[i], fill.Patches[j]);
                var a = _near[cycle[i].RoundIndex, cycle[i].Reversed ? 1 : 0];
                var b = _near[cycle[j].RoundIndex, cycle[j].Reversed ? 0 : 1];
                var fromA = outer.CreateIsoCurveAtV(0);
                var fromB = previous.CreateIsoCurveAtV(1);
                var mid = fromA.Evaluate(fromA.DomainEnd);
                var face = input.FaceIds[cycle[i].FaceIndex];
                if (!Close(fromA.Evaluate(fromA.DomainStart), a) || !Close(fromB.Evaluate(fromB.DomainStart), b) ||
                    fromB.Evaluate(fromB.DomainEnd).OffsetFrom(mid).Length > tolerance / 4 ||
                    !TryFindLoop(face, selected[cycle[i].RoundIndex].Edge, out var loop) ||
                    !TryFindLoop(face, selected[cycle[j].RoundIndex].Edge, out var previousLoop) || loop != previousLoop)
                    return false;
                var vertex = AddVertex(mid);
                Attach(loop, new(AddEdge(fromA, a, vertex)));
                Attach(loop, new(AddEdge(fromB, b, vertex)));
            }
            return true;

            bool Close(Point3d point, BrepVertexId vertex) => point.OffsetFrom(_vertices[vertex.Index].Point).Length <= tolerance / 4;
        }

        private bool TryKeepFace(BrepFaceId id)
        {
            var face = host.GetFace(id);
            var kept = new BrepLoopId[face.Loops.Length];
            for (var i = 0; i < kept.Length; i++)
            {
                var original = face.Loops[i];
                if (!TryKeepLoop(face.Surface, original, id == _sphericalSeamFace, out var loop))
                    return false;
                kept[i] = new(_loops.Count);
                _loops.Add(loop);
            }
            _faces.Add(face.WithLoops(kept));
            return true;
        }

        private bool TryKeepLoop(BSplineSurface surface, BrepLoopId id, bool closeSphericalChart,
            [NotNullWhen(true)] out BrepLoop? loop)
        {
            loop = null;
            var original = host.GetLoop(id);
            if (!_attachments.TryGetValue(id, out var attached))
                return TryCopyLoop(original, out loop);
            if (original.TrimCount != original.Edges.Length || original.Vertex.HasValue)
                return false;
            var boundary = new List<AttachmentEdge>();
            bool? anchor = null;
            foreach (var use in original.Edges)
            {
                if (_selected.Contains(use.Edge))
                    continue;
                if (!IsOpen(host.GetEdge(use.Edge)) || !TryReadOldEdge(use, out var item))
                    return false;
                anchor ??= use.IsReversed;
                boundary.Add(item);
            }
            boundary.AddRange(attached);
            if (boundary.Count < 2)
                return false;

            var ordered = new BrepEdgeUse[boundary.Count];
            var used = new bool[boundary.Count];
            var initial = _edges[boundary[0].Edge.Index];
            var start = anchor == true ? initial.EndVertex!.Value : initial.StartVertex!.Value;
            var current = start;
            for (var i = 0; i < ordered.Length; i++)
            {
                var index = i == 0 ? 0 : NextUse(current);
                if (index < 0)
                    return false;
                var item = boundary[index];
                if (used[index] || !Touches(_edges[item.Edge.Index], current))
                    return false;
                used[index] = true;
                var edge = _edges[item.Edge.Index];
                var trim = item.Trim;
                if (trim is null)
                {
                    var source = new SurfaceBoundaryEdge(edge.Curve, edge.Interval);
                    if (!SurfaceParameterCurves.TryRecoverExact(surface, source, out var uv, tolerance / 4) &&
                        !SurfaceParameterCurves.TryFit(surface, source, out uv, tolerance / 4))
                        return false;
                    trim = (ICurve3d)uv;
                }
                ordered[i] = new(item.Edge, edge.EndVertex == current, trim);
                current = Other(edge, current);
            }
            if (current != start)
                return false;
            if (!anchor.HasValue)
            {
                var area = Math.Sign(ChartArea(ordered));
                var sourceArea = Math.Sign(ChartArea(original.Edges));
                if (area == 0 || sourceArea == 0)
                    return false;
                if (area != sourceArea)
                {
                    Array.Reverse(ordered);
                    for (var i = 0; i < ordered.Length; i++)
                        ordered[i] = ordered[i] with { IsReversed = !ordered[i].IsReversed };
                }
            }
            if (closeSphericalChart)
                return TryCloseSphericalLoop(surface, ordered, out loop);
            loop = new(ordered);
            return true;

            int NextUse(BrepVertexId at)
            {
                // A periodic support can traverse both uses of the same seam.
                for (var j = 0; j < boundary.Count; j++)
                    if (!used[j] && Touches(_edges[boundary[j].Edge.Index], at))
                        return j;
                return -1;
            }
        }

        private bool TryCopyLoop(BrepLoop original, [NotNullWhen(true)] out BrepLoop? loop)
        {
            loop = null;
            var trims = new BrepTrim[original.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = original.GetTrim(i);
                if (trim.Edge is { } id)
                {
                    if (_selected.Contains(id) ||
                        !TryReadOldEdge(new(id, trim.IsReversed, trim.ParameterCurve), out var item, allowCuts: false))
                        return false;
                    trim = trim with { Edge = item.Edge };
                }
                if (trim.SingularVertex is { } singular)
                    trim = trim with { SingularVertex = KeepVertex(singular) };
                trims[i] = trim;
            }
            loop = new(trims, original.Vertex is { } point ? KeepVertex(point) : null);
            return true;
        }

        private bool TryReadOldEdge(BrepEdgeUse source, out AttachmentEdge use, bool allowCuts = true)
        {
            use = default;
            var old = host.GetEdge(source.Edge);
            var first = default(EdgeCut);
            var last = default(EdgeCut);
            var clippedStart = old.StartVertex is { } start && _cuts.TryGetValue((source.Edge, start), out first);
            var clippedEnd = old.EndVertex is { } end && _cuts.TryGetValue((source.Edge, end), out last);
            if (!allowCuts && (clippedStart || clippedEnd))
                return false;
            var low = clippedStart ? first.Parameter : old.Interval.Min;
            var high = clippedEnd ? last.Parameter : old.Interval.Max;
            if (!(low < high))
                return false;
            if (!_oldEdges.TryGetValue(source.Edge, out var id))
            {
                id = new(_edges.Count);
                _edges.Add(old with { Interval = new(low, high),
                    StartVertex = clippedStart ? first.Vertex : old.StartVertex is { } a ? KeepVertex(a) : null,
                    EndVertex = clippedEnd ? last.Vertex : old.EndVertex is { } b ? KeepVertex(b) : null });
                _oldEdges.Add(source.Edge, id);
            }
            var trim = source.ParameterCurve;
            if (clippedStart || clippedEnd)
            {
                var lo = double.Lerp(trim.DomainStart, trim.DomainEnd, (low - old.Interval.Min) / old.Interval.Length);
                var hi = double.Lerp(trim.DomainStart, trim.DomainEnd, (high - old.Interval.Min) / old.Interval.Length);
                trim = new BoundedUvCurve(trim, new(lo, hi));
            }
            use = new(id, trim);
            return true;
        }

        private bool TryCut(BrepEdgeId edge, BrepVertexId oldEnd, BrepVertexId target)
        {
            var original = host.GetEdge(edge);
            if (!IsOpen(original) || !Touches(original, oldEnd) ||
                host.ClosestPointOnEdge(edge, _vertices[target.Index].Point, tolerance / 16) is not { } witness ||
                witness.Distance > tolerance / 4 || witness.EdgeParameter is not { } parameter ||
                !(original.Interval.Min < parameter && parameter < original.Interval.Max))
                return false;
            return _cuts.TryAdd((edge, oldEnd), new(target, parameter));
        }

        private bool TrySideEdge(BrepFaceId face, BrepVertexId at, out BrepEdgeId edge, out BrepFaceId neighbor)
        {
            edge = default;
            neighbor = default;
            var found = false;
            foreach (var loop in host.GetFace(face).Loops)
            foreach (var use in host.GetLoop(loop).Edges)
            {
                if (_selected.Contains(use.Edge) || !Touches(host.GetEdge(use.Edge), at))
                    continue;
                if (found || !TryReadSector(host, use.Edge, out var sector))
                    return false;
                found = true;
                edge = use.Edge;
                neighbor = sector.Other(face);
            }
            return found;
        }

        private (BrepFaceId LowV, BrepFaceId HighV) Supports(int round)
        {
            var cycle = input.Cycle;
            var i = Array.FindIndex(cycle, side => side.RoundIndex == round);
            var a = input.FaceIds[cycle[i].FaceIndex];
            var b = input.FaceIds[cycle[(i + 1) % cycle.Length].FaceIndex];
            return cycle[i].Reversed ? (b, a) : (a, b);
        }

        private BrepVertexId? Remote(int round)
        {
            var edge = host.GetEdge(selected[round].Edge);
            return edge.StartVertex == corner ? edge.EndVertex : edge.EndVertex == corner ? edge.StartVertex : null;
        }

        private bool TryFindLoop(BrepFaceId face, BrepEdgeId edge, out BrepLoopId result)
        {
            result = default;
            var found = false;
            foreach (var loop in host.GetFace(face).Loops)
            foreach (var use in host.GetLoop(loop).Edges)
            {
                if (use.Edge != edge)
                    continue;
                if (found)
                    return false;
                result = loop;
                found = true;
            }
            return found;
        }

        private void Attach(BrepLoopId loop, AttachmentEdge use)
        {
            if (!_attachments.TryGetValue(loop, out var edges))
                _attachments.Add(loop, edges = []);
            edges.Add(use);
        }

        private BrepEdgeId AddEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b)
        {
            var id = new BrepEdgeId(_edges.Count);
            _edges.Add(SetbackPatchTopology.CreateEdge(curve, a, b));
            return id;
        }

        private BrepVertexId AddVertex(Point3d point)
        {
            var id = new BrepVertexId(_vertices.Count);
            _vertices.Add(new(point));
            return id;
        }

        private BrepVertexId KeepVertex(BrepVertexId vertex)
        {
            if (_oldVertices.TryGetValue(vertex, out var id))
                return id;
            id = new(_vertices.Count);
            _vertices.Add(host.GetVertex(vertex));
            _oldVertices.Add(vertex, id);
            return id;
        }

        private static BrepVertexId Other(BrepEdge edge, BrepVertexId endpoint) =>
            edge.StartVertex == endpoint ? edge.EndVertex!.Value : edge.StartVertex!.Value;

        private static LineSegment3d UvLine(double u0, double v0, double u1, double v1) => new(new(u0, v0, 0), new(u1, v1, 0));

        private static double ChartArea(ReadOnlySpan<BrepEdgeUse> loop)
        {
            var samples = new List<Point3d>();
            foreach (var use in loop)
            {
                var trim = use.ParameterCurve;
                for (var i = 0; i < 16; i++)
                    samples.Add(trim.Evaluate(double.Lerp(trim.DomainStart, trim.DomainEnd, (use.IsReversed ? 16 - i : i) / 16d)));
            }
            return PlanarGeometry.SignedPolygonArea(CollectionsMarshal.AsSpan(samples), new(0, 0, 1));
        }
    }
}
