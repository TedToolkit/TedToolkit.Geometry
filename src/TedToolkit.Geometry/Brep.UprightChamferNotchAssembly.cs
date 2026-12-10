// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Assembles the two section-mitred chamfers of the upright spline notch.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryAssembleUprightChamferNotch(PreparedChamferNotchGuide guide, double capSetback, double wallSetback,
        double tolerance, [NotNullWhen(true)] out Brep? result, out BrepFaceId[] chamferFaces,
        CancellationToken cancellationToken = default)
    {
        result = null;
        chamferFaces = [];
        cancellationToken.ThrowIfCancellationRequested();
        if (!ReferenceEquals(guide.Body, this) || !(tolerance > 0 && double.IsFinite(tolerance)) ||
            !(capSetback > 32 * tolerance && wallSetback > 32 * tolerance &&
                double.IsFinite(capSetback) && double.IsFinite(wallSetback)) ||
            _shells.Length != 2 || !_regions.All(region => region.Shells.Length == 1) ||
            _shells.Any(shell => shell.Faces.Length != _faces.Length || shell.AuthoredFaces.Length != shell.Faces.Length ||
                !shell.WireEdges.IsEmpty || shell.Vertex.HasValue))
            return false;

        try
        {
            var size = ChamferSize.FromSetbacks(capSetback, wallSetback);
            var formTolerance = tolerance / 4;
            if (!TryPrepareChamferRetainedWalls(guide, wallSetback, tolerance, out var walls, cancellationToken) ||
                !TryCreateChamferSurface(guide.Exterior, guide.Cap, size, out var exteriorDefinition, tolerance) ||
                !TryCreateChamferSurface(guide.Notch, guide.Cap, size, out var notchDefinition, tolerance) ||
                !exteriorDefinition.TryCreateSplineForm(formTolerance, out var exterior) ||
                !notchDefinition.TryCreateSplineForm(formTolerance, out var notch) ||
                !ExactRoundBuilder.TryPrepareUprightChamferMitres(walls, exterior, notch, capSetback, wallSetback,
                    tolerance, out var mitres, cancellationToken) ||
                !TryPrepareUprightChamferRails(walls, exterior, notch, mitres, tolerance, out var rails, cancellationToken))
                return false;

            var zone = Math.Min(Tolerance, tolerance);
            var vertices = _vertices.ToList();
            var edges = _edges.ToList();
            var loops = _loops.ToList();
            var faces = _faces.ToList();
            var firstWall = walls.First.Mouth;
            var lastWall = walls.Last.Mouth;
            vertices[firstWall.Index] = walls.First.Vertex;
            vertices[lastWall.Index] = walls.Last.Vertex;
            edges[walls.First.Ruling.Index] = walls.First.Edge;
            edges[walls.Last.Ruling.Index] = walls.Last.Edge;
            var firstCap = AddCapVertex(mitres.First.Curve);
            var lastCap = AddCapVertex(mitres.Last.Curve);
            var exteriorCap = AddEdge(rails.Cap.Exterior.CreateEdge(firstCap, lastCap, zone));
            var notchCap = AddEdge(rails.Cap.Notch.CreateEdge(firstCap, lastCap, zone));
            var exteriorWall = rails.ExteriorWall.AsWall(new(edges.Count), firstWall, lastWall, zone);
            AddEdge(exteriorWall.Edge);
            var notchWall = rails.NotchWall.AsWall(new(edges.Count), firstWall, lastWall, zone);
            AddEdge(notchWall.Edge);
            var first = AddMitre(mitres.First.Curve, firstCap, firstWall);
            var last = AddMitre(mitres.Last.Curve, lastCap, lastWall);

            if (!TryReadChamferRetainedWallLoops(walls, exteriorWall, notchWall, tolerance, out var retainedWalls,
                    cancellationToken))
                return false;
            var capLoop = rails.Cap.CreateLoop(exteriorCap, notchCap);
            var exteriorUse = ReadOutwardFaceUse(walls.Exterior);
            var notchUse = ReadOutwardFaceUse(guide.Wall);
            if (!TryBuildUprightMitredChamferFaces(mitres, exterior, notch, edges,
                    AsRail(capLoop, exteriorCap, rails.Cap.Exterior.ChamferTrim, rails.Cap.Outward),
                    AsRail(retainedWalls.Exterior, exteriorWall.Id, rails.ExteriorWall.ChamferTrim, exteriorUse),
                    AsRail(capLoop, notchCap, rails.Cap.Notch.ChamferTrim, rails.Cap.Outward),
                    AsRail(retainedWalls.Notch, notchWall.Id, rails.NotchWall.ChamferTrim, notchUse),
                    first, last, new(loops.Count), new(loops.Count + 1), cancellationToken, out var newFaces) ||
                newFaces is null)
                return false;

            loops[rails.Cap.Loop.Index] = capLoop;
            loops[walls.ExteriorLoop.Index] = retainedWalls.Exterior;
            loops[walls.NotchLoop.Index] = retainedWalls.Notch;
            loops.Add(newFaces.ExteriorLoop);
            loops.Add(newFaces.NotchLoop);
            var exteriorId = new BrepFaceId(faces.Count);
            faces.Add(newFaces.Exterior);
            var notchId = new BrepFaceId(faces.Count);
            faces.Add(newFaces.Notch);

            var shells = _shells.Select(shell =>
            {
                var material = !_regions[shell.Region.Index].IsVoid;
                return new BrepShell(shell.Region,
                    [.. shell.Faces,
                        new(exteriorId, newFaces.Exterior.FirstSideIsReversed ^ material),
                        new(notchId, newFaces.Notch.FirstSideIsReversed ^ material)]);
            }).ToArray();
            var radial = new BrepEdgeUseReference[]?[edges.Count];
            for (var i = 0; i < _edges.Length; i++)
            {
                var id = new BrepEdgeId(i);
                if (id == guide.Exterior || id == guide.Notch || GetAuthoredRadialUses(i) is not { } original)
                    continue;
                foreach (var use in original)
                {
                    var loop = GetFace(use.Face).Loops[use.LoopIndex];
                    var trim = loops[loop.Index].GetTrim(use.TrimIndex);
                    if (trim.Edge != id || trim.IsReversed != use.IsUpper)
                        return false;
                }
                radial[i] = original;
            }

            var staged = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(),
                shells, _regions, radial, tolerance: Tolerance);
            var closed = BrepStitcher.KeepFaces(staged, Enumerable.Repeat(true, faces.Count).ToArray(),
                out var map, out _, keepRadialOrder: true).ReanchorAuthoredRadialUses(cancellationToken);
            if (map.ContainsKey(guide.Exterior) || map.ContainsKey(guide.Notch) ||
                !closed.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !closed.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;

            result = closed;
            chamferFaces = [exteriorId, notchId];
            return true;

            BrepVertexId AddCapVertex(BSplineCurve curve)
            {
                var id = new BrepVertexId(vertices.Count);
                vertices.Add(new(curve.ControlPoints[0]) { Tolerance = zone });
                return id;
            }

            BrepEdgeId AddEdge(BrepEdge edge)
            {
                var id = new BrepEdgeId(edges.Count);
                edges.Add(edge);
                return id;
            }

            BrepEdgeId AddMitre(BSplineCurve curve, BrepVertexId start, BrepVertexId end) =>
                AddEdge(new(curve, new(curve.DomainStart, curve.DomainEnd), start, end) { Tolerance = zone });

            static UprightChamferAssemblyRail AsRail(BrepLoop loop, BrepEdgeId edge, BSplineCurve2d uv, BrepFaceUse outward)
            {
                var trim = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).Single(value => value.Edge == edge);
                return new(edge, uv, trim.IsReversed == outward.IsReversed);
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }
}
