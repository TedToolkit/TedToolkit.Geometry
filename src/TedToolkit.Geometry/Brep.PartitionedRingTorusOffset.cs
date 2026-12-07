// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts torus support offsets and retained boundary assembly in solidcore/src/offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private TorusFaceLabel? ReadPartitionedRingTorus(CancellationToken cancellationToken)
    {
        if (_faces.Length < 2 || _faces[0].SurfaceLabel is not TorusFaceLabel first ||
            !(first.MajorRadius > first.MinorRadius && first.MinorRadius > 0))
            return null;
        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (face.SurfaceLabel is not TorusFaceLabel label || label.MajorRadius != first.MajorRadius ||
                label.MinorRadius != first.MinorRadius || label.Frame.Origin != first.Frame.Origin ||
                label.Frame.ZAxis.Subtract(first.Frame.ZAxis).Length > 1e-12 ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                !face.NurbsForm.LiesOnAnalyticSupport(new TorusSurface3d(label.Frame, label.MajorRadius, label.MinorRadius)))
                return null;
        }
        return first;
    }

    private Brep MovePartitionedRingTorus(TorusFaceLabel torus, double radius, double tolerance, CancellationToken cancellationToken)
    {
        RequireRegularRingTorusOffset(torus.MajorRadius, torus.MinorRadius, radius, tolerance);
        var faces = (BrepFace[])_faces.Clone();
        var loops = (BrepLoop[])_loops.Clone();
        var vertices = (BrepVertex[])_vertices.Clone();
        var edges = (BrepEdge[])_edges.Clone();
        var mappedVertices = new bool[vertices.Length];
        var mappedEdges = new bool[edges.Length];
        var selected = new bool[faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            selected[i] = true;
            var part = BrepStitcher.KeepFaces(this, selected, out var edgeMap, out var vertexMap,
                keepRadialOrder: true, keepWires: false).WithTolerance(tolerance);
            selected[i] = false;
            var face = part._faces[0];
            var label = (TorusFaceLabel)face.SurfaceLabel!;
            var support = new TorusSurface3d(label.Frame, label.MajorRadius, label.MinorRadius);
            var form = OffsetToroidalForm(face.NurbsForm, support, radius, hasSeam: true, rectangularBoundary: false, out _);
            var displaced = part.ReplaceRegularOffsetChart(form, label with { MinorRadius = radius }, part.TryReadOffsetSplineSides(face));
            foreach (var (source, local) in vertexMap)
            {
                var previous = vertices[source.Index];
                var moved = displaced.GetVertex(local);
                if (mappedVertices[source.Index])
                {
                    var gap = moved.Point.OffsetFrom(previous.Point).Length;
                    if (gap > Math.Max(tolerance, previous.Tolerance))
                        throw new NotSupportedException("The displaced toroidal charts do not share one boundary vertex.");
                    vertices[source.Index] = previous with { Tolerance = Math.Max(gap, Math.Max(moved.Tolerance, previous.Tolerance)) };
                }
                else
                {
                    vertices[source.Index] = moved;
                    mappedVertices[source.Index] = true;
                }
            }
            foreach (var (source, local) in edgeMap)
            {
                var previous = edges[source.Index];
                var moved = displaced.GetEdge(local);
                if (mappedEdges[source.Index] && (previous.Interval != moved.Interval ||
                    previous.Curve is not BSplineCurve current || moved.Curve is not BSplineCurve candidate ||
                    !current.FitsAlignedCurve(candidate, Math.Max(tolerance, previous.Tolerance))))
                    throw new NotSupportedException("The displaced toroidal charts do not share one edge parameterization.");
                edges[source.Index] = previous with
                {
                    Curve = mappedEdges[source.Index] ? previous.Curve : moved.Curve,
                    CurveLabel = mappedEdges[source.Index] ? previous.CurveLabel : moved.CurveLabel,
                    Interval = moved.Interval,
                    Tolerance = Math.Max(previous.Tolerance, moved.Tolerance),
                };
                mappedEdges[source.Index] = true;
            }

            var old = _faces[i];
            var changed = displaced._faces[0];
            var sourceEdges = edgeMap.ToDictionary(entry => entry.Value, entry => entry.Key);
            for (var j = 0; j < old.Loops.Length; j++)
            {
                var local = displaced.GetLoop(changed.Loops[j]);
                var trims = new BrepTrim[local.TrimCount];
                for (var k = 0; k < trims.Length; k++)
                {
                    var trim = local.GetTrim(k);
                    if (trim.Edge is not { } edge)
                        throw new NotSupportedException("The toroidal partition requires regular boundary trims.");
                    trims[k] = trim with { Edge = sourceEdges[edge] };
                }
                loops[old.Loops[j].Index] = new(trims);
            }
            faces[i] = changed.WithLoops(old.Loops.ToArray()).WithTolerance(old.Tolerance);
        }
        if (mappedVertices.Any(mapped => !mapped) || mappedEdges.Any(mapped => !mapped))
            throw new NotSupportedException("The toroidal partition includes topology outside its analytic faces.");
        var movedBody = new Brep(vertices, edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: tolerance);
        if (!movedBody.IsManifoldSolid || movedBody.CheckTopology(cancellationToken).Length != 0)
            throw new InvalidOperationException("The displaced toroidal partitions do not form a manifold boundary.");
        return movedBody.RunToleranceGapPass(update: true, BrepToleranceScope.Body, cancellationToken).Body;
    }

    private bool HasValidPartitionedRingTorusOrientation(CancellationToken cancellationToken)
    {
        var solid = CheckOutwardSolid(cancellationToken: cancellationToken);
        if (solid.IsOutward)
            return true;
        if (solid.Status is not (BrepSolidCheckStatus.VolumeUnavailable or BrepSolidCheckStatus.UndecidedVolume))
            return false;

        // The preceding checks establish regular faces and closed incidence. The
        // torus normal has a fixed orientation relative to its tube on each face.
        var seen = false;
        foreach (var region in _regions)
        {
            if (!region.IsExterior)
                continue;
            foreach (var shell in region.Shells)
            foreach (var use in GetShell(shell).Faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = GetFace(use.Face);
                if (face.SurfaceLabel is not TorusFaceLabel torus || !TryGetFaceInteriorPoint(use.Face, out var site) ||
                    !face.Surface.TryEvaluateNormal(site.SurfaceParameters.X, site.SurfaceParameters.Y, out var normal))
                    return false;
                var offset = site.Point.OffsetFrom(torus.Frame.Origin);
                var axis = torus.Frame.ZAxis;
                if (!offset.Subtract(axis.Scale(offset.Dot(axis))).TryNormalizeDirection(out var radial))
                    return false;
                var tube = offset.Subtract(radial.Scale(torus.MajorRadius));
                var sign = normal.Dot(tube);
                if (!(use.IsReversed ? sign < 0 : sign > 0))
                    return false;
                seen = true;
            }
        }
        return seen;
    }

    private Brep ShellPartitionedRingTorus(TorusFaceLabel torus, double thickness, double tolerance,
        CancellationToken cancellationToken)
    {
        var moved = MovePartitionedRingTorus(torus, torus.MinorRadius + thickness, tolerance, cancellationToken);
        var (outer, inner) = thickness > 0 ? (moved, this) : (this, moved);
        var outerUses = new BrepFaceUse[_faces.Length];
        var cavityUses = new BrepFaceUse[_faces.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            outerUses[i] = outer.ReadOutwardFaceUse(new(i));
            var use = inner.ReadOutwardFaceUse(new(i));
            cavityUses[i] = new(new(i + _faces.Length), !use.IsReversed);
        }
        return BuildNestedWall(BrepStitcher.Compose([outer, inner]), outerUses, [cavityUses], tolerance, cancellationToken);
    }
}
