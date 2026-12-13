// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/seam_turn.rs::turn_seam for full periodic spline bands.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Moves a full periodic face's seam to another ruling and rebuilds its shared rim trims.</summary>
    /// <param name="face">The band face in this body.</param>
    /// <param name="parameter">A finite interior parameter on the face's closed axis.</param>
    /// <param name="body">The edited snapshot on success, or this snapshot when the seam cannot be moved.</param>
    /// <param name="cancellationToken">Cancels boundary recognition and rebuilding.</param>
    /// <returns>True when the seam moved without changing the covered geometry.</returns>
    /// <remarks>The closed axis starts at the supplied parameter. A complete band on affine planar caps retains
    /// its face and edge IDs. A smoothly closed spline band with trimmed rims retains its face ID and rebuilds
    /// the seam and the edges it crosses.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid or the parameter is nonfinite.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryMovePeriodicBandSeam(BrepFaceId face, double parameter, out Brep body, CancellationToken cancellationToken = default)
    {
        var entity = RequireFaceForQuery(face);
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        cancellationToken.ThrowIfCancellationRequested();
        foreach (var rim in GetFaceEdgeIds(face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(rim);
            if (edge.StartVertex is null || edge.StartVertex != edge.EndVertex || ReadPeriodicBand(entity, rim) is not { } band)
                continue;
            if (band.Surface.MoveClosedUSeam(parameter) is { } turned &&
                ReplacePeriodicBandSeam(face, band, turned, cancellationToken) is { } edited)
            {
                body = edited;
                return true;
            }
            break;
        }
        if (TryMoveSmoothTrimmedBandSeam(face, entity, parameter, cancellationToken) is { } trimmed)
        {
            body = trimmed;
            return true;
        }
        body = this;
        return false;
    }

    private Brep? TryMoveSmoothTrimmedBandSeam(BrepFaceId face, BrepFace source, double parameter,
        CancellationToken cancellationToken)
    {
        if (source is not { Plane: null, SurfaceLabel: null, DraftedSurface: null, ScrewSweepDefinition: null,
                NativeScrewProvenance: null } || source.Surface.ActiveSurfaceBounds != source.NurbsForm.ActiveSurfaceBounds ||
            !TryReadSeamBandChart(source, out var chart, out var swapped) ||
            !chart.ActiveSurfaceBounds.U.Contains(parameter) ||
            !chart.TryMoveSmoothSeam(SurfaceParameterAxis.U, parameter, Tolerance, out var turned) || !IsManifoldSolid)
            return null;
        try
        {
            if (!CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
                return null;
            return MoveBandSeamAcrossRimCutouts(face, frame: null, chart, turned, swapped, parameter, cancellationToken);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }
    }

    private Brep? ReplacePeriodicBandSeam(BrepFaceId id, PeriodicBand band, BSplineSurface surface, CancellationToken cancellationToken)
    {
        var originalFace = GetFace(id);
        var startId = GetEdge(band.Bottom.Edge).StartVertex!.Value;
        var endId = GetEdge(band.Top.Edge).StartVertex!.Value;
        var oldSeam = GetEdge(band.Seam);
        var seamUses = GetRadialEdgeUses(band.Seam);
        if (startId == endId || seamUses.Length != 2 || seamUses[0].Face != id || seamUses[1].Face != id ||
            oldSeam.MassAttribute.HasValue || oldSeam.CurveLabel is not null || GetVertex(startId).MassAttribute.HasValue ||
            GetVertex(endId).MassAttribute.HasValue || ((oldSeam.StartVertex, oldSeam.EndVertex) != (startId, endId) &&
                (oldSeam.StartVertex, oldSeam.EndVertex) != (endId, startId)))
            return null;
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i == band.Seam.Index || i == band.Bottom.Edge.Index || i == band.Top.Edge.Index)
                continue;
            var edge = _edges[i];
            if (edge.StartVertex == startId || edge.EndVertex == startId || edge.StartVertex == endId || edge.EndVertex == endId)
                return null;
        }

        var vertices = _vertices.ToArray();
        var edges = _edges.ToArray();
        var loops = _loops.ToArray();
        var faces = _faces.ToArray();
        var bounds = surface.ActiveSurfaceBounds;
        var start = surface.Evaluate(bounds.U.Min, bounds.V.Min);
        var end = surface.Evaluate(bounds.U.Min, bounds.V.Max);
        if (!start.IsFinite || !end.IsFinite || start == end)
            return null;
        try
        {
            if (!ReplaceRim(band.Bottom, bounds.V.Min) || !ReplaceRim(band.Top, bounds.V.Max))
                return null;
            var line = new LineSegment3d(start, end).ToBSplineCurve().Reparameterize(oldSeam.Interval);
            edges[band.Seam.Index] = oldSeam with { Curve = line, StartVertex = startId, EndVertex = endId };
            vertices[startId.Index] = vertices[startId.Index] with { Point = start };
            vertices[endId.Index] = vertices[endId.Index] with { Point = end };
            var loop = originalFace.Loops[0];
            loops[loop.Index] = new(CreatePeriodicBandTrims(surface, band.Swapped, band.Bottom, band.Top, band.Seam, oldSeam.Interval));
            faces[id.Index] = new(band.Swapped ? surface.SwapUV() : surface, [loop], originalFace.FirstSideIsReversed,
                originalFace.MassAttribute, surfaceLabel: originalFace.SurfaceLabel);
            var radial = _authoredRadialUses?.ToArray();
            if (radial is not null)
            {
                radial[band.Seam.Index] = null;
                radial[band.Bottom.Edge.Index] = null;
                radial[band.Top.Edge.Index] = null;
            }
            var rebuilt = new Brep(vertices, edges, loops, faces, _shells, _regions, radial, tolerance: Tolerance);
            return rebuilt.CheckTopology(cancellationToken).Length == 0 ? rebuilt : null;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return null;
        }

        bool ReplaceRim(PeriodicBandRim rim, double station)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(rim.Edge);
            var replacement = WithPeriodicRimCurve(edge, rim, surface, station);
            if (!ReprojectPeriodicCapTrim(id, rim.Edge, replacement, loops))
                return false;
            edges[rim.Edge.Index] = replacement;
            return true;
        }
    }

    private static BrepEdge WithPeriodicRimCurve(BrepEdge edge, PeriodicBandRim rim, BSplineSurface surface, double station)
    {
        var iso = surface.CreateIsoCurveAtV(station);
        return edge with { Curve = (rim.Increases ? iso : iso.Reverse()).Reparameterize(edge.Interval) };
    }

    private bool ReprojectPeriodicCapTrim(BrepFaceId wall, BrepEdgeId rim, BrepEdge replacement, IList<BrepLoop> loops)
    {
        var uses = GetRadialEdgeUses(rim);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face || uses[0].Face != wall && uses[1].Face != wall)
            return false;
        var occurrence = uses[0].Face == wall ? uses[1] : uses[0];
        var cap = GetFace(occurrence.Face);
        if (cap.ProceduralBlend is not null || cap.ProceduralSweep is not null ||
            (cap.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(cap.Surface, relativeTolerance: 0)) is not { } plane)
            return false;
        var loop = cap.Loops[occurrence.LoopIndex];
        var original = loops[loop.Index];
        var trims = Enumerable.Range(0, original.TrimCount).Select(original.GetTrim).ToArray();
        var use = trims[occurrence.TrimIndex];
        trims[occurrence.TrimIndex] = use with
        {
            ParameterCurve = ProjectControlBoundary(replacement, plane, cap.Surface.ActiveSurfaceBounds, rim),
        };
        loops[loop.Index] = new(trims, original.Vertex);
        return true;
    }
}
