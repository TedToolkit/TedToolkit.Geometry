// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts face test 24 in topology/brep/validation/assert_valid/face.rs.

namespace TedToolkit.Geometry;

/// <summary>The location of one natural support pole relative to a trimmed face.</summary>
/// <param name="Pole">The natural boundary, its midpoint parameters and model position.</param>
/// <param name="Location">The pole's relationship to the modeled face.</param>
/// <param name="Vertex">The vertex representing the pole, when present.</param>
/// <param name="Edge">The boundary edge containing an unrepresented pole, when present.</param>
/// <param name="FaceParameters">The modeled UV witness for an interior pole, when present.</param>
public readonly record struct BrepFacePoleCheck(SurfacePole3d Pole, BrepFacePointLocation Location,
    BrepVertexId? Vertex = null, BrepEdgeId? Edge = null, Point2d? FaceParameters = null)
{
    /// <summary>Gets whether this pole lies on a face or edge that should mark it with a vertex.</summary>
    public bool RequiresVertex => Location is BrepFacePointLocation.Interior or BrepFacePointLocation.Edge;
}

public sealed partial class Brep
{
    /// <summary>Checks whether the poles of the natural support are represented in the trimmed face's topology.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="cancellationToken">Cancels the pole, boundary, and trim scans.</param>
    /// <returns>Pole findings in natural boundary order. The result is empty when no exact pole was found.</returns>
    /// <remarks>With at least one exact pole, the check also considers approximate poles within half the body tolerance.
    /// Face vertices take precedence over edges. Points on the support are tested against the modeled chart and trim loops.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="ArithmeticException">The surface, trims, or their contact cannot be resolved at the available precision.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepFacePoleCheck[] CheckFacePoles(BrepFaceId face, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        var (exact, _, poles) = entity.NurbsForm.GetSingularities(Tolerance / 2);
        if (exact == SurfaceBoundarySides.None)
            return [];

        var (vertices, edges) = GetFaceBoundary(entity);
        var results = new BrepFacePoleCheck[poles.Length];
        FaceUvRegion? region = null;
        for (var i = 0; i < poles.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            results[i] = ClassifyPole(poles[i]);
        }
        return results;

        BrepFacePoleCheck ClassifyPole(SurfacePole3d pole)
        {
            foreach (var id in vertices)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var vertex = GetVertex(id);
                if (vertex.Point.OffsetFrom(pole.Position).Length <= Math.Max(Tolerance, vertex.Tolerance))
                    return new(pole, BrepFacePointLocation.Vertex, Vertex: id);
            }
            foreach (var id in edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = GetEdge(id);
                var options = new CurvePointSearchOptions(CurvePointQuery.Intersect, Math.Max(Tolerance, edge.Tolerance), SingleResult: true);
                if (BrepCurveGeometry.SolvePoint(edge, pole.Position, options).Length != 0)
                    return new(pole, BrepFacePointLocation.Edge, Edge: id);
            }
            if (entity.Loops.IsEmpty || GetLoop(entity.Loops[0]).TrimCount == 0)
                return new(pole, BrepFacePointLocation.Outside);
            region ??= new(this, entity, trimRecoveryTolerance: Tolerance, cancellationToken: cancellationToken);
            var witness = FindFacePoleInterior(entity.Surface, region, pole, cancellationToken);
            return witness is { } uv ? new(pole, BrepFacePointLocation.Interior, FaceParameters: uv) :
                new(pole, BrepFacePointLocation.Outside);
        }
    }

    private Point2d? FindFacePoleInterior(BSplineSurface surface, FaceUvRegion region, SurfacePole3d pole,
        CancellationToken cancellationToken)
    {
        var chart = surface.ActiveSurfaceBounds;
        if (Matches(pole.Parameters))
            return pole.Parameters;

        // Test the part of the pole's parameter line inside the modeled chart before dropping the 3D point.
        // A single UV representative can miss a trim that covers a different portion of a collapsed side.
        var constantU = pole.Side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;
        var constant = constantU ? pole.Parameters.X : pole.Parameters.Y;
        if ((constantU ? chart.U : chart.V).Contains(constant))
        {
            var varying = constantU ? region.Domain.V : region.Domain.U;
            Point3d At(double value) => constantU ? new(constant, value, 0) : new(value, constant, 0);
            var line = new BSplineCurve(1, [At(varying.Min), At(varying.Max)], [0, 0, 1, 1]);
            foreach (var interval in region.ClipParameterIntervals(line, cancellationToken))
            {
                var sample = line.Evaluate(interval.Midpoint);
                var uv = new Point2d(sample.X, sample.Y);
                if (Matches(uv))
                    return uv;
            }
        }

        cancellationToken.ThrowIfCancellationRequested();
        var contacts = surface.SolvePoint(pole.Position, new(SurfacePointQuery.Intersect, Tolerance), region.Domain);
        foreach (var contact in contacts)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (Matches(contact.Parameters.Midpoint))
                return contact.Parameters.Midpoint;
        }
        return null;

        bool Matches(Point2d uv) => chart.Contains(uv) && region.IsInterior(uv) &&
            surface.Evaluate(uv.X, uv.Y).OffsetFrom(pole.Position).Length <= Tolerance;
    }
}
