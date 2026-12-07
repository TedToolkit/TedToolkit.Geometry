// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts pieces_extended in solidcore-ops/src/extend.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private BrepSheetExtension ExtendSplineSheetGrid(BrepSplineSheetGrid grid, BrepEdgeId edge, double distance,
        CertifiedSurfaceContinuation continuation, CancellationToken cancellationToken)
    {
        var incident = new HashSet<BrepFaceId>();
        foreach (var use in GetRadialEdgeUses(edge))
            incident.Add(use.Face);
        var index = 0;
        while (index < grid.Cells.Length && !incident.Contains(grid.Cells[index].Face))
            index++;
        if (index == grid.Cells.Length)
            throw new ArgumentException("The edge must belong to a face on the spline grid.", nameof(edge));

        var cell = grid.Cells[index];
        var sourceFace = GetFace(cell.Face);
        var (side, _) = ReadWholeSheetSides(sourceFace.Surface, cell.Domain, ReadOuterSheetEdges(sourceFace), edge, cancellationToken);
        var whole = grid.Surface.ActiveSurfaceBounds;
        if (SheetSideCoordinate(whole, side) != SheetSideCoordinate(cell.Domain, side))
            throw new NotSupportedException("An interior grid seam is not an extension boundary.");

        var extended = grid.Surface.ExtendBoundaryByCertifiedDistance(whole, distance, side, continuation, cell.Domain);
        if (extended.Status != CertifiedSurfaceExtensionStatus.Extended)
            return new(extended.Status, WorkableDistance: extended.WorkableDistance);

        cancellationToken.ThrowIfCancellationRequested();
        var sheet = BrepPrimitives.CreateSplineSheetGrid((BSplineSurface)extended.Surface!, grid.UCuts.AsSpan(), grid.VCuts.AsSpan(), Tolerance);
        // The builder and the source grid use the same increasing U, then V order.
        var faces = (BrepFace[])sheet._faces.Clone();
        var edges = (BrepEdge[])sheet._edges.Clone();
        var shellUses = sheet._shells[0].Faces.ToArray();
        var allowance = 10 * Math.Max(Tolerance, 1e-9);
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var old = GetFace(grid.Cells[i].Face);
            var oldDomain = grid.Cells[i].Domain;
            var output = faces[i];
            faces[i] = output.WithLoops(output.Loops.ToArray(), old.FirstSideIsReversed).WithMassAttribute(old.MassAttribute);
            shellUses[i] = shellUses[i] with { IsReversed = old.FirstSideIsReversed };
            shellUses[i + faces.Length] = shellUses[i + faces.Length] with { IsReversed = !old.FirstSideIsReversed };

            var oldEdges = ReadOuterSheetEdges(old);
            foreach (var next in sheet.ReadSplineFaceSides(output))
                if (next.Trim.Edge is { } newEdge && old.Surface.GetSideDiameter(next.Side, oldDomain).Lower > allowance &&
                    FindSheetSideEdge(old.Surface, oldDomain, next.Side, oldEdges, allowance) is { } oldEdge)
                    edges[newEdge.Index] = edges[newEdge.Index] with { MassAttribute = GetEdge(oldEdge).MassAttribute };
        }
        var result = new Brep(sheet._vertices, edges, sheet._loops, faces, [new(new(0), shellUses)], sheet._regions, Tolerance);
        if (result.CheckTopology(cancellationToken).Length != 0)
            throw new NotSupportedException("The extended grid could not be reconstructed as a valid sheet.");
        return new(CertifiedSurfaceExtensionStatus.Extended, result);
    }

    private static double SheetSideCoordinate(Bounds2d bounds, SurfaceBoundarySides side) => side switch
    {
        SurfaceBoundarySides.MinimumU => bounds.Min.X,
        SurfaceBoundarySides.MaximumU => bounds.Max.X,
        SurfaceBoundarySides.MinimumV => bounds.Min.Y,
        _ => bounds.Max.Y,
    };
}
