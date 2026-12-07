// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts whole-side selection and single-face continuation in solidcore-ops/src/extend.rs.

namespace TedToolkit.Geometry;

/// <summary>The outcome of continuing a sheet along a modeled edge.</summary>
/// <param name="Status">The certified result of the continuation.</param>
/// <param name="Body">The new sheet on success, or null if no extension was made.</param>
/// <param name="WorkableDistance">A shorter distance the solver established, when available.</param>
public readonly record struct BrepSheetExtension(CertifiedSurfaceExtensionStatus Status, Brep? Body = null,
    double? WorkableDistance = null);

public sealed partial class Brep
{
    /// <summary>Continues a sheet across the selected boundary by a distance in model units.</summary>
    /// <param name="edge">An outer edge of this sheet. On curved supports it must span a whole side.</param>
    /// <param name="distance">The finite positive distance in model units.</param>
    /// <param name="continuation">Natural, tangent, or curvature continuation.</param>
    /// <param name="cancellationToken">Cancels edge selection and construction.</param>
    /// <returns>The new sheet or the geometric outcome of a refused continuation.</returns>
    /// <remarks>A plane grows its outer trim, including coplanar faces that merge into one face.
    /// A curved face continues its entire support rectangle. A grid of one spline surface continues together
    /// and retains the original split lines. Its extension distance is measured at the selected cell.
    /// A spline face can also carry its adjoining planes as the common sides grow.
    /// The result keeps primary face orientations and transfers the attributes of the continued faces and edges.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge, distance, or continuation is invalid.</exception>
    /// <exception cref="ArgumentException">The edge does not occur on the outer loop.</exception>
    /// <exception cref="NotSupportedException">The sheet or its selected boundary cannot be continued in this configuration.</exception>
    public BrepSheetExtension ExtendSheet(BrepEdgeId edge, double distance,
        CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Natural, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (continuation is not (CertifiedSurfaceContinuation.Natural or CertifiedSurfaceContinuation.Tangent or CertifiedSurfaceContinuation.Curvature))
            throw new ArgumentOutOfRangeException(nameof(continuation));
        RequireEdgeForQuery(edge);
        if (!IsSheet || _faces.Length == 0)
            throw new NotSupportedException("Sheet continuation requires an open face shell.");
        if (_faces.Length > 1)
        {
            if (TryReadSplineSheetGridCore(requireSingleTrimPerSide: false, out var grid, cancellationToken))
                return ExtendSplineSheetGrid(grid, edge, distance, continuation, cancellationToken);
            if (_faces.All(IsPlanarSheetFace))
                return ExtendMergedPlanarSheet(edge, distance, cancellationToken);
            var uses = GetRadialEdgeUses(edge);
            if (uses.IsEmpty)
                throw new ArgumentException("The edge must belong to the sheet's boundary.", nameof(edge));
            var first = uses[0].Face;
            foreach (var use in uses[1..])
                if (use.Face.Index < first.Index)
                    first = use.Face;
            var result = ExtendSheetSide(first, edge, distance, continuation, cancellationToken);
            return new(result.Status, result.Body, result.WorkableDistance);
        }

        var face = _faces[0];
        if (IsPlanarSheetFace(face))
            return new(CertifiedSurfaceExtensionStatus.Extended, ExtendPlanarTrim(new(0), edge, distance, cancellationToken).Body);
        if (face.Loops.Length != 1)
            throw new NotSupportedException("A curved sheet requires a single outer loop.");
        var outer = ReadOuterSheetEdges(face);
        if (!outer.Contains(edge))
            throw new ArgumentException("The edge must belong to the outer loop.", nameof(edge));

        var domain = face.Surface.ActiveSurfaceBounds;
        if (domain != face.NurbsForm.ActiveSurfaceBounds)
            throw new NotSupportedException("The face must occupy the whole rectangle of its support.");
        var (selected, sideEdges) = ReadWholeSheetSides(face.Surface, domain, outer, edge, cancellationToken);
        var extended = ContinueSheetSupport(face, domain, selected, distance, continuation);
        if (extended.Result.Status != CertifiedSurfaceExtensionStatus.Extended)
            return new(extended.Result.Status, WorkableDistance: extended.Result.WorkableDistance);

        cancellationToken.ThrowIfCancellationRequested();
        var resultDomain = extended.Result.Domain;
        var support = extended.Result.Surface!;
        var label = CertifiedSurfaceExtensions.GetAnalyticSplineLabel(support);
        var spline = support switch
        {
            BSplineSurface s => s.Extract(resultDomain),
            ProceduralBlendSurface3d blend => blend.NurbsForm.Extract(resultDomain),
            _ when label is not null => ReadSheetAnalyticSpline(label, resultDomain),
            _ => throw new NotSupportedException("The continued support has no portable spline form."),
        };
        if (extended.Chart is { } chart)
            spline = chart.RestoreSheetAxes(spline);
        var body = BrepPrimitives.CreateSurfaceSheetCore(spline, null, label, Tolerance,
            face.FirstSideIsReversed, face.MassAttribute, out var outputSides);
        var edges = (BrepEdge[])body._edges.Clone();
        for (var i = 0; i < sideEdges.Length; i++)
            if (sideEdges[i] is { } oldEdge && outputSides[i] is { } newEdge)
                edges[newEdge.Index] = edges[newEdge.Index] with { MassAttribute = GetEdge(oldEdge).MassAttribute };
        body = new(body._vertices, edges, body._loops, body._faces, body._shells, body._regions, Tolerance);
        if (support is ProceduralBlendSurface3d definition)
            body = body.WithProceduralBlend(new(0), definition);
        return new(CertifiedSurfaceExtensionStatus.Extended, body);
    }

    private BrepSheetExtension ExtendMergedPlanarSheet(BrepEdgeId edge, double distance, CancellationToken cancellationToken)
    {
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 1)
            throw new NotSupportedException("A seam between the planar faces is not a continuation boundary.");
        var original = GetEdge(edge);
        var point = original.Curve.Evaluate(original.Interval.Midpoint);
        var merged = RemoveRedundantTopologyCore([], [], joinPlanarSplineEdges: true, cancellationToken);
        if (merged._faces.Length != 1 || merged._faces[0].Loops.IsEmpty)
            throw new NotSupportedException("The planar faces could not merge into one face.");
        var allowance = 10 * Math.Max(Tolerance, 1e-9);
        var closest = double.PositiveInfinity;
        BrepEdgeId? survivor = null;
        foreach (var use in merged.GetLoop(merged._faces[0].Loops[0]).Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (merged.ClosestPointOnEdge(use.Edge, point, allowance) is { } hit && hit.Distance <= allowance && hit.Distance < closest)
            {
                closest = hit.Distance;
                survivor = use.Edge;
            }
        }
        if (survivor is not { } boundary)
            throw new NotSupportedException("The selected edge has no surviving outer boundary.");
        return new(CertifiedSurfaceExtensionStatus.Extended, merged.ExtendPlanarTrim(new(0), boundary, distance, cancellationToken).Body);
    }

    private static bool IsPlanarSheetFace(BrepFace face) =>
        face.Plane is not null || SurfaceParameterCurves.TryReadAffinePatch(face.Surface) is not null;

    private static BSplineSurface ReadSheetAnalyticSpline(IBrepFaceLabel label, Bounds2d resultDomain)
    {
        var form = SurfaceSplineForm.CreateOnOwnArcs(label, resultDomain);
        return form.Spline.Extract(form.ModeledDomain);
    }

    private (SurfaceBoundarySides Selected, BrepEdgeId?[] Sides) ReadWholeSheetSides(BSplineSurface surface, Bounds2d domain,
        BrepEdgeId[] outer, BrepEdgeId picked, CancellationToken cancellationToken)
    {
        var allowance = 10 * Math.Max(Tolerance, 1e-9);
        var original = new BrepEdgeId?[4];
        var grow = SurfaceBoundarySides.None;
        // Resolve a seam choice in the native order when one edge bounds both ends of an axis.
        foreach (var i in new[] { 3, 1, 0, 2 })
        {
            var side = BrepPrimitives.SheetBoxSides[i];
            var diameter = surface.GetSideDiameter(side, domain);
            if (diameter.Upper <= allowance)
                continue;
            if (diameter.Lower <= allowance)
                throw new NotSupportedException("The side cannot be classified as a regular boundary or a pole.");

            var whole = true;
            for (var step = 0; step <= 9; step++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var p = ReadSheetSidePoint(surface, domain, side, step / 9d);
                var pickedHere = IsNearEdge(picked, p);
                if (!pickedHere && !Array.Exists(outer, e => e != picked && IsNearEdge(e, p)))
                    throw new NotSupportedException("The sheet boundary does not trace the entire support rectangle.");
                whole &= pickedHere;
            }
            if (whole)
                grow = side;
            original[i] = FindSheetSideEdge(surface, domain, side, outer, allowance);
        }
        if (grow == SurfaceBoundarySides.None)
            throw new NotSupportedException("The selected edge does not span an entire side of the support rectangle.");
        return (grow, original);

        bool IsNearEdge(BrepEdgeId id, Point3d p) => ClosestPointOnEdge(id, p, allowance) is { } hit && hit.Distance <= allowance;
    }

    private BrepEdgeId[] ReadOuterSheetEdges(BrepFace face) => GetLoop(face.Loops[0]).Edges.ToArray()
        .Select(use => use.Edge).Distinct().ToArray();

    private BrepEdgeId? FindSheetSideEdge(BSplineSurface surface, Bounds2d domain, SurfaceBoundarySides side,
        ReadOnlySpan<BrepEdgeId> edges, double allowance)
    {
        var point = ReadSheetSidePoint(surface, domain, side, .5);
        BrepEdgeId? closest = null;
        var gap = double.PositiveInfinity;
        foreach (var id in edges)
            if (ClosestPointOnEdge(id, point, allowance) is { } hit && hit.Distance <= allowance && hit.Distance < gap)
            {
                closest = id;
                gap = hit.Distance;
            }
        return closest;
    }

    private static Point3d ReadSheetSidePoint(BSplineSurface surface, Bounds2d domain, SurfaceBoundarySides side, double fraction) => side switch
    {
        SurfaceBoundarySides.MinimumU => surface.Evaluate(domain.Min.X, domain.V.Evaluate(fraction)),
        SurfaceBoundarySides.MaximumU => surface.Evaluate(domain.Max.X, domain.V.Evaluate(fraction)),
        SurfaceBoundarySides.MinimumV => surface.Evaluate(domain.U.Evaluate(fraction), domain.Min.Y),
        _ => surface.Evaluate(domain.U.Evaluate(fraction), domain.Max.Y),
    };
}
