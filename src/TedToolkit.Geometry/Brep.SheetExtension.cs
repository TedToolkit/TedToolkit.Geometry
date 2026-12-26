// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts whole-side selection and single-face continuation in solidcore-ops/src/extend.rs.

namespace TedToolkit.Geometry;

/// <summary>The outcome of continuing a sheet along a modeled edge.</summary>
/// <param name="Status">The certified result of the continuation.</param>
/// <param name="Body">The new sheet on success, or null if no extension was made.</param>
/// <param name="WorkableDistance">A shorter distance the solver established, when available.</param>
public readonly record struct BrepSheetExtension(CertifiedSurfaceExtensionStatus Status, Brep? Body = null,
    double? WorkableDistance = null)
{
    /// <summary>Gets how many sampled offset pieces had no whole-interval enclosure before assembly.</summary>
    public int UnprovedMovedPieces { get; init; }

    /// <summary>Gets the check for a strip crossing the original face on a single support rectangle.</summary>
    /// <value>The contact decision or null for a path that does not generate a strip outside a whole side.</value>
    public SheetExtensionReturnStatus? ReturnCheck { get; init; }
}

public sealed partial class Brep
{
    /// <summary>Continues a sheet across the selected boundary by a distance in model units.</summary>
    /// <param name="edge">An outer edge of this sheet. On curved supports it must span a whole side.</param>
    /// <param name="distance">The finite positive distance in model units.</param>
    /// <param name="continuation">Natural, tangent, or curvature continuation.</param>
    /// <param name="cancellationToken">Cancels edge selection and construction.</param>
    /// <returns>The new sheet or the geometric outcome of a refused continuation.</returns>
    /// <remarks>A plane grows its outer trim, including coplanar faces that merge into one face.
    /// On a rectangular spline trim inside a larger support, a geodesic offset can move the selected
    /// side within that support when both adjacent sides carry straight through its new ends.
    /// A whole curved spline side uses a uniform step when the row lengths agree. Otherwise it tries to
    /// offset the edge on the growing support and falls back to its middle if the trim cannot be built.
    /// Use <see cref="ExtendSheetMeasured"/> for the reason or to request a midpoint measurement. A grid of one spline surface continues together
    /// and retains the original split lines. Its extension distance is measured at the selected cell.
    /// A spline face can also carry its adjoining planes as the common sides grow.
    /// The result keeps primary face orientations and transfers the attributes of the continued faces and edges.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge, distance, or continuation is invalid.</exception>
    /// <exception cref="ArgumentException">The edge does not occur on the outer loop.</exception>
    /// <exception cref="NotSupportedException">The sheet or its selected boundary cannot be continued in this configuration.</exception>
    public BrepSheetExtension ExtendSheet(BrepEdgeId edge, double distance,
        CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Natural, CancellationToken cancellationToken = default) =>
        ExtendSheetMeasured(edge, distance, SheetExtensionMeasure.AllAlong, continuation, cancellationToken).Result;

    private BrepSheetExtension ExtendSheetAtMiddle(BrepEdgeId edge, double distance, CertifiedSurfaceContinuation continuation,
        CancellationToken cancellationToken)
    {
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
            return ExtendInteriorSheetTrim(face, edge, outer, distance, cancellationToken);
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

    // topology/brep/trim_extend/curved.rs::trimmed, restricted to an interior
    // rectangular trim with straight neighbors and no need to grow the natural net.
    private BrepSheetExtension ExtendInteriorSheetTrim(BrepFace face, BrepEdgeId picked, BrepEdgeId[] outer, double distance,
        CancellationToken token, BSplineSurface? continued = null)
    {
        var support = continued ?? face.NurbsForm;
        var rectangle = face.Surface.ActiveSurfaceBounds;
        var domain = support.ActiveSurfaceBounds;
        if (!(distance > Tolerance && Tolerance > 0) || face.SurfaceLabel is not null || face.ProceduralBlend is not null ||
            face.ProceduralSweep is not null || face.DraftedSurface is not null || outer.Length != 4)
            throw new NotSupportedException("Trim continuation requires a regular spline rectangle and a move past its tolerance.");
        var (_, original) = ReadWholeSheetSides(face.Surface, rectangle, outer, picked, token);
        var index = Array.IndexOf(original, (BrepEdgeId?)picked);
        if (index < 0 || original.Any(id => id is null) || original.Distinct().Count() != 4)
            throw new NotSupportedException("The selected side must have two distinct neighbors.");
        var alongU = index % 2 == 0;
        var increasing = index is 1 or 2;
        var across = alongU ? rectangle.V : rectangle.U;
        var along = alongU ? rectangle.U : rectangle.V;
        var at = increasing ? across.Max : across.Min;
        var ends = new[] { along.Min, along.Max };
        var source = GetEdge(picked);
        if (BrepCurveGeometry.ReadExactAffineSpline(source.Curve, source.Interval) is not { } guide)
            throw new NotSupportedException("The trim guide must have an exact spline form.");
        var first = At(at, along.Min);
        var last = At(at, along.Max);
        var start = guide.Evaluate(guide.DomainStart);
        var finish = guide.Evaluate(guide.DomainEnd);
        if (start.OffsetFrom(first).Length > Tolerance || finish.OffsetFrom(last).Length > Tolerance)
        {
            if (finish.OffsetFrom(first).Length > Tolerance || start.OffsetFrom(last).Length > Tolerance)
                throw new NotSupportedException("The guide must span the selected side.");
            guide = guide.Reverse();
        }

        guide = ReadMovedSheetGuide(guide, Tolerance);
        var outward = alongU == increasing ? CurveOffsetSide.Left : CurveOffsetSide.Right;
        BSplineCurve moved;
        int open;
        try
        {
            (moved, open) = MakeMovedSheetEdge(support, guide, distance, outward, token);
        }
        catch (GeodesicOffsetException refusal)
        {
            throw new NotSupportedException("The selected trim cannot move within the available support.", refusal);
        }
        // A straight neighbor's geodesic is its own line when the continuation
        // stays straight on the support. A common isocurve gives a rectangular
        // result only if the geodesic fit agrees on the entire lift.
        var begin = moved.Evaluate(moved.DomainStart);
        var end = moved.Evaluate(moved.DomainEnd);
        var near = Carry(0, begin);
        var far = Carry(1, end);
        var station = near.Parameter;
        if (At(station, along.Max).OffsetFrom(end).Length > Tolerance ||
            At(far.Parameter, along.Min).OffsetFrom(begin).Length > Tolerance)
            return AssembleVariableTrim();

        var expanded = new ParameterInterval(increasing ? across.Min : station, increasing ? station : across.Max);
        var bounds = alongU ? rectangle.WithV(expanded) : rectangle.WithU(expanded);
        var sheet = BrepPrimitives.CreateSurfaceSheetCore(support, bounds, null, Tolerance, face.FirstSideIsReversed,
            face.MassAttribute, out var output);
        var edges = (BrepEdge[])sheet._edges.Clone();
        for (var i = 0; i < output.Length; i++)
        {
            if (output[i] is not { } id || original[i] is not { } old)
                throw new NotSupportedException("The carried boundary must remain regular.");
            edges[id.Index] = edges[id.Index] with { MassAttribute = GetEdge(old).MassAttribute };
        }
        var retained = output[index]!.Value;
        var trace = sheet.GetLoop(new(0)).GetTrim(index).ParameterCurve;
        moved = moved.Reparameterize(edges[retained.Index].Interval);
        if (!moved.TryBoundLiftGap(trace, support, out var gap, resolution: Tolerance * .01,
                sufficientBound: Tolerance, cancellationToken: token) || gap > Tolerance)
            return AssembleVariableTrim();
        edges[retained.Index] = edges[retained.Index] with { Curve = moved, Tolerance = gap };
        var result = new Brep(sheet._vertices, edges, sheet._loops, sheet._faces, sheet._shells, sheet._regions, Tolerance);
        return new(CertifiedSurfaceExtensionStatus.Extended, result) { UnprovedMovedPieces = open };

        Point3d At(double fixedCoordinate, double t) => alongU ? support.Evaluate(t, fixedCoordinate) :
            support.Evaluate(fixedCoordinate, t);

        (double Parameter, BSplineCurve Curve) Carry(int corner, Point3d destination)
        {
            token.ThrowIfCancellationRequested();
            var t = ends[corner];
            var neighbor = alongU ? support.CreateIsoCurveAtU(t) : support.CreateIsoCurveAtV(t);
            var from = At(at, t);
            var opposite = At(increasing ? across.Min : across.Max, t);
            if (!from.OffsetFrom(opposite).TryNormalizeDirection(out var direction) ||
                from.Along(direction, distance).OffsetFrom(destination).Length > Tolerance ||
                !support.TryDropPoint(destination, out var foot, domain, SurfacePointDropMode.OnSurface, Tolerance))
                throw new NotSupportedException("The moved corner must continue its neighbor along a straight geodesic.");
            var parameter = alongU ? foot.Parameters.Y : foot.Parameters.X;
            if (!(increasing ? parameter > at : parameter < at) || At(parameter, t).OffsetFrom(destination).Length > Tolerance)
                throw new NotSupportedException("The moved corner runs outside the available support.");
            var run = increasing ? new ParameterInterval(across.Min, parameter) : new ParameterInterval(parameter, across.Max);
            var carried = neighbor.Extract(run);
            if (!carried.TryReadOffsetLine(Tolerance, out _))
                throw new NotSupportedException("The adjacent trim requires a curved geodesic continuation.");
            return (parameter, carried);
        }

        // curved.rs::trimmed and trim_extend.rs::build_into. A single support span
        // at the midpoint station can miss the requested distance at either end.
        // Retain the geodesic spline itself, then recover and certify its pcurve
        // together with the carried neighbors as a single closed outer loop.
        BrepSheetExtension AssembleVariableTrim()
        {
            token.ThrowIfCancellationRequested();
            var opposite = (index + 2) % 4;
            var fixedSide = increasing ? across.Min : across.Max;
            var unchanged = alongU ? support.CreateIsoCurveAtV(fixedSide, along) : support.CreateIsoCurveAtU(fixedSide, along);
            var border = new BSplineCurve[4];
            border[index] = moved;
            border[opposite] = unchanged;
            border[alongU ? 3 : 0] = near.Curve;
            border[alongU ? 1 : 2] = far.Curve;
            // Walk in positive UV order. At the top and left the natural
            // isocurve runs opposite to its traversal on the outer loop.
            Brep trimmed;
            try
            {
                trimmed = BrepPrimitives.CreateTrimmedSurfaceSheet(support,
                    [[border[0], border[1], border[2].Reverse(), border[3].Reverse()]], Tolerance, token);
            }
            catch (Exception refusal) when (refusal is ArithmeticException or ArgumentException)
            {
                throw new NotSupportedException("The offset could not be assembled as one closed trim on the support.", refusal);
            }

            if (trimmed.Faces.Length != 1 || trimmed.Edges.Length != 4 || trimmed.Loops.Length != 1)
                throw new NotSupportedException("The carried outline must bound one regular face without a periodic seam.");
            var boundary = trimmed.GetLoop(new(0));
            var lifted = (BrepEdge[])trimmed._edges.Clone();
            for (var i = 0; i < border.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var use = boundary.GetTrim(i);
                if (use.Edge is not { } edge || original[i] is not { } old)
                    throw new NotSupportedException("A carried corner split or collapsed.");
                var installed = lifted[edge.Index];
                if (!installed.Curve.TryBoundLiftGap(use.ParameterCurve, support, out var witness,
                        installed.Interval, resolution: .01 * Tolerance, sufficientBound: Tolerance,
                        cancellationToken: token) || witness > Tolerance)
                    throw new NotSupportedException("The carried parameter curve could not be enclosed within tolerance.");
                lifted[edge.Index] = installed with
                {
                    MassAttribute = GetEdge(old).MassAttribute,
                    Tolerance = Math.Max(installed.Tolerance, witness),
                };
            }

            var placed = trimmed.GetFace(new(0)).WithLoops([new(0)], face.FirstSideIsReversed)
                .WithMassAttribute(face.MassAttribute).WithTolerance(face.Tolerance);
            var grown = new Brep(trimmed._vertices, lifted, trimmed._loops, [placed],
                [new(new(0), [new(new(0), face.FirstSideIsReversed), new(new(0), !face.FirstSideIsReversed)])],
                trimmed._regions, Tolerance);
            if (grown.CheckTopology(token).Length != 0)
                throw new NotSupportedException("The carried trim could not retain the sheet orientation.");
            return new(CertifiedSurfaceExtensionStatus.Extended, grown) { UnprovedMovedPieces = open };
        }
    }

    // curved.rs::offset_by_pieces. A fit does not certify its distance between stations.
    private (BSplineCurve Curve, int Open) MakeMovedSheetEdge(BSplineSurface support, BSplineCurve guide, double distance,
        CurveOffsetSide side, CancellationToken token)
    {
        var lo = guide.DomainStart;
        var hi = guide.DomainEnd;
        var cuts = new List<double> { lo };
        foreach (var knot in guide.Knots)
        {
            if (!(cuts[^1] < knot && knot < hi))
                continue;
            var speed = guide.EvaluateJet(knot).FirstDerivative.Length;
            if ((knot - lo) * speed > Tolerance && (hi - knot) * speed > Tolerance)
                cuts.Add(knot);
        }
        cuts.Add(hi);
        var parts = new BSplineJoinSegment[cuts.Count - 1];
        var open = 0;
        var tolerance = .1 * Tolerance;
        for (var i = 0; i < parts.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var range = new ParameterInterval(cuts[i], cuts[i + 1]);
            var segment = guide.Extract(range);
            var fit = SurfaceGeodesicOffset.Create(support, support.ActiveSurfaceBounds, segment, range,
                distance, side, tolerance, token);
            var between = SurfaceGeodesicOffset.GetExtensionQuarterError(support, support.ActiveSurfaceBounds, segment,
                range, distance, side, tolerance, fit, token);
            if (!(Math.Max(fit.MaximumMidpointError, between) <= tolerance))
                throw new NotSupportedException("The moved edge did not converge to a tenth of the body tolerance.");
            var proof = CurveGapQueries.ReadMovedEdgeWitness(fit.Curve, support, Tolerance, token);
            if (proof == MovedSheetEdgeWitness.PastTolerance)
                throw new NotSupportedException("A moved edge proved farther than the body's tolerance from the surface.");
            if (proof == MovedSheetEdgeWitness.Unproved)
                open++;
            parts[i] = new(fit.Curve);
        }
        for (var i = 1; i < parts.Length; i++)
        {
            var left = parts[i - 1].Curve;
            var right = parts[i].Curve;
            if (!(left.Evaluate(left.DomainEnd).OffsetFrom(right.Evaluate(right.DomainStart)).Length <= Tolerance))
                throw new NotSupportedException("The offset pieces at a guide corner do not meet.");
        }
        return (parts.Length == 1 ? parts[0].Curve : BSplineCurve.Join(parts) ??
            throw new NotSupportedException("The offset pieces could not be joined."), open);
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
