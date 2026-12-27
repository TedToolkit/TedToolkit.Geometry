// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two-family source ordering in solidcore/src/nurbs/network.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int MaximumBoundaryNetworkCurves = 32;
    private const double MinimumNetworkParameterGap = 1e-9;

    /// <summary>Fits a boundary surface through one or two families of open curves.</summary>
    /// <param name="curvesAlongU">Two to 32 curves along U, one transversal or conditioned edge, or empty to loft the V family.</param>
    /// <param name="curvesAlongV">Two to 32 curves along V, one transversal or conditioned edge, or empty to loft the U family.</param>
    /// <param name="crossingTolerance">The positive finite model distance allowed at an isolated crossing.</param>
    /// <param name="fitTolerance">The positive finite model distance allowed from a source curve to the surface.</param>
    /// <param name="cancellationToken">Cancels crossing discovery, surface fitting, or certification.</param>
    /// <returns>The surface, ordered crossing parameters, and certified distance from the prepared curve sources.</returns>
    /// <remarks>The first V curve supplies the order of the U family. The first ordered U curve supplies the order of the V family.
    /// Individual curves can be supplied in either traversal direction. The outer member of each family must meet the other family
    /// at its ends. A single family retains its supplied section order and supports an outer collapsed side and outer tangent
    /// and curvature conditions. A two-family network can contain one collapsed outer section and can take tangent face
    /// conditions on both families. Face curvature conditions require a single conditioned direction. Conditions are fitted
    /// and checked at sampled boundary stations. A lone unconditioned transversal can meet all sections at the same end
    /// or meet every section at an interior location. A lone face-conditioned edge is also supported when all its guides
    /// start on it.
    /// Two-family near crossings are moved to the midpoint of the paired witnesses. The fit includes the displacement
    /// from crossing adjustments and from unifying endpoints of a directed chain.</remarks>
    /// <exception cref="ArgumentException">A family has the wrong size or contains a null or closed curve.</exception>
    /// <exception cref="ArgumentOutOfRangeException">Either tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A curve has unequal rational weights, or the transverse speed map exceeds
    /// the supported polynomial degree.</exception>
    /// <exception cref="GordonNetworkException">A spline fit failed, or the crossings are missing, ambiguous, out of order or outside tolerance.</exception>
    /// <exception cref="ArithmeticException">The surface or its certificate cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static GordonNetworkSurface CreateBoundaryNetworkSurface(ReadOnlySpan<BoundaryNetworkCurve> curvesAlongU,
        ReadOnlySpan<BoundaryNetworkCurve> curvesAlongV, double crossingTolerance, double fitTolerance,
        CancellationToken cancellationToken = default)
    {
        try
        {
            return BuildBoundaryNetwork(curvesAlongU, curvesAlongV, crossingTolerance, fitTolerance, cancellationToken);
        }
        catch (SplineSolveException failure)
        {
            throw new GordonNetworkException(GordonNetworkFailure.FitFailed, fit: failure);
        }
    }

    private static GordonNetworkSurface BuildBoundaryNetwork(ReadOnlySpan<BoundaryNetworkCurve> curvesAlongU,
        ReadOnlySpan<BoundaryNetworkCurve> curvesAlongV, double crossingTolerance, double fitTolerance,
        CancellationToken cancellationToken)
    {
        if (!(crossingTolerance > 0 && double.IsFinite(crossingTolerance)))
            throw new ArgumentOutOfRangeException(nameof(crossingTolerance));
        if (!(fitTolerance > 0 && double.IsFinite(fitTolerance)))
            throw new ArgumentOutOfRangeException(nameof(fitTolerance));
        CheckBoundaryTracks(curvesAlongU, curvesAlongV, crossingTolerance, cancellationToken);
        if (curvesAlongU.IsEmpty || curvesAlongV.IsEmpty)
            return curvesAlongV.IsEmpty
                ? CreateBoundaryLoft(curvesAlongU, alongU: true, crossingTolerance, fitTolerance, cancellationToken)
                : CreateBoundaryLoft(curvesAlongV, alongU: false, crossingTolerance, fitTolerance, cancellationToken);
        if (curvesAlongU.Length == 1 && curvesAlongU[0]?.EndCondition is not null)
            return CreateSingleConditionedBoundaryNetwork(curvesAlongU, curvesAlongV, edgeAlongU: true, crossingTolerance, fitTolerance,
                cancellationToken);
        if (curvesAlongV.Length == 1 && curvesAlongV[0]?.EndCondition is not null)
            return CreateSingleConditionedBoundaryNetwork(curvesAlongV, curvesAlongU, edgeAlongU: false, crossingTolerance, fitTolerance,
                cancellationToken);
        if (curvesAlongV.Length == 1 && curvesAlongU.Length >= 2)
            return CreateSingleTransversalNetwork(curvesAlongU, curvesAlongV, sectionsAlongU: true, crossingTolerance, fitTolerance,
                cancellationToken);
        if (curvesAlongU.Length == 1 && curvesAlongV.Length >= 2)
            return CreateSingleTransversalNetwork(curvesAlongV, curvesAlongU, sectionsAlongU: false, crossingTolerance, fitTolerance,
                cancellationToken);
        var u = ReadBoundaryNetworkFamily(curvesAlongU, crossingTolerance, nameof(curvesAlongU), out var gapU);
        var v = ReadBoundaryNetworkFamily(curvesAlongV, crossingTolerance, nameof(curvesAlongV), out var gapV);
        var apexU = ReadBoundaryNetworkApex(curvesAlongU, alongU: true);
        var apexV = ReadBoundaryNetworkApex(curvesAlongV, alongU: false);
        if (apexU >= 0 && apexV >= 0)
            throw new GordonNetworkException(GordonNetworkFailure.CollapsedSidePlacement, apexU, apexV);
        var gap = Math.Max(gapU, gapV);
        var remaining = gap == 0 ? fitTolerance : Math.BitDecrement(fitTolerance - gap);
        if (!(remaining > 0))
            throw new GordonNetworkException(GordonNetworkFailure.InsufficientTolerance, deviationBound: gap);

        var layout = OrderBoundaryNetwork(u, v, curvesAlongU, curvesAlongV, apexU, apexV, crossingTolerance, cancellationToken);
        gap = AddBoundaryGap(gap, layout.CrossingMove, fitTolerance);
        remaining = gap == 0 ? fitTolerance : Math.BitDecrement(fitTolerance - gap);
        if (!(remaining > 0))
            throw new GordonNetworkException(GordonNetworkFailure.InsufficientTolerance, deviationBound: gap);
        var surface = CreateCertifiedGordonSurfaceCore(layout.U, layout.V, crossingTolerance, remaining, cancellationToken,
            layout.AssignedSites, layout.Conditions, layout.OrderU, layout.OrderV);
        return surface with
        {
            DeviationBound = AddBoundaryGap(surface.DeviationBound, gap, fitTolerance),
            WasRefitted = surface.WasRefitted || layout.CrossingMove > 0,
        };
    }

    private static double AddBoundaryGap(double deviation, double gap, double tolerance)
    {
        var bound = gap == 0 ? deviation : ((RoundedInterval)deviation + gap).High;
        if (bound > tolerance)
            throw new GordonNetworkException(GordonNetworkFailure.InsufficientTolerance, deviationBound: bound);
        return bound;
    }

    private static BSplineCurve[] ReadBoundaryNetworkFamily(ReadOnlySpan<BoundaryNetworkCurve> source, double tolerance,
        string name, out double gap, bool allowSingle = false)
    {
        if (source.Length < (allowSingle ? 1 : 2) || source.Length > MaximumBoundaryNetworkCurves)
            throw new ArgumentException(allowSingle ? "A boundary network family requires one to 32 curves." :
                "A boundary network family requires two to 32 curves.", name);
        gap = 0;
        var curves = new BSplineCurve[source.Length];
        for (var i = 0; i < source.Length; i++)
        {
            var item = source[i] ?? throw new ArgumentException("Every boundary network source must be non-null.", name);
            var curve = item.Spline;
            if (!item.IsCollapsedPoint &&
                curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left).OffsetFrom(curve.Evaluate(curve.DomainStart)).Length <= tolerance)
                throw new ArgumentException("Each boundary network curve must be open.", name);
            if (!curve.Weights.IsEmpty && curve.Weights.IndexOfAnyExcept(curve.Weights[0]) >= 0)
                throw new NotSupportedException("This boundary network requires polynomial curves.");
            curves[i] = curve.Weights.IsEmpty ? curve : BSplineCurve.FromControlNet(curve.Degree, curve.ControlPoints, curve.Knots);
            gap = Math.Max(gap, item.GapBound);
        }
        return curves;
    }

    private static BoundaryNetworkLayout OrderBoundaryNetwork(BSplineCurve[] u, BSplineCurve[] v,
        ReadOnlySpan<BoundaryNetworkCurve> sourceU, ReadOnlySpan<BoundaryNetworkCurve> sourceV, int apexU, int apexV,
        double tolerance, CancellationToken cancellationToken)
    {
        var sites = new BoundaryNetworkCrossing[u.Length, v.Length];
        var facesAlongU = HasBoundaryFaceCondition(sourceU);
        var facesAlongV = HasBoundaryFaceCondition(sourceV);
        if (facesAlongU && facesAlongV)
        {
            var curvatureU = ReadBoundaryCurvatureIndex(sourceU);
            var curvatureV = ReadBoundaryCurvatureIndex(sourceV);
            if (curvatureU is not null || curvatureV is not null)
                throw new GordonNetworkException(GordonNetworkFailure.CrossedCurvature, curvatureU, curvatureV);
        }
        var requireKnownSites = apexU >= 0 || apexV >= 0 || facesAlongU || facesAlongV;
        var place = requireKnownSites;
        for (var i = 0; i < u.Length; i++)
            for (var j = 0; j < v.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (i == apexU || j == apexV)
                {
                    sites[i, j] = i == apexU ? FindBoundaryApexCrossing(u[i], v[j], tolerance, i, j, apexAlongU: true) :
                        FindBoundaryApexCrossing(v[j], u[i], tolerance, i, j, apexAlongU: false);
                    continue;
                }
                sites[i, j] = ReadBoundaryNetworkCrossing(u[i], v[j], tolerance, i, j, out var displaced);
                place |= displaced;
            }
        var anchorV = apexV == 0 ? 1 : 0;
        var orderU = Enumerable.Range(0, u.Length).OrderBy(i => sites[i, anchorV].V).ToArray();
        var anchorU = orderU[0] == apexU ? orderU[1] : orderU[0];
        var orderV = Enumerable.Range(0, v.Length).OrderBy(j => sites[anchorU, j].U).ToArray();
        var collapsedU = Array.IndexOf(orderU, apexU);
        var collapsedV = Array.IndexOf(orderV, apexV);
        if (collapsedU > 0 && collapsedU + 1 < u.Length)
            throw BoundaryLoftRefusal(GordonNetworkFailure.CollapsedSidePlacement, alongU: true, apexU);
        if (collapsedV > 0 && collapsedV + 1 < v.Length)
            throw BoundaryLoftRefusal(GordonNetworkFailure.CollapsedSidePlacement, alongU: false, apexV);
        var orderedU = new BSplineCurve[u.Length];
        var orderedV = new BSplineCurve[v.Length];
        var parametersU = new double[u.Length][];
        var parametersV = new double[v.Length][];
        for (var i = 0; i < orderU.Length; i++)
        {
            var row = parametersU[i] = new double[v.Length];
            for (var j = 0; j < orderV.Length; j++)
                row[j] = sites[orderU[i], orderV[j]].U;
            orderedU[i] = i == collapsedU ? u[orderU[i]] : OrientBoundaryCurve(u[orderU[i]], row, uIndex: orderU[i], vIndex: null);
        }
        for (var j = 0; j < orderV.Length; j++)
        {
            var column = parametersV[j] = new double[u.Length];
            for (var i = 0; i < orderU.Length; i++)
                column[i] = sites[orderU[i], orderV[j]].V;
            orderedV[j] = j == collapsedV ? v[orderV[j]] : OrientBoundaryCurve(v[orderV[j]], column, uIndex: null, vIndex: orderV[j]);
        }
        if (!place)
            return new(orderedU, orderedV, 0, null, null, orderU, orderV);
        var conditions = facesAlongU || facesAlongV ? new CrossedBoundaryConditions(
            facesAlongU ? ReadCrossedBoundaryConditions(sourceU, orderU, orderV, alongU: true) : null,
            facesAlongV ? ReadCrossedBoundaryConditions(sourceV, orderV, orderU, alongU: false) : null) : null;
        var movement = PlaceBoundaryNetwork(orderedU, orderedV, parametersU, parametersV, sites, orderU, orderV, tolerance,
            collapsedU, collapsedV, conditions, cancellationToken, out var sitesU, out var sitesV);
        return new(orderedU, orderedV, movement, requireKnownSites ? PlacedBoundarySites(sitesU, sitesV) : null, conditions, orderU, orderV);
    }

    private static BoundaryNetworkCrossing ReadBoundaryNetworkCrossing(BSplineCurve u, BSplineCurve v, double tolerance,
        int indexU, int indexV, out bool displaced)
    {
        if (ReferenceEquals(u, v))
            throw new GordonNetworkException(GordonNetworkFailure.CrossingCount, indexU, indexV, 0);
        var crossings = u.IntersectCurve(v, tolerance);
        if (crossings.Points.Length != 1 || crossings.LinearOverlaps.Length != 0 || crossings.CurvedOverlaps.Length != 0)
            throw new GordonNetworkException(GordonNetworkFailure.CrossingCount, indexU, indexV, crossings.Points.Length);
        var point = crossings.Points[0];
        var scale = Math.Max(point.FirstPoint.MaximumMagnitude, point.SecondPoint.MaximumMagnitude);
        var rounding = 8 * CertifiedGeometry.Gamma(4) * scale;
        if (point.Distance > Math.Max(tolerance, rounding))
            throw new GordonNetworkException(GordonNetworkFailure.CrossingGap, indexU, indexV, deviationBound: point.Distance);
        displaced = point.Distance > rounding;
        return new(point.FirstParameter, point.SecondParameter, point.FirstPoint.Midpoint(point.SecondPoint));
    }

    private static BSplineCurve OrientBoundaryCurve(BSplineCurve curve, Span<double> parameters, int? uIndex, int? vIndex)
    {
        var forward = parameters[^1] > parameters[0];
        for (var i = 1; i < parameters.Length; i++)
        {
            var gap = forward ? parameters[i] - parameters[i - 1] : parameters[i - 1] - parameters[i];
            if (!(gap > MinimumNetworkParameterGap))
                throw new GordonNetworkException(GordonNetworkFailure.CrossingOrder, uIndex, vIndex);
        }
        if (forward)
            return curve;
        for (var i = 0; i < parameters.Length; i++)
            parameters[i] = 1 - parameters[i];
        return curve.Reverse();
    }

    private readonly record struct BoundaryNetworkCrossing(double U, double V, Point3d Target);

    private readonly record struct BoundaryNetworkLayout(BSplineCurve[] U, BSplineCurve[] V, double CrossingMove,
        CertifiedNetworkSites? AssignedSites, CrossedBoundaryConditions? Conditions, int[] OrderU, int[] OrderV);
}
