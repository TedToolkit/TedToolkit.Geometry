// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the one-crossing placement and constant transversal operator in solidcore/src/nurbs/network.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static GordonNetworkSurface CreateSingleTransversalNetwork(ReadOnlySpan<BoundaryNetworkCurve> sectionSources,
        ReadOnlySpan<BoundaryNetworkCurve> crossSource, bool sectionsAlongU, double crossingTolerance, double fitTolerance,
        CancellationToken cancellationToken)
    {
        var sectionsName = sectionsAlongU ? "curvesAlongU" : "curvesAlongV";
        var acrossName = sectionsAlongU ? "curvesAlongV" : "curvesAlongU";
        var sections = ReadBoundaryNetworkFamily(sectionSources, crossingTolerance, sectionsName, out var sectionsGap);
        var cross = ReadBoundaryNetworkFamily(crossSource, crossingTolerance, acrossName, out var crossGap, allowSingle: true)[0];
        var collapsed = ReadBoundaryNetworkApex(sectionSources, sectionsAlongU);
        if (collapsed >= 0)
            throw BoundaryLoftRefusal(GordonNetworkFailure.CollapsedSidePlacement, sectionsAlongU, collapsed);
        if (crossSource[0].IsCollapsedPoint)
            throw BoundaryLoftRefusal(GordonNetworkFailure.CollapsedSidePlacement, !sectionsAlongU, 0);

        var hits = new BoundaryNetworkCrossing[sections.Length];
        for (var i = 0; i < hits.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            hits[i] = sectionsAlongU ? ReadBoundaryNetworkCrossing(sections[i], cross, crossingTolerance, i, 0, out _) :
                ReadBoundaryNetworkCrossing(cross, sections[i], crossingTolerance, 0, i, out _);
        }
        var order = Enumerable.Range(0, sections.Length).OrderBy(i => sectionsAlongU ? hits[i].V : hits[i].U).ToArray();
        var crossingParameters = new double[sections.Length];
        var sectionPositions = new double[sections.Length];
        var targets = new Point3d[sections.Length];
        var ordered = new BSplineCurve[sections.Length];
        for (var i = 0; i < order.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var hit = hits[order[i]];
            var section = sections[order[i]];
            var parameter = sectionsAlongU ? hit.U : hit.V;
            if (i > 0 && ReversesBoundarySection(ordered[i - 1], section))
            {
                section = section.Reverse();
                parameter = 1 - parameter;
            }
            ordered[i] = section;
            sectionPositions[i] = parameter;
            crossingParameters[i] = sectionsAlongU ? hit.V : hit.U;
            targets[i] = hit.Target;
        }
        var sectionSite = ReadSingleTransversalSite(ordered, sectionPositions, sectionsAlongU, cancellationToken);
        var sitesAcross = ReadSingleTransversalSections(cross, crossingParameters, cancellationToken);
        var conditions = HasBoundaryFaceCondition(sectionSources) ? ReadCrossedBoundaryConditions(sectionSources, order, [0], sectionsAlongU) : null;
        var movement = 0d;
        for (var i = 0; i < ordered.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            ordered[i] = PlaceSingleTransversalSection(ordered[i], sectionPositions[i], sectionSite, targets[i], crossingTolerance,
                sectionsAlongU, order[i], ref movement);
        }
        var placedCross = PlaceBoundaryCurve(cross, crossingParameters, sitesAcross, targets, crossingTolerance,
            sectionsAlongU ? null : 0, sectionsAlongU ? 0 : null, ref movement);
        if (conditions?.UnitStrengthTransversals is { } baseline)
        {
            baseline[0] = placedCross;
            placedCross = PlaceBoundaryCurveWithSpeed(cross, crossingParameters, sitesAcross, targets,
                conditions.Start?.Strength ?? 1, conditions.End?.Strength ?? 1, ref movement, cancellationToken);
        }
        var move = AddBoundaryGap(Math.Max(sectionsGap, crossGap), movement, fitTolerance);
        var remaining = move == 0 ? fitTolerance : Math.BitDecrement(fitTolerance - move);
        if (!(remaining > 0))
            throw new GordonNetworkException(GordonNetworkFailure.InsufficientTolerance, deviationBound: move);
        var axis = sectionsAlongU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var loft = CreateLoft(ordered, new(Axis: axis), sitesAcross).Surface;
        var surface = FitConstantTransversalCorrection(loft, placedCross, sectionSite, sectionsAlongU);
        BSplineCurve[] transversals = [placedCross];
        var u = sectionsAlongU ? ordered : transversals;
        var v = sectionsAlongU ? transversals : ordered;
        var sites = sectionsAlongU ? PlacedBoundarySites([sectionSite], sitesAcross) : PlacedBoundarySites(sitesAcross, [sectionSite]);
        if (conditions is not null)
            surface = FitCrossedBoundaryConditions(surface, u, v, sites, sectionsAlongU ? new(conditions, null) : new(null, conditions),
                remaining, cancellationToken);
        var origin = ordered[0].ControlPoints[0];
        var deviation = BoundNetworkIsocurves(surface, LocalNetworkCurves(u, origin), LocalNetworkCurves(v, origin), sites,
            origin, cancellationToken);
        return new(surface, AddBoundaryGap(deviation, move, fitTolerance), [.. sites.U], [.. sites.V], true);
    }

    private static double ReadSingleTransversalSite(BSplineCurve[] sections, double[] parameters, bool sectionsAlongU,
        CancellationToken cancellationToken)
    {
        var stations = new double[sections.Length];
        for (var i = 0; i < stations.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            stations[i] = ReadArcFraction(sections[i], parameters[i], sections[i].GetArcLength());
        }
        var atStart = Array.Exists(stations, site => site <= MinimumNetworkParameterGap);
        var atEnd = Array.Exists(stations, site => site >= 1 - MinimumNetworkParameterGap);
        var interior = Array.Exists(stations, site => site > MinimumNetworkParameterGap && site < 1 - MinimumNetworkParameterGap);
        if (interior && (atStart || atEnd))
            throw BoundaryLoftRefusal(GordonNetworkFailure.CrossingEndAndInterior, !sectionsAlongU, 0);
        if (atStart && atEnd)
            throw BoundaryLoftRefusal(GordonNetworkFailure.CrossingOppositeEnds, !sectionsAlongU, 0);
        return atStart ? 0 : atEnd ? 1 : stations.Average();
    }

    private static double[] ReadSingleTransversalSections(BSplineCurve cross, double[] parameters, CancellationToken cancellationToken)
    {
        RequireNetworkOrder(parameters);
        var length = cross.GetArcLength();
        var sites = new double[parameters.Length];
        var first = ReadArcFraction(cross, parameters[0], length);
        var last = ReadArcFraction(cross, parameters[^1], length);
        for (var i = 1; i < parameters.Length - 1; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            sites[i] = (ReadArcFraction(cross, parameters[i], length) - first) / (last - first);
        }
        sites[^1] = 1;
        RequireNetworkOrder(sites);
        return sites;
    }

    private static double ReadArcFraction(BSplineCurve curve, double parameter, double fullLength) =>
        parameter == 0 ? 0 : parameter == 1 ? 1 : curve.GetArcLength(new(0, parameter)) / fullLength;

    private static BSplineCurve PlaceSingleTransversalSection(BSplineCurve source, double crossingParameter, double crossingSite,
        Point3d target, double tolerance, bool alongU, int index, ref double movement)
    {
        var first = source.Evaluate(0);
        var last = source.Evaluate(1, SplineKnotSide.Left);
        var shift = target.OffsetFrom(source.Evaluate(crossingParameter));
        double[] own = crossingSite is 0 or 1 ? [0, 1] : [0, crossingParameter, 1];
        double[] sites = crossingSite is 0 or 1 ? [0, 1] : [0, crossingSite, 1];
        Point3d[] targets = crossingSite switch
        {
            0 => [target, last.Along(shift, 1)],
            1 => [first.Along(shift, 1), target],
            _ => [first.Along(shift, 1), target, last.Along(shift, 1)],
        };
        return PlaceBoundaryCurve(source, own, sites, targets, tolerance, alongU ? index : null, alongU ? null : index, ref movement);
    }

    private static BSplineSurface FitConstantTransversalCorrection(BSplineSurface loft, BSplineCurve transversal, double site, bool sectionsAlongU)
    {
        var iso = sectionsAlongU ? loft.CreateIsoCurveAtU(site) : loft.CreateIsoCurveAtV(site);
        var patch = ExtrudeNetworkField(ReadNetworkDifference(transversal, iso), sectionsAlongU);
        var zero = new BSplineSurface(1, 1, [default, default, default, default], [0, 0, 1, 1], [0, 0, 1, 1]);
        return CombinePolynomialSurfaceBlends(loft, patch, zero, knotTolerance: 0);
    }

    private static BSplineCurve ReadNetworkDifference(BSplineCurve first, BSplineCurve second)
    {
        var compatible = BSplineCurve.MakeCompatible([first, second], knotTolerance: 0);
        var target = compatible[0];
        var controls = new Point3d[target.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = target.ControlPoints[i].OffsetFrom(compatible[1].ControlPoints[i]).AsPoint();
        return BSplineCurve.FromControlNet(target.Degree, controls, target.Knots);
    }

    private static BSplineSurface ExtrudeNetworkField(BSplineCurve curve, bool constantAlongU)
    {
        var count = curve.ControlPoints.Length;
        var controls = new Point3d[2 * count];
        curve.ControlPoints.CopyTo(controls);
        curve.ControlPoints.CopyTo(controls.AsSpan(count));
        var patch = new BSplineSurface(1, curve.Degree, controls, [0, 0, 1, 1], curve.Knots);
        return constantAlongU ? patch : patch.SwapUV();
    }
}
