// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cylindrical rim case of blend/chain_seams.rs::analytic_seam_in_gap.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const double CylindricalSeamRelativeReach = 1e-8;

    /// <summary>Proposes a new seam for a full cylinder from its selected circular rim sections.</summary>
    /// <param name="face">The cylindrical face in this snapshot.</param>
    /// <param name="edges">The incident rim edges, in the order in which their angular windows are combined.</param>
    /// <param name="placement">The same cylindrical support with its proposed angular origin, and the gap in the original chart.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance, or null to use this body's tolerance.</param>
    /// <param name="cancellationToken">Cancels validation and angular window measurement.</param>
    /// <returns>True when all selected edges have exact circular sections and leave an angular gap.</returns>
    /// <remarks>Accepts circular carriers and Cartesian spline forms of circular arcs. The complete active interval
    /// of each selected edge is measured in both directions. The other trims of the face do not constrain
    /// the gap. This query does not edit the body.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID is outside the snapshot, or the tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The query was canceled.</exception>
    public bool TryPlanCylindricalSeamInGap(BrepFaceId face, ReadOnlySpan<BrepEdgeId> edges, out SurfaceSeamPlacement placement,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        placement = default;
        var zone = tolerance ?? Tolerance;
        if (!(zone >= 0 && double.IsFinite(zone)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        var source = RequireFaceForQuery(face);
        foreach (var edge in edges)
            RequireEdgeForQuery(edge);

        try
        {
            if (edges.IsEmpty || source.SurfaceLabel is not CylinderFaceLabel { Radius: > 0 and < double.PositiveInfinity } label ||
                source.DraftedSurface is not null || source.ScrewSweepDefinition is not null ||
                !TryReadSeamBandChart(source, out var chart, out _) || !HasMatchingAxialWeights(chart) ||
                !TryReadSectionCylinder(chart, chart.ActiveSurfaceBounds.V, label, zone, out var cylinder, out _) ||
                cylinder.Frame.XAxis.Subtract(label.Frame.XAxis).Length > CertifiedGeometry.Gamma(128) ||
                !ProvesCylindricalSeamChart(chart, cylinder, cancellationToken))
                return false;

            var loops = new List<IReadOnlyList<SurfaceBoundaryEdge>>(edges.Length);
            foreach (var id in edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var incident = false;
                foreach (var use in GetRadialEdgeUses(id))
                    incident |= use.Face == face;
                if (!incident || !TryReadCylindricalSeamRim(GetEdge(id), cylinder, zone, out var guide))
                    return false;
                loops.Add([guide, guide with { IsReversed = true }]);
            }

            var plan = SurfaceSeams.PlaceInWidestGap(cylinder, loops, zone);
            cancellationToken.ThrowIfCancellationRequested();
            if (!plan.Sweep.Gap.HasValue)
                return false;
            placement = plan;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool HasMatchingAxialWeights(BSplineSurface chart)
    {
        var weights = chart.Weights;
        for (var i = 0; i < weights.Length; i += 2)
            if (weights[i] != weights[i + 1])
                return false;
        return true;
    }

    private static bool ProvesCylindricalSeamChart(BSplineSurface chart, CylinderSurface3d cylinder, CancellationToken cancellationToken)
    {
        var domain = chart.ActiveSurfaceBounds;
        // The radial certificate centers the controls on the cylinder axis before bounding
        // every rational span. A distant origin cannot enlarge the radius admission limit.
        if (!chart.IsWithinStripSupport(domain, cylinder, 0, CylindricalSeamRelativeReach * cylinder.Radius, cancellationToken))
            return false;

        // The shared reader accepts either conic traversal. A seam proposal names its angle
        // in the authored chart, so increasing U must run forward about the authored axis.
        var row = chart.CreateIsoCurveAtV(domain.Min.Y);
        var frame = cylinder.Frame;
        var station = row.Evaluate(domain.Min.X).OffsetFrom(frame.Origin).Dot(frame.ZAxis);
        var section = frame.Translate(frame.ZAxis.Scale(station));
        return HomogeneousBSplineCurve.TryMeasureConicSweep(row, section, cylinder.Radius, cylinder.Radius, out var sweep) &&
            sweep >= Math.Tau - CertifiedGeometry.Gamma(128) * Math.Tau;
    }

    private bool TryReadCylindricalSeamRim(BrepEdge edge, CylinderSurface3d cylinder, double tolerance, out SurfaceBoundaryEdge guide)
    {
        guide = default;
        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
            !(edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length)))
            return false;
        var curve = edge.Curve;
        var range = edge.Interval;
        if (curve is not Circle3d && (range.Min < curve.DomainStart || range.Max > curve.DomainEnd))
            return false;
        var from = curve.Evaluate(range.Min, SplineKnotSide.Right);
        var to = curve.Evaluate(range.Max, SplineKnotSide.Left);
        if (!(from.OffsetFrom(GetVertex(start).Point).Length <= tolerance && to.OffsetFrom(GetVertex(end).Point).Length <= tolerance))
            return false;

        var frame = cylinder.Frame;
        var axis = frame.ZAxis;
        var circle = curve switch
        {
            Circle3d complete => complete,
            CircularArc3d arc => arc.Circle,
            _ => (Circle3d?)null,
        };
        if (circle is { } analytic)
        {
            if (!(range.Length <= Math.Tau && analytic.Radius > 0 &&
                  analytic.Center.OffsetFrom(frame.Origin).Cross(axis).Length + Math.Abs(analytic.Radius - cylinder.Radius) +
                  analytic.Frame.ZAxis.Cross(axis).Length * analytic.Radius <= tolerance))
                return false;
        }
        else
        {
            var spline = curve is BoundedUvCurve bounded ? bounded.Source : curve;
            if (spline is not BSplineCurve original || !ProvesCylindricalSeamRim(original, range, cylinder, from))
                return false;
        }
        guide = new(curve, range);
        return true;
    }

    private static bool ProvesCylindricalSeamRim(BSplineCurve source, ParameterInterval range, CylinderSurface3d cylinder, Point3d start)
    {
        var frame = cylinder.Frame;
        var axis = frame.ZAxis;
        var station = start.OffsetFrom(frame.Origin).Dot(axis);
        if (!double.IsFinite(station) || !Frame3d.TryReadOrthonormalAxes(default, frame.XAxis, frame.YAxis, out var localFrame))
            return false;

        var axial = axis.Scale(station);
        var controls = source.ControlPoints.ToArray();
        var reach = CylindricalSeamRelativeReach * cylinder.Radius;
        for (var i = 0; i < controls.Length; i++)
        {
            var world = controls[i];
            var point = world.OffsetFrom(frame.Origin).Subtract(axial).AsPoint();
            var exact = new RoundedVector3d(Center(world.X, frame.Origin.X, axis.X), Center(world.Y, frame.Origin.Y, axis.Y),
                Center(world.Z, frame.Origin.Z, axis.Z));
            if (!(point.IsFinite && (exact - new RoundedVector3d(point)).ScaledLength().High <= reach))
                return false;
            controls[i] = point;
        }

        // Clip the centered net so extracting the active arc cannot lose radial detail at a distant origin.
        var local = BSplineCurve.FromControlNet(source.Degree, controls, source.Knots, source.Weights).Extract(range);
        return ConicSectionForm.FromSpline(new Circle3d(localFrame, cylinder.Radius), local) is not null;

        RoundedInterval Center(double value, double origin, double direction) =>
            ((RoundedInterval)value).TightSubtract(origin).TightSubtract(((RoundedInterval)direction).TightMultiply(station));
    }
}
