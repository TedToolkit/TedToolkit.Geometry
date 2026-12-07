// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts coincident fragment selection and radial assembly from boolean/merge/p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static Brep? TryMergeSphericalSweepSheets(Brep primary, Brep sheets, Vector3d direction, double zone,
        CancellationToken cancellationToken)
    {
        if (primary._faces.Length != 3 || !primary.IsManifoldSolid)
            return null;
        var caps = primary._faces.Where(face => face.SurfaceLabel is SphereFaceLabel).ToArray();
        if (caps.Length != 2)
            return null;
        var wall = primary._faces.Single(face => face.SurfaceLabel is not SphereFaceLabel);
        if (ReadSweepRectangularDomain(primary, wall) is not { } wallDomain ||
            wall.Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d cylinder)
            return null;

        var first = (SphereFaceLabel)caps[0].SurfaceLabel!;
        var second = (SphereFaceLabel)caps[1].SurfaceLabel!;
        var capDistance = second.Frame.Origin.OffsetFrom(first.Frame.Origin).Dot(direction);
        var start = capDistance >= 0 ? first.Frame.Origin : second.Frame.Origin;
        var length = Math.Abs(capDistance);
        var roundoff = Math.Min(zone / 256, 1e-12 * Math.Max(length, cylinder.Radius));
        if (!(roundoff > 0 && length > roundoff) ||
            !SameCapsuleSphere(first, caps[0]) || !SameCapsuleSphere(second, caps[1]) ||
            SurfaceIntersections.ReadAxialRuling(wall.Surface, wallDomain, start, direction, roundoff) is not { } axial ||
            Math.Abs(Math.Min(axial.Start, axial.End)) > roundoff || Math.Abs(Math.Max(axial.Start, axial.End) - length) > roundoff ||
            !wall.Surface.IsClosed(axial.Axis == SurfaceParameterAxis.U ? SurfaceParameterAxis.V : SurfaceParameterAxis.U,
                wallDomain, roundoff))
            return null;

        var pieces = new List<Brep> { primary };
        var rimStations = new List<double>();
        foreach (var face in sheets._faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadSweepRectangularDomain(sheets, face) is not { } domain || !face.Surface.LiesOnAnalyticSupport(cylinder) ||
                SurfaceIntersections.ReadAxialRuling(face.Surface, domain, start, direction, roundoff) is not { } run)
                return null;

            var low = SnapStation(Math.Min(run.Start, run.End));
            var high = SnapStation(Math.Max(run.Start, run.End));
            if (low >= 0 && high <= length)
                continue;
            // The cylindrical wall and either spherical cap meet only on their common rim.
            // An overlap crossing the terminal outline still uses the general face-use classification.
            if (high < 0 || low > length || low < length && high > length)
                return null;
            var retained = domain;
            if (low < 0 && high > 0)
            {
                var range = run.Axis == SurfaceParameterAxis.U ? domain.U : domain.V;
                var cut = range.Evaluate(-run.Start / (run.End - run.Start));
                if (!range.Contains(cut) || cut == range.Min || cut == range.Max)
                    return null;
                var startHalf = run.Start < run.End;
                var kept = startHalf ? new ParameterInterval(range.Min, cut) : new(cut, range.Max);
                retained = run.Axis == SurfaceParameterAxis.U
                    ? new(kept.Min, domain.Min.Y, kept.Max, domain.Max.Y)
                    : new(domain.Min.X, kept.Min, domain.Max.X, kept.Max);
            }
            pieces.Add(BrepPrimitives.CreateSurfaceSheetCore(face.Surface, retained, face.SurfaceLabel, zone,
                face.FirstSideIsReversed, face.MassAttribute, out _));
            rimStations.Add(low == length ? length : 0);
        }
        if (pieces.Count == 1)
            return primary;

        var sewn = BrepStitcher.SewSweepOutline(pieces.ToArray(), zone);
        return sewn.FitSweptRimTrims(primary._faces.Length, start, direction, rimStations, zone, cancellationToken)
            ?.MatchSewnTrimIntervals(0, cancellationToken);

        bool SameCapsuleSphere(SphereFaceLabel label, BrepFace face)
        {
            var axis = cylinder.Frame.ZAxis;
            var offset = label.Frame.Origin.OffsetFrom(cylinder.Frame.Origin);
            return Math.Abs(label.Radius - cylinder.Radius) <= roundoff && offset.Cross(axis).Length <= roundoff &&
                face.Surface.LiesOnAnalyticSupport(new SphereSurface3d(label.Frame, label.Radius));
        }

        double SnapStation(double station) => Math.Abs(station) <= roundoff ? 0 :
            Math.Abs(station - length) <= roundoff ? length : station;

    }

    private Brep? FitSweptRimTrims(int firstSheet, Point3d origin, Vector3d axis, List<double> stations, double zone,
        CancellationToken cancellationToken)
    {
        var rims = new HashSet<BrepEdgeId>();
        for (var i = firstSheet; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var station = stations[i - firstSheet];
            var joined = false;
            foreach (var id in GetFaceEdgeIds(new(i)))
            {
                var edge = GetEdge(id);
                if (!AtRim(edge.Curve.Evaluate(edge.Interval.Min), station) ||
                    !AtRim(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left), station))
                    continue;
                if (!SharesPrimaryRim(id, firstSheet))
                    return null;
                rims.Add(id);
                joined = true;
            }
            if (!joined)
                return null;
        }

        BrepLoop[]? loops = null;
        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var loopId in face.Loops)
            {
                var loop = GetLoop(loopId);
                BrepTrim[]? trims = null;
                for (var j = 0; j < loop.TrimCount; j++)
                {
                    var trim = loop.GetTrim(j);
                    if (trim.Edge is not { } id || !rims.Contains(id))
                        continue;
                    var edge = GetEdge(id);
                    var curve = trim.ParameterCurve;
                    var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                    if (BrepCurveGeometry.ReadExactAffineSpline(curve, range) is not null)
                        continue;
                    if (FitSewnTrim(edge, curve, range, face.Surface, zone, cancellationToken) is not { } fitted)
                        return null;
                    trims ??= Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                    trims[j] = trim with { ParameterCurve = fitted };
                }
                if (trims is not null)
                    (loops ??= (BrepLoop[])_loops.Clone())[loopId.Index] = new(trims, loop.Vertex);
            }
        }
        return loops is null ? this : new(_vertices, _edges, loops, _faces, _shells, _regions, _authoredRadialUses,
            tolerance: Tolerance);

        bool AtRim(Point3d point, double station) => Math.Abs(point.OffsetFrom(origin).Dot(axis) - station) <= zone;

        bool SharesPrimaryRim(BrepEdgeId edge, int threshold)
        {
            foreach (var use in GetRadialEdgeUses(edge))
                if (use.Face.Index < threshold)
                    return true;
            return false;
        }
    }

    private static BSplineCurve? FitSewnTrim(BrepEdge edge, ICurve3d trim, ParameterInterval range, BSplineSurface support,
        double zone, CancellationToken cancellationToken)
    {
        if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spatial)
            return null;
        var window = support.ActiveSurfaceBounds;
        var uvTolerance = Math.Min(1e-8, zone / (128 * support.GetControlNetBounds().MaximumLength)) * window.MaximumLength;
        var sites = new SortedSet<double> { range.Min, range.Max };
        foreach (var knot in spatial.Knots)
            if (knot > edge.Interval.Min && knot < edge.Interval.Max)
                sites.Add(range.Evaluate((knot - edge.Interval.Min) / edge.Interval.Length));
        var fit = trim.ApproximateAsSpline(uvTolerance, [.. sites], new(MatchParameterization: true, RecognizeCircularArcs: false));
        if (fit.Curve is not BSplineCurve approximation || fit.MaximumSampledDeviation > uvTolerance)
            return null;

        // Keep the fitted chart inside the modeled rectangle and certify the full spatial lift.
        var controls = approximation.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
        {
            var uv = window.Clamp(new(controls[i].X, controls[i].Y));
            controls[i] = new(uv.X, uv.Y, 0);
        }
        var result = new BSplineCurve(approximation.Degree, controls, approximation.Knots, approximation.Weights)
            .Reparameterize(edge.Interval);
        return spatial.TryBoundLiftGap(result, support, out var gap, edge.Interval, resolution: zone / 8, sufficientBound: zone,
            cancellationToken: cancellationToken) && gap <= zone ? result : null;
    }
}
