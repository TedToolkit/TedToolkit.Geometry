// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the winding boundary pairs in query/face/p4.rs and heal/face_props.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct PeriodicLoopBoundary(int Index, SurfaceParameterAxis Axis, ParameterInterval Across,
        BrepLoopOrientation Orientation, double? SeamStation, bool IsPole = false);

    private static PeriodicLoopBoundary? ReadPeriodicLoopBoundary(BrepFace face, BrepLoop loop, int index,
        double resolution, CancellationToken cancellationToken)
    {
        if (face.Plane is not null || loop.TrimCount == 0)
            return null;
        var (closedU, closedV) = SplineClosure.GetClosedAxes(face.Surface);
        var domain = face.Surface.ActiveSurfaceBounds;
        var u = closedU ? ReadPeriodicLoopAlong(loop, index, SurfaceParameterAxis.U, domain, resolution, cancellationToken) : null;
        var v = closedV ? ReadPeriodicLoopAlong(loop, index, SurfaceParameterAxis.V, domain, resolution, cancellationToken) : null;
        return u.HasValue && v.HasValue ? null : u ?? v;
    }

    private static PeriodicLoopBoundary? ReadPeriodicLoopAlong(BrepLoop loop, int index, SurfaceParameterAxis axis,
        Bounds2d domain, double resolution, CancellationToken cancellationToken)
    {
        var alongU = axis == SurfaceParameterAxis.U;
        var alongDomain = alongU ? domain.U : domain.V;
        var period = alongDomain.Length;
        var allowance = 8 * resolution;
        if (!(period > allowance && double.IsFinite(period)))
            return null;

        var progress = new CompensatedSum();
        var initialDirection = 0;
        var monotone = true;
        var seamCrossings = 0;
        var acrossMin = double.PositiveInfinity;
        var acrossMax = double.NegativeInfinity;
        var inNaturalChart = true;
        double? seamStation = null;
        Point3d first = default;
        Point3d previous = default;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            var curve = trim.ParameterCurve;
            var start = ReadLoopUvEndpoint(curve, trim.IsReversed);
            var end = ReadLoopUvEndpoint(curve, !trim.IsReversed);
            var step = Along(end) - Along(start);
            if (!(Math.Abs(step) <= period + allowance))
                return null;
            var sign = Math.Abs(step) > allowance ? Math.Sign(step) : 0;
            if (i == 0)
            {
                first = start;
                initialDirection = sign;
            }
            else if (!Meet(previous, start))
                return null;
            monotone &= sign != 0 && sign == initialDirection;

            var spline = BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), resolution);
            var last = Along(start);
            var controls = spline.ControlPoints;
            for (var j = 0; j < controls.Length; j++)
            {
                var control = controls[trim.IsReversed ? controls.Length - j - 1 : j];
                var along = Along(control);
                monotone &= (along - last) * sign >= -allowance && (Along(end) - along) * sign >= -allowance;
                inNaturalChart &= alongDomain.Contains(along, allowance);
                last = along;
                acrossMin = Math.Min(acrossMin, Across(control));
                acrossMax = Math.Max(acrossMax, Across(control));
            }
            if (inNaturalChart && (!ReadSeam(start) || !ReadSeam(end) || !LeavesSeams(spline)))
                inNaturalChart = false;
            previous = end;
            progress.Add(step);
        }
        if (!Meet(previous, first) || !(Math.Abs(Math.Abs(progress.Value) - period) <= allowance))
            return null;
        var seamOrdered = inNaturalChart && seamCrossings == 1 && seamStation.HasValue;
        if (!seamOrdered && !monotone)
            return null;
        var orientation = (progress.Value > 0) == alongU ? BrepLoopOrientation.Counterclockwise : BrepLoopOrientation.Clockwise;
        return new(index, axis, new(acrossMin, acrossMax), orientation, seamOrdered ? seamStation : null);

        double Along(Point3d point) => alongU ? point.X : point.Y;
        double Across(Point3d point) => alongU ? point.Y : point.X;
        bool Meet(Point3d from, Point3d to)
        {
            var shift = Along(to) - Along(from);
            var turns = Math.Round(shift / period);
            if (turns != 0)
                seamCrossings++;
            return Math.Abs(shift - turns * period) <= allowance &&
                Math.Abs(Across(to) - Across(from)) <= allowance;
        }

        bool ReadSeam(Point3d point)
        {
            if (Math.Abs(Along(point) - alongDomain.Min) > allowance && Math.Abs(Along(point) - alongDomain.Max) > allowance)
                return true;
            var station = Across(point);
            seamStation ??= station;
            return Math.Abs(station - seamStation.Value) <= allowance;
        }

        bool LeavesSeams(BSplineCurve spline)
        {
            var knots = spline.Knots;
            var controls = spline.ControlPoints;
            for (var span = spline.Degree; span < controls.Length; span++)
            {
                if (knots[span] == knots[span + 1])
                    continue;
                var leavesStart = false;
                var leavesEnd = false;
                foreach (var control in controls.Slice(span - spline.Degree, spline.Degree + 1))
                {
                    leavesStart |= Along(control) > alongDomain.Min + allowance;
                    leavesEnd |= Along(control) < alongDomain.Max - allowance;
                }
                if (!leavesStart || !leavesEnd)
                    return false;
            }
            return true;
        }
    }

    private bool ClassifyPeriodicLoopBoundaries(BrepFace face, List<PeriodicLoopBoundary> periodic,
        double resolution, Span<BrepFaceLoopClassification> result, out double transversePeriod)
    {
        transversePeriod = 0;
        if (periodic.Count == 0)
            return true;
        var axis = periodic[0].Axis;
        if (periodic.Any(boundary => boundary.Axis != axis))
            return false;
        var alongU = axis == SurfaceParameterAxis.U;
        var (closedU, closedV) = SplineClosure.GetClosedAxes(face.Surface);
        var cyclic = closedU && closedV;
        if (cyclic)
        {
            var domain = face.Surface.ActiveSurfaceBounds;
            var across = alongU ? domain.V : domain.U;
            if (!OrderCyclicBounds(periodic, across, resolution))
                return false;
            transversePeriod = across.Length;
        }
        else if (periodic.Count % 2 == 1)
        {
            var poles = face.Surface.FindSingularities(0);
            var start = alongU ? SurfaceBoundarySides.MinimumV : SurfaceBoundarySides.MinimumU;
            var stop = alongU ? SurfaceBoundarySides.MaximumV : SurfaceBoundarySides.MaximumU;
            if ((poles & start) != 0)
            {
                // At an unmarked starting pole the bounded walk can lack a root.
                if (ReadPeriodicPole(face, axis, lower: true) is not { } pole)
                    return false;
                periodic.Add(pole);
            }
            else if ((poles & stop) != 0 && ReadPeriodicPole(face, axis, lower: false) is { } pole)
                periodic.Add(pole);
        }
        // The disjointness check ran on the stored trims. In one common chart its seam
        // encounters order even rims whose overall transverse ranges overlap.
        if (!cyclic && periodic.All(boundary => boundary.SeamStation.HasValue))
        {
            periodic.Sort(static (a, b) => a.SeamStation.GetValueOrDefault().CompareTo(b.SeamStation.GetValueOrDefault()));
            for (var i = 1; i < periodic.Count; i++)
                if (periodic[i - 1].SeamStation!.Value + resolution >= periodic[i].SeamStation!.Value)
                    return false;
        }
        else if (!cyclic)
        {
            periodic.Sort(static (a, b) => a.Across.Min.CompareTo(b.Across.Min));
            for (var i = 1; i < periodic.Count; i++)
                if (periodic[i - 1].Across.Max + resolution >= periodic[i].Across.Min)
                    return false;
        }
        for (var i = 0; i < periodic.Count; i++)
        {
            var boundary = periodic[i];
            var lower = i % 2 == 0;
            var mate = lower ? i + 1 : i - 1;
            var role = boundary.IsPole ? BrepFaceLoopRole.Point : lower ? BrepFaceLoopRole.PeriodicLower : BrepFaceLoopRole.PeriodicUpper;
            result[boundary.Index] = new(face.Loops[boundary.Index], role, boundary.Orientation, null)
            {
                WindingAxis = boundary.IsPole ? null : boundary.Axis,
                PeriodicPartner = mate < periodic.Count ? face.Loops[periodic[mate].Index] : null,
            };
        }
        return true;
    }

    private static bool OrderCyclicBounds(List<PeriodicLoopBoundary> periodic, ParameterInterval across, double resolution)
    {
        for (var i = 0; i < periodic.Count; i++)
        {
            var boundary = periodic[i];
            if (boundary.SeamStation is not { } station || !across.Contains(boundary.Across.Min, resolution) ||
                !across.Contains(boundary.Across.Max, resolution))
                return false;
            if (Math.Abs(station - across.Max) <= resolution && boundary.Across.Min >= across.Max - resolution)
                periodic[i] = boundary with { SeamStation = across.Min, Across = new(across.Min) };
        }
        periodic.Sort(static (a, b) => a.SeamStation.GetValueOrDefault().CompareTo(b.SeamStation.GetValueOrDefault()));
        var firstStation = periodic[0].SeamStation.GetValueOrDefault();
        for (var i = 0; i < periodic.Count; i++)
        {
            var station = periodic[i].SeamStation.GetValueOrDefault();
            var next = i + 1 < periodic.Count ? periodic[i + 1].SeamStation.GetValueOrDefault() : firstStation + across.Length;
            if (next - station <= resolution)
                return false;
        }

        // A cyclic walk needs an entering contact each time it starts a band. The
        // remaining contacts are visited in their order on the transverse seam.
        var start = periodic.FindIndex(boundary => boundary.Orientation == BrepLoopOrientation.Counterclockwise);
        if (start < 0)
            return false;
        if (start > 0)
        {
            periodic.AddRange(periodic.GetRange(0, start));
            periodic.RemoveRange(0, start);
        }
        for (var i = 0; i < periodic.Count; i += 2)
            if (periodic[i].Orientation != BrepLoopOrientation.Counterclockwise)
                return false;
        return true;
    }

    private PeriodicLoopBoundary? ReadPeriodicPole(BrepFace face, SurfaceParameterAxis axis, bool lower)
    {
        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var corner = lower ? domain.Min : domain.Max;
        var point = surface.Evaluate(corner.X, corner.Y);
        for (var i = 0; i < face.Loops.Length; i++)
        {
            if (GetLoop(face.Loops[i]).Vertex is not { } id)
                continue;
            var vertex = GetVertex(id);
            if (vertex.Point.OffsetFrom(point).Length <= Math.Max(Tolerance, vertex.Tolerance))
            {
                var across = axis == SurfaceParameterAxis.U ? corner.Y : corner.X;
                return new(i, axis, new(across), default, across, IsPole: true);
            }
        }
        return null;
    }

    private static bool TryFindPeriodicParent(Bounds2d bounds, List<PeriodicLoopBoundary> periodic, double resolution,
        double transversePeriod, out int? parent)
    {
        parent = null;
        var ambiguous = false;
        for (var i = 0; i < periodic.Count; i += 2)
        {
            var lower = periodic[i];
            var across = lower.Axis == SurfaceParameterAxis.U ? bounds.V : bounds.U;
            var upper = i + 1 < periodic.Count ? periodic[i + 1] : (PeriodicLoopBoundary?)null;
            if (transversePeriod > 0 && upper is null)
                return false;
            var wraps = transversePeriod > 0 && upper!.Value.SeamStation < lower.SeamStation;
            var offset = wraps ? transversePeriod : 0;
            var upperMin = (upper?.Across.Min ?? double.PositiveInfinity) + offset;
            var upperMax = (upper?.Across.Max ?? double.PositiveInfinity) + offset;
            if (Contains(across) || wraps && Contains(new(across.Min + offset, across.Max + offset)))
            {
                parent = lower.Index;
                return true;
            }
            ambiguous |= Intersects(across) || wraps && Intersects(new(across.Min + offset, across.Max + offset));

            bool Contains(ParameterInterval interval) =>
                interval.Min > lower.Across.Max + resolution && interval.Max < upperMin - resolution;
            bool Intersects(ParameterInterval interval) =>
                interval.Max >= lower.Across.Min - resolution && interval.Min <= upperMax + resolution;
        }
        return !ambiguous;
    }
}
