// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar continuation in offset/offset_executive/reach/opening.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct SplitRoundSlot(Frame3d Frame, double Radius, double Back, ParameterInterval Height,
        double Resolution, double AngularRoundoff, int[] SupportGroups);

    private enum SplitRoundSlotSupport
    {
        Back, CutterEnd, LowSide, HighSide, Bottom, Top, Opening,
    }

    private Brep? TryShellSplitRoundSlot(ReadOnlySpan<BrepFaceId> openings, double wall, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (ReadSplitRoundSlot(openings, tolerance, cancellationToken) is not { } slot)
            return null;
        var halfWidth = slot.Radius - wall;
        var height = slot.Height.Length - 2 * wall;
        var back = slot.Back + wall;
        var crossing = Math.Sqrt(wall) * Math.Sqrt(slot.Radius + halfWidth);
        var width = 2 * halfWidth;
        var length = 2 * slot.Radius - back;
        if (!(halfWidth > tolerance && height > tolerance && back < -tolerance &&
              crossing > tolerance && double.IsFinite(width) && double.IsFinite(length)))
            return null;
        if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new ArgumentException("Shelling requires a valid outward solid.");

        // The two inset planes are straight across their tangent rails. Continue them past the
        // selected quarter cylinders, so the retained strips end at the transverse crossings.
        var displacement = new Vector3d(back, -halfWidth, slot.Height.Min + wall);
        try
        {
            var cutter = BrepPrimitives.CreateBox(slot.Frame.Translate(slot.Frame.ToWorld(displacement)), length, width, height);
            ShellLineage? assembly = null;
            if (lineage is not null)
            {
                if (ReadSplitRoundSlotCutterOrigins(cutter, slot, back, halfWidth, crossing, cancellationToken) is not { } origins)
                    return null;
                assembly = new ShellLineage(outerOffset: false);
                assembly.ReadOpenBranchCells(this, origins, trackTransverseImprints: true);
            }

            var shell = BooleanCore(this, cutter, BrepBooleanOperation.Difference, tolerance, cancellationToken, assembly);
            var interval = new ParameterInterval(slot.Height.Min + wall, slot.Height.Max - wall);
            if (shell.GetMaterialCensus() != (1, 0) ||
                !shell.HasSplitRoundSlotCrossing(slot, crossing, -halfWidth, interval) ||
                !shell.HasSplitRoundSlotCrossing(slot, crossing, halfWidth, interval))
                return null;
            if (assembly is not null)
            {
                if (!HasSplitRoundSlotOrigins(shell, assembly, openings, slot, interval))
                    return null;
                lineage!.ReadBoundary(assembly);
            }
            return shell;
        }
        catch (Exception error) when (error is NotSupportedException or InvalidOperationException or ArithmeticException or ArgumentException)
        {
            return null;
        }
    }

    private SupportOffsetLineage? ReadSplitRoundSlotCutterOrigins(Brep cutter, SplitRoundSlot slot, double back,
        double halfWidth, double crossing, CancellationToken cancellationToken)
    {
        for (var i = 0; i < slot.SupportGroups.Length; i++)
            if ((SplitRoundSlotSupport)slot.SupportGroups[i] is SplitRoundSlotSupport.Bottom or SplitRoundSlotSupport.Top &&
                !HasSplitRoundSlotCapOverlap(new(i), slot, back, halfWidth, cancellationToken))
                return null;

        var supports = new List<int>(cutter._faces.Length);
        for (var i = 0; i < cutter._faces.Length; i++)
        {
            if (cutter.ReadRoundPlane(new(i), slot.Frame.Origin, slot.Resolution) is not { } plane)
                return null;
            var support = ReadSupport(slot.Frame.ToLocal(plane.Normal), slot.AngularRoundoff);
            if (support == SplitRoundSlotSupport.Opening || supports.Contains((int)support))
                return null;
            supports.Add((int)support);
        }
        if (supports.Count != 6)
            return null;

        var origins = new SupportOffsetLineage();
        origins.ReadPlanar(this, cutter, slot.SupportGroups, supports);
        var edgeOrigins = origins.Edges!;
        for (var i = 0; i < edgeOrigins.Length; i++)
        {
            if (edgeOrigins[i].Length == 0)
                continue;
            var targetEdge = cutter._edges[i];
            if (!TryReadSlotEdgeProjection(targetEdge, slot, out var axis, out var interval))
                return null;
            // The longitudinal cutter edges run past the stock. Only the part to the cylindrical
            // crossing can inherit source coedges. Other sourced cutter edges lie on the back.
            if (axis == 0)
                interval = new(back, crossing);
            var contributing = new List<int>(edgeOrigins[i].Length);
            foreach (var source in edgeOrigins[i])
            {
                if (!TryReadSlotEdgeProjection(_edges[source], slot, out var sourceAxis, out var sourceSpan) || sourceAxis != axis)
                    return null;
                var overlap = Math.Min(interval.Max, sourceSpan.Max) - Math.Max(interval.Min, sourceSpan.Min);
                if (overlap > slot.Resolution)
                    contributing.Add(source);
                else if (!(overlap < -slot.Resolution))
                    return null;
            }
            edgeOrigins[i] = contributing.ToArray();
        }
        return origins;

        static SplitRoundSlotSupport ReadSupport(Vector3d normal, double angular)
        {
            if (double.Hypot(normal.Y, normal.Z) <= angular)
                return normal.X < 0 ? SplitRoundSlotSupport.Back : SplitRoundSlotSupport.CutterEnd;
            if (double.Hypot(normal.X, normal.Z) <= angular)
                return normal.Y < 0 ? SplitRoundSlotSupport.LowSide : SplitRoundSlotSupport.HighSide;
            if (double.Hypot(normal.X, normal.Y) <= angular)
                return normal.Z < 0 ? SplitRoundSlotSupport.Bottom : SplitRoundSlotSupport.Top;
            return SplitRoundSlotSupport.Opening;
        }
    }

    private bool HasSplitRoundSlotCapOverlap(BrepFaceId source, SplitRoundSlot slot, double back, double halfWidth,
        CancellationToken cancellationToken)
    {
        // A witness must lie strictly inside both the original trimmed face and the projected inset footprint.
        var face = GetFace(source);
        var region = new FaceUvRegion(this, face);
        var bounds = region.Domain;
        ReadOnlySpan<double> fractions = [.25, .5, .75];
        for (var axis = 0; axis < 2; axis++)
        for (var station = 1; station < 8; station++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var fixedU = axis == 0;
            var coordinate = (fixedU ? bounds.U : bounds.V).Evaluate(station / 8d);
            foreach (var fraction in fractions)
            {
                if (region.FirstInteriorIsocurveSample(fixedU, coordinate, fraction, bounds, cancellationToken) is not { } uv)
                    continue;
                var point = slot.Frame.ToLocal(face.Surface.Evaluate(uv.X, uv.Y));
                if (point.X - back > slot.Resolution && halfWidth - Math.Abs(point.Y) > slot.Resolution &&
                    slot.Radius - double.Hypot(Math.Max(0, point.X), point.Y) > slot.Resolution &&
                    ClassifyFaceUv(source, uv, slot.Resolution).Location == BrepFacePointLocation.Interior)
                    return true;
            }
        }
        return false;
    }

    private static bool TryReadSlotEdgeProjection(BrepEdge edge, SplitRoundSlot slot, out int axis, out ParameterInterval interval)
    {
        axis = -1;
        interval = default;
        if (!IsAffineBooleanEdge(edge.Curve))
            return false;
        var (first, last) = SplitSlotEndpoints(edge);
        var a = slot.Frame.ToLocal(first);
        var b = slot.Frame.ToLocal(last);
        var delta = b.OffsetFrom(a);
        var x = Math.Abs(delta.X) > slot.Resolution;
        var y = Math.Abs(delta.Y) > slot.Resolution;
        var z = Math.Abs(delta.Z) > slot.Resolution;
        if ((x ? 1 : 0) + (y ? 1 : 0) + (z ? 1 : 0) != 1)
            return false;
        axis = x ? 0 : y ? 1 : 2;
        interval = x ? new(a.X, b.X) : y ? new(a.Y, b.Y) : new(a.Z, b.Z);
        return true;
    }

    private bool HasSplitRoundSlotOrigins(Brep result, ShellLineage assembly, ReadOnlySpan<BrepFaceId> openings,
        SplitRoundSlot slot, ParameterInterval inset)
    {
        if (assembly.Faces is not { } faces || assembly.Edges is not { } edges ||
            faces.Length != result._faces.Length || edges.Length != result._edges.Length ||
            faces.Any(origins => origins.Length == 0) || faces.Count(origins => origins.All(origin => origin.Offset)) != 5)
            return false;
        var first = GetFaceEdgeIds(openings[0]);
        var second = GetFaceEdgeIds(openings[1]);
        if (first.Intersect(second).ToArray() is not [var seam] ||
            !HasRuling(seam, slot.Radius, 0, new(slot.Height.Min, inset.Min)) ||
            !HasRuling(seam, slot.Radius, 0, new(inset.Max, slot.Height.Max)))
            return false;

        foreach (var opening in openings)
        {
            if (faces.Count(origins => origins is [var origin] && !origin.Offset && origin.Source == opening.Index) != 1)
                return false;
            var tangents = GetFaceEdgeIds(opening).Where(id => id != seam && IsAffineBooleanEdge(GetEdge(id).Curve)).ToArray();
            if (tangents is not [var tangent] || GetSplitRoundSlotNeighbor(opening, tangent) is not { } side)
                return false;
            var sign = slot.SupportGroups[side.Index] == (int)SplitRoundSlotSupport.LowSide ? -1 : 1;
            if (!HasRuling(tangent, 0, sign * slot.Radius, slot.Height))
                return false;
        }
        return true;

        bool HasRuling(BrepEdgeId source, double x, double y, ParameterInterval interval)
        {
            var count = 0;
            for (var i = 0; i < edges.Length; i++)
                if (edges[i] is [var origin] && origin == source.Index &&
                    result.ReadSplitSlotRuling(new(i), slot.Frame, x, y, slot.Resolution) is { } span &&
                    Math.Abs(span.Min - interval.Min) <= slot.Resolution && Math.Abs(span.Max - interval.Max) <= slot.Resolution)
                    count++;
            return count == 1;
        }
    }

    private SplitRoundSlot? ReadSplitRoundSlot(ReadOnlySpan<BrepFaceId> openings, double tolerance,
        CancellationToken cancellationToken)
    {
        // Caps of the native union can retain coplanar subdivisions. The two curved sectors,
        // three side walls and two cap supports are the geometric envelope in either representation.
        if (_faces.Length is < 7 or > 11 || _edges.Length is < 15 or > 21 || _vertices.Length is < 10 or > 12 ||
            _faces.Any(face => face.Loops.Length != 1 || face.MassAttribute.HasValue) ||
            _edges.Any(edge => edge.MassAttribute.HasValue) || _vertices.Any(vertex => vertex.MassAttribute.HasValue))
            return null;
        var first = openings[0];
        var second = openings[1];
        if (ReadSplitRoundSlotCylinder(first) is not { } cylinder || ReadSplitRoundSlotCylinder(second) is not { } other)
            return null;
        var origin = cylinder.Frame.Origin;
        var axis = cylinder.Frame.ZAxis;
        var radius = cylinder.Radius;
        var scale = Math.Max(radius, GetBounds().MaximumLength);
        var resolution = CertifiedGeometry.Gamma(256) * Math.Max(scale, origin.MaximumMagnitude);
        if (!(radius > resolution && resolution > 0 && resolution < tolerance / 8))
            return null;
        var angular = resolution / scale;
        if (Math.Abs(radius - other.Radius) > resolution || other.Frame.ZAxis.Cross(axis).Length > angular ||
            other.Frame.Origin.OffsetFrom(origin).Cross(axis).Length > resolution)
            return null;

        var firstEdges = GetFaceEdgeIds(first);
        var secondEdges = GetFaceEdgeIds(second);
        var shared = firstEdges.Intersect(secondEdges).ToArray();
        if (firstEdges.Length != 4 || secondEdges.Length != 4 || shared is not [var seam] ||
            GetSplitRoundSlotNeighbor(first, seam) != second || !IsAffineBooleanEdge(GetEdge(seam).Curve))
            return null;
        var (a, _) = SplitSlotEndpoints(GetEdge(seam));
        var offset = a.OffsetFrom(origin);
        var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
        if (!Frame3d.TryCreateFromStep(origin, axis, radial, out var frame) ||
            ReadSplitSlotRuling(seam, frame, radius, 0, resolution) is not { } height)
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        if (ReadSplitRoundSlotPlanes(first, second, frame, radius, height, resolution, angular) is not { } planes)
            return null;
        var provisional = new SplitRoundSlot(frame, radius, planes.Back, height, resolution, angular, planes.Groups);
        var side = ReadSplitRoundSlotSector(first, firstEdges, seam, provisional, planes.Low, planes.High);
        return side != 0 && ReadSplitRoundSlotSector(second, secondEdges, seam, provisional, planes.Low, planes.High) == -side
            ? provisional : null;
    }

    private (double Back, BrepFaceId Low, BrepFaceId High, int[] Groups)? ReadSplitRoundSlotPlanes(BrepFaceId first, BrepFaceId second,
        Frame3d frame, double radius, ParameterInterval height, double resolution, double angular)
    {
        var back = 0d;
        BrepFaceId? low = null, high = null;
        var capMask = 0;
        var groups = Enumerable.Repeat((int)SplitRoundSlotSupport.Opening, _faces.Length).ToArray();
        for (var i = 0; i < _faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            if (id == first || id == second)
                continue;
            if (ReadRoundPlane(id, frame.Origin, resolution) is not { } plane)
                return null;
            var normal = frame.ToLocal(plane.Normal);
            if (normal.X < 0 && double.Hypot(normal.Y, normal.Z) <= angular)
            {
                if (back != 0 || !(plane.Level > resolution) ||
                    !IsSplitRoundSlotPlaneAt(id, frame.Origin, frame.XAxis, -plane.Level, resolution))
                    return null;
                back = -plane.Level;
                groups[i] = (int)SplitRoundSlotSupport.Back;
            }
            else if (double.Hypot(normal.X, normal.Z) <= angular && Math.Abs(plane.Level - radius) <= resolution)
            {
                if (!IsSplitRoundSlotPlaneAt(id, frame.Origin, frame.YAxis, Math.CopySign(radius, normal.Y), resolution))
                    return null;
                if (normal.Y < 0 && low is null)
                    low = id;
                else if (normal.Y > 0 && high is null)
                    high = id;
                else
                    return null;
                groups[i] = (int)(normal.Y < 0 ? SplitRoundSlotSupport.LowSide : SplitRoundSlotSupport.HighSide);
            }
            else if (double.Hypot(normal.X, normal.Y) <= angular)
            {
                var bottom = normal.Z < 0;
                var level = bottom ? height.Min : height.Max;
                if (Math.Abs(plane.Level - (bottom ? -level : level)) > resolution ||
                    !IsSplitRoundSlotPlaneAt(id, frame.Origin, frame.ZAxis, level, resolution))
                    return null;
                capMask |= bottom ? 1 : 2;
                groups[i] = (int)(bottom ? SplitRoundSlotSupport.Bottom : SplitRoundSlotSupport.Top);
            }
            else
                return null;
        }
        return back < -resolution && low is { } lowSide && high is { } highSide && capMask == 3
            ? (back, lowSide, highSide, groups) : null;
    }

    private bool IsSplitRoundSlotPlaneAt(BrepFaceId id, Point3d origin, Vector3d axis, double level, double resolution)
    {
        var surface = GetFace(id).Surface;
        // Checking the whole positive-weight net bounds the plane's displacement across the long wall.
        foreach (var weight in surface.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
        foreach (var pole in surface.ControlPoints)
            if (Math.Abs(pole.GetSignedProjection(origin, axis) - level) > resolution)
                return false;
        return true;
    }

    private int ReadSplitRoundSlotSector(BrepFaceId face, BrepEdgeId[] edges, BrepEdgeId seam, SplitRoundSlot slot,
        BrepFaceId low, BrepFaceId high)
    {
        var rails = edges.Where(id => id != seam && IsAffineBooleanEdge(GetEdge(id).Curve)).ToArray();
        if (rails is not [var tangent] || GetSplitRoundSlotNeighbor(face, tangent) is not { } owner)
            return 0;
        var sign = owner == low ? -1 : owner == high ? 1 : 0;
        if (sign == 0 || ReadSplitSlotRuling(tangent, slot.Frame, 0, sign * slot.Radius, slot.Resolution) is not { } span ||
            Math.Abs(span.Min - slot.Height.Min) > slot.Resolution || Math.Abs(span.Max - slot.Height.Max) > slot.Resolution)
            return 0;
        var ends = 0;
        foreach (var id in edges)
        {
            if (id == seam || id == tangent)
                continue;
            var end = ReadSplitRoundSlotEndArc(GetEdge(id), slot, sign);
            if (end == 0 || (ends & end) != 0)
                return 0;
            ends |= end;
        }
        return ends == 3 ? sign : 0;
    }

    private static int ReadSplitRoundSlotEndArc(BrepEdge edge, SplitRoundSlot slot, int sign)
    {
        var resolution = slot.Resolution;
        if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } arc ||
            !arc.TryReadOffsetCircle(resolution, out var circle, out var sweep) ||
            Math.Abs(circle.Radius - slot.Radius) > resolution ||
            Math.Abs(sweep - Math.PI / 2) > slot.AngularRoundoff ||
            circle.Frame.ZAxis.Cross(slot.Frame.ZAxis).Length > slot.AngularRoundoff)
            return 0;
        var center = slot.Frame.ToLocal(circle.Center);
        var (start, end) = SplitSlotEndpoints(edge);
        var a = slot.Frame.ToLocal(start);
        var b = slot.Frame.ToLocal(end);
        if (double.Hypot(center.X, center.Y) > resolution || Math.Abs(a.Z - center.Z) > resolution ||
            Math.Abs(b.Z - center.Z) > resolution ||
            !(OnSeam(a) && OnSide(b) || OnSeam(b) && OnSide(a)))
            return 0;
        return Math.Abs(center.Z - slot.Height.Min) <= resolution ? 1 :
            Math.Abs(center.Z - slot.Height.Max) <= resolution ? 2 : 0;

        bool OnSeam(Point3d point) => double.Hypot(point.X - slot.Radius, point.Y) <= resolution;
        bool OnSide(Point3d point) => double.Hypot(point.X, point.Y - sign * slot.Radius) <= resolution;
    }

    private CylinderSurface3d? ReadSplitRoundSlotCylinder(BrepFaceId face) =>
        GetFace(face).Surface.RecognizeAnalyticSupport(0) as CylinderSurface3d;

    private BrepFaceId? GetSplitRoundSlotNeighbor(BrepFaceId face, BrepEdgeId edge)
    {
        var uses = GetRadialEdgeUses(edge);
        if (uses is not [var a, var b] || a.Face == b.Face)
            return null;
        return a.Face == face ? b.Face : b.Face == face ? a.Face : null;
    }

    private ParameterInterval? ReadSplitSlotRuling(BrepEdgeId edge, Frame3d frame, double x, double y, double resolution)
    {
        var (start, end) = SplitSlotEndpoints(GetEdge(edge));
        var a = frame.ToLocal(start);
        var b = frame.ToLocal(end);
        return double.Hypot(a.X - x, a.Y - y) <= resolution && double.Hypot(b.X - x, b.Y - y) <= resolution &&
            Math.Abs(a.Z - b.Z) > resolution ? new ParameterInterval(Math.Min(a.Z, b.Z), Math.Max(a.Z, b.Z)) : null;
    }

    private static (Point3d Start, Point3d End) SplitSlotEndpoints(BrepEdge edge) =>
        (edge.Curve.Evaluate(edge.Interval.Min), edge.Curve.Evaluate(edge.Interval.Max));

    private bool HasSplitRoundSlotCrossing(SplitRoundSlot slot, double x, double y, ParameterInterval height)
    {
        var count = 0;
        for (var i = 0; i < _edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (ReadSplitSlotRuling(id, slot.Frame, x, y, slot.Resolution) is not { } span ||
                Math.Abs(span.Min - height.Min) > slot.Resolution || Math.Abs(span.Max - height.Max) > slot.Resolution)
                continue;
            var uses = GetRadialEdgeUses(id);
            if (uses is not [var a, var b] || a.Face == b.Face ||
                !(OnCylinder(a.Face) && OnPlane(b.Face) || OnCylinder(b.Face) && OnPlane(a.Face)) ||
                !CertifySplitSlotRail(_edges[i], slot, x, y, height))
                return false;
            count++;
        }
        return count == 1;

        bool OnCylinder(BrepFaceId id) => ReadSplitRoundSlotCylinder(id) is { } cylinder &&
            Math.Abs(cylinder.Radius - slot.Radius) <= slot.Resolution &&
            cylinder.Frame.ZAxis.Cross(slot.Frame.ZAxis).Length <= slot.AngularRoundoff &&
            cylinder.Frame.Origin.OffsetFrom(slot.Frame.Origin).Cross(slot.Frame.ZAxis).Length <= slot.Resolution;

        bool OnPlane(BrepFaceId id) => ReadRoundPlane(id, slot.Frame.Origin, slot.Resolution) is { } plane &&
            slot.Frame.YAxis.Cross(plane.Normal).Length <= slot.AngularRoundoff &&
            Math.Abs(plane.Level - plane.Normal.Dot(slot.Frame.YAxis) * y) <= slot.Resolution &&
            IsSplitRoundSlotPlaneAt(id, slot.Frame.Origin, slot.Frame.YAxis, y, slot.Resolution);
    }

    private static bool CertifySplitSlotRail(BrepEdge edge, SplitRoundSlot slot, double x, double y, ParameterInterval height)
    {
        if (IsAffineBooleanEdge(edge.Curve))
            return true;
        if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } curve)
            return false;
        foreach (var weight in curve.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
        var first = slot.Frame.ToLocal(curve.ControlPoints[0]).Z;
        var last = slot.Frame.ToLocal(curve.ControlPoints[^1]).Z;
        var direction = last > first ? 1 : -1;
        var previous = first;
        // A positive-weight net with a fixed transverse projection stays on the ruling.
        // Ordered axial stations cover the bounded ruling even when the cut retains a higher-degree clock.
        foreach (var control in curve.ControlPoints)
        {
            var point = slot.Frame.ToLocal(control);
            if (double.Hypot(point.X - x, point.Y - y) > slot.Resolution ||
                point.Z < height.Min - slot.Resolution || point.Z > height.Max + slot.Resolution ||
                direction * (point.Z - previous) < -slot.Resolution)
                return false;
            previous = point.Z;
        }
        return true;
    }
}
