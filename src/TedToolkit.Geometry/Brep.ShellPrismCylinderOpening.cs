// Adapts the through-hole wall opening in SolidCore gallery shell/4010-shell-open-at-through-hole-wall.
namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellPrismCylinderOpening(HoledOffsetPrism prism, BrepFaceId opening, double distance, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage)
    {
        var geometry = prism.Geometry;
        var face = GetFace(opening);
        if (_faces.Length != 7 || geometry.Region.Outer.Segments.Length != 4 || geometry.Region.Holes.Length != 1 ||
            !TryReadSeamBandChart(face, out _, out _) || ReadSeamCylinder(face) is not { } cylinder ||
            !face.NurbsForm.LiesOnAnalyticSupport(cylinder) ||
            ReadOpeningRim(geometry.LowerFace) is not { } lowerRim ||
            ReadOpeningRim(geometry.UpperFace) is not { } upperRim ||
            ReadShellOpeningBox(geometry) is not { } box)
            return null;

        var (frame, limits, sourcePlanes) = box;
        var room = Math.Max(geometry.Corridor, tolerance);
        if (!(frame.ZAxis.Cross(cylinder.Frame.ZAxis).Length * limits.Size.Z <= geometry.Corridor))
            return null;
        var min = new Vector3d(limits.Min.X + distance, limits.Min.Y + distance, limits.Min.Z + distance);
        var max = new Vector3d(limits.Max.X - distance, limits.Max.Y - distance, limits.Max.Z - distance);
        var size = max.Subtract(min);
        if (!(size.X > room && size.Y > room && size.Z > room))
            throw new InvalidOperationException("The inward offset consumes the rectangular cavity.");

        var offset = new RoundedVector3d(cylinder.Frame.Origin) - new RoundedVector3d(frame.Origin);
        var axis = new RoundedVector3d(cylinder.Frame.ZAxis);
        var along = axis.Dot(new(frame.ZAxis));
        if (along.Low <= 0 && along.High >= 0)
            return null;
        var heights = new RoundedInterval(min.Z, max.Z) + new RoundedInterval(-cylinder.Radius, cylinder.Radius);
        var stations = (heights - offset.Dot(new(frame.ZAxis))) / along;
        var x = offset.Dot(new(frame.XAxis)) + stations * axis.Dot(new(frame.XAxis));
        var y = offset.Dot(new(frame.YAxis)) + stations * axis.Dot(new(frame.YAxis));
        RoundedInterval[] clearances = [x - min.X - cylinder.Radius, max.X - x - cylinder.Radius,
            y - min.Y - cylinder.Radius, max.Y - y - cylinder.Radius];
        if (clearances.Any(gap => gap.Low <= room && gap.High >= -room))
            throw new BrepOffsetWallsTouchException();
        if (clearances.Any(gap => !(gap.Low > room)))
            return null;
        if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new ArgumentException("The shell requires a valid outward solid.");

        // The cylinder intersects the inset cap planes, while its complete
        // circle clears all four inset side walls. Subtract the unbored cell.
        var cutter = BrepPrimitives.CreateBox(frame.Translate(frame.ToWorld(min)), size.X, size.Y, size.Z).WithTolerance(Tolerance);
        if (ReadShellOpeningCutterSources(cutter, sourcePlanes, distance, geometry.Corridor, tolerance) is not { } supports)
            return null;

        ShellLineage? assembly = null;
        if (lineage is not null)
        {
            var inner = new SupportOffsetLineage();
            inner.ReadPlanar(this, cutter, Enumerable.Range(0, _faces.Length).ToArray(), supports);
            assembly = new ShellLineage(outerOffset: false);
            assembly.ReadOpenBranchCells(this, inner, trackTransverseImprints: true);
        }
        var shell = BooleanCore(this, cutter, BrepBooleanOperation.Difference, tolerance, cancellationToken, assembly);
        if (shell.GetMaterialCensus() != (1, 0) || !shell.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !RetainsRing(lowerRim) || !RetainsRing(upperRim))
            return null;
        if (assembly is not null)
        {
            if (assembly.Faces?.Length != shell._faces.Length || assembly.Edges?.Length != shell._edges.Length)
                return null;
            lineage!.ReadBoundary(assembly);
        }
        return shell;

        BrepEdgeId? ReadOpeningRim(BrepFaceId cap)
        {
            var capLoops = GetFace(cap).Loops;
            if (capLoops.Length != 2 || GetLoop(capLoops[1]).Edges is not [var rim])
                return null;
            var edge = GetEdge(rim.Edge);
            var uses = GetRadialEdgeUses(rim.Edge);
            return edge.StartVertex.HasValue && edge.StartVertex == edge.EndVertex && uses.Length == 2 &&
                (uses[0].Face == cap && uses[1].Face == opening || uses[1].Face == cap && uses[0].Face == opening)
                ? rim.Edge : null;
        }

        bool RetainsRing(BrepEdgeId rim)
        {
            var original = GetEdge(rim);
            for (var i = 0; i < shell._edges.Length; i++)
            {
                var edge = shell._edges[i];
                if (edge.Interval != original.Interval || !edge.StartVertex.HasValue || edge.StartVertex != edge.EndVertex ||
                    !(ReferenceEquals(edge.Curve, original.Curve) ||
                      original.Curve.TryBoundCorrespondenceGap(original.Interval, edge.Curve, edge.Interval, out var gap) &&
                      gap <= tolerance / 4))
                    continue;
                var uses = shell.GetRadialEdgeUses(new(i));
                if (uses.Length == 2 && uses[0].Face != uses[1].Face &&
                    (ReadJoinPlane(shell.GetFace(uses[0].Face)) is not null && ReadSeamCylinder(shell.GetFace(uses[1].Face)) is not null ||
                     ReadJoinPlane(shell.GetFace(uses[1].Face)) is not null && ReadSeamCylinder(shell.GetFace(uses[0].Face)) is not null))
                    return true;
            }
            return false;
        }
    }

    private (Frame3d Frame, Bounds3d Limits, BrepFaceId[] Planes)? ReadShellOpeningBox(PrismGeometry geometry)
    {
        var lowerRim = GetLoop(GetFace(geometry.LowerFace).Loops[0]).Edges.ToArray();
        var upperRim = GetLoop(GetFace(geometry.UpperFace).Loops[0]).Edges.ToArray();
        if (lowerRim.Length != 4 || upperRim.Length != 4)
            return null;
        var lower = Array.ConvertAll(lowerRim, StartVertex);
        var upper = Array.ConvertAll(upperRim, StartVertex);
        var firstUpper = _edges.Where(edge => edge.StartVertex == lower[0] && upper.Contains(edge.EndVertex) ||
            edge.EndVertex == lower[0] && upper.Contains(edge.StartVertex)).ToArray();
        if (lower.Contains(null) || upper.Contains(null) || firstUpper is not [var rail])
            return null;
        var origin = GetVertex(lower[0]!.Value).Point;
        var top = GetVertex((rail.StartVertex == lower[0] ? rail.EndVertex : rail.StartVertex)!.Value).Point;
        var side = GetVertex(lower[1]!.Value).Point.OffsetFrom(origin);
        if (!Frame3d.TryCreateFromStep(origin, top.OffsetFrom(origin), side, out var frame))
            return null;

        var corners = lower.Concat(upper).Select(vertex => frame.ToLocal(GetVertex(vertex!.Value).Point)).ToArray();
        var limits = Bounds3d.Empty;
        foreach (var corner in corners)
            limits = limits.Include(corner);
        var epsilon = geometry.Corridor;
        if (!(limits.Size.X > 2 * epsilon && limits.Size.Y > 2 * epsilon && limits.Size.Z > 2 * epsilon))
            return null;
        var mask = 0;
        foreach (var corner in corners)
        {
            var x = Side(corner.X, limits.Min.X, limits.Max.X);
            var y = Side(corner.Y, limits.Min.Y, limits.Max.Y);
            var z = Side(corner.Z, limits.Min.Z, limits.Max.Z);
            if (x < 0 || y < 0 || z < 0)
                return null;
            mask |= 1 << (x + 2 * y + 4 * z);
        }
        if (mask != 255)
            return null;
        BrepFaceId[] planes = [geometry.LowerFace, geometry.UpperFace,
            .. lowerRim.Select(use => OtherRimFace(this, use.Edge, geometry.LowerFace))];
        return planes.Distinct().Count() == 6 && planes.All(id => ReadJoinPlane(GetFace(id)) is not null)
            ? (frame, limits, planes) : null;

        BrepVertexId? StartVertex(BrepEdgeUse use) => use.IsReversed ? GetEdge(use.Edge).EndVertex : GetEdge(use.Edge).StartVertex;
        int Side(double value, double low, double high) => Math.Abs(value - low) <= epsilon ? 0 :
            Math.Abs(value - high) <= epsilon ? 1 : -1;
    }

    private List<int>? ReadShellOpeningCutterSources(Brep cutter, BrepFaceId[] sourcePlanes, double distance, double epsilon,
        double tolerance)
    {
        var planes = new List<(BrepFaceId Id, Point3d Origin, RoundedVector3d Outward)>();
        foreach (var id in sourcePlanes)
        {
            if (ReadJoinPlane(GetFace(id)) is not { } plane)
                return null;
            var normal = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV));
            var length = normal.ScaledLength();
            if (!(length.Low > 0 && double.IsFinite(length.High)))
                return null;
            var outward = normal / length * (ReadOutwardFaceUse(id).IsReversed ? -1 : 1);
            var origin = new RoundedVector3d(plane.Origin);
            // A source match within the prism corridor can still lie outside.
            // All cutter corners must have strict model-space interior room.
            foreach (var vertex in cutter._vertices)
                if (!((new RoundedVector3d(vertex.Point) - origin).Dot(outward).High < -tolerance))
                    return null;
            planes.Add((id, plane.Origin, outward));
        }

        var supports = new List<int>();
        for (var i = 0; i < cutter._faces.Length; i++)
        {
            var points = cutter._faces[i].Surface.ControlPoints.ToArray();
            var matches = planes.Where(plane => points.All(point =>
                ((new RoundedVector3d(point) - new RoundedVector3d(plane.Origin)).Dot(plane.Outward) + distance).Magnitude <= epsilon))
                .ToArray();
            if (matches is not [var source] || supports.Contains(source.Id.Index))
                return null;
            supports.Add(source.Id.Index);
            if (GetFace(source.Id).MassAttribute is { } mass)
                cutter._faces[i] = cutter._faces[i].WithMassAttribute(mass);
        }
        return supports;
    }
}
