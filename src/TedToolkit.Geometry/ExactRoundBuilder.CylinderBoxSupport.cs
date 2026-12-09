namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryReadCylinderBox(Brep body, LinearRadiusEdge law, double tolerance,
        out CylinderRoundBox box, out Transform3d placement, out BrepFaceId[] faces)
    {
        box = default;
        placement = default;
        faces = [];
        if (body.Vertices.Length != 10 || body.Edges.Length != 15 || body.Faces.Length != 7 ||
            body.GetMaterialCensus() != (1, 0) || !body.IsManifoldSolid)
            return false;
        var cylinderIndex = -1;
        CylinderFaceLabel? label = null;
        var faceVertices = new int[7];
        for (var i = 0; i < faceVertices.Length; i++)
        {
            var face = body.Faces[i];
            if (face.Loops.Length != 1)
                return false;
            var loop = body.Loops[face.Loops[0].Index];
            if (loop.Edges.Length is < 4 or > 5 || loop.Edges.Length != loop.TrimCount)
                return false;
            foreach (var use in loop.Edges)
            {
                var edge = body.GetEdge(use.Edge);
                if (edge.StartVertex is not { } a || edge.EndVertex is not { } b)
                    return false;
                faceVertices[i] |= (1 << a.Index) | (1 << b.Index);
            }
            if (face.SurfaceLabel is CylinderFaceLabel cylinder && label is null)
            {
                label = cylinder;
                cylinderIndex = i;
            }
            else if (face.SurfaceLabel is not null)
                return false;
        }
        if (label is null || !(label.Radius > tolerance && double.IsFinite(label.Radius)))
            return false;
        var radius = label.Radius;
        var selected = body.GetEdge(law.Edge);
        if (selected.StartVertex is not { } first || selected.EndVertex is not { } last)
            return false;
        var onCylinder = faceVertices[cylinderIndex];
        var forward = (onCylinder & (1 << first.Index)) == 0;
        if (forward == ((onCylinder & (1 << last.Index)) == 0))
            return false;
        var origin = body.GetVertex(forward ? first : last).Point;
        var end = body.GetVertex(forward ? last : first).Point;
        var chord = end.OffsetFrom(origin);
        var length = chord.Length;
        if (!(length > tolerance && chord.TryNormalizeDirection(out var axis)))
            return false;
        var depth = label.Frame.ZAxis;
        if (Math.Abs(depth.Dot(axis)) * length > tolerance)
            return false;
        var radial = label.Frame.Origin.OffsetFrom(end);
        radial = radial.Subtract(depth.Scale(radial.Dot(depth)));
        if (!(Math.Abs(radial.Length - radius) <= tolerance && Math.Abs(radial.Dot(axis)) <= tolerance) ||
            !depth.Subtract(axis.Scale(depth.Dot(axis))).TryNormalizeDirection(out depth) ||
            !depth.Cross(axis).TryNormalizeDirection(out var inset))
            return false;
        if (inset.Dot(radial) < 0)
            inset = inset.Scale(-1);

        var points = body.Vertices.ToArray();
        var local = Array.ConvertAll(points, vertex => ToLocal(vertex.Point));
        if (local.Max(point => point.Z) < -local.Min(point => point.Z))
        {
            depth = depth.Scale(-1);
            local = Array.ConvertAll(points, vertex => ToLocal(vertex.Point));
        }
        var width = local.Max(point => point.Y);
        var height = local.Max(point => point.Z);
        if (!(width > radius + tolerance && height > tolerance))
            return false;
        var lengthWithCorner = length + radius;
        Point3d[] template = [default, new(length, 0, 0), new(lengthWithCorner, radius, 0),
            new(lengthWithCorner, width, 0), new(0, width, 0)];
        var slots = new int[10];
        var all = 0;
        for (var i = 0; i < local.Length; i++)
        {
            var point = local[i];
            var start = point.Z < height / 2;
            var footprint = new Point3d(point.X, point.Y, 0);
            var slot = Array.FindIndex(template, candidate => candidate.OffsetFrom(footprint).Length <= tolerance);
            if (slot < 0 || Math.Abs(point.Z - (start ? 0 : height)) > tolerance)
                return false;
            slots[i] = slot + (start ? 0 : 5);
            var bit = 1 << slots[i];
            if ((all & bit) != 0)
                return false;
            all |= bit;
        }
        // The five footprint vertices are followed by their counterparts at full depth.
        const int footprintMask = (1 << 5) - 1;
        ReadOnlySpan<int> masks = [WallMask(0, 4), WallMask(2, 3), WallMask(0, 1), WallMask(3, 4),
            footprintMask, footprintMask << 5, WallMask(1, 2)];
        var order = new BrepFaceId[7];
        var found = 0;
        ReadOnlySpan<double> coordinate = [0, lengthWithCorner, 0, width, 0, height];
        for (var i = 0; i < faceVertices.Length; i++)
        {
            var mask = 0;
            for (var j = 0; j < slots.Length; j++)
                if ((faceVertices[i] & (1 << j)) != 0)
                    mask |= 1 << slots[j];
            var side = masks.IndexOf(mask);
            if (side < 0 || (found & (1 << side)) != 0 || (side == 6) != (i == cylinderIndex))
                return false;
            found |= 1 << side;
            order[side] = new(i);
            var face = body.Faces[i];
            if (side == 6)
            {
                if (!MatchesCylinderPatch(face.Surface))
                    return false;
            }
            else
            {
                foreach (var point in face.Surface.ControlPoints)
                {
                    var value = BoxComponent(ToLocal(point).OffsetFrom(default), side / 2);
                    if (!(Math.Abs(value - coordinate[side]) <= tolerance))
                        return false;
                }
            }
        }

        var pairs = new HashSet<(int, int)>();
        foreach (var edge in body.Edges)
        {
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b)
                return false;
            var lo = Math.Min(slots[a.Index], slots[b.Index]);
            var hi = Math.Max(slots[a.Index], slots[b.Index]);
            var level = lo / 5 == hi / 5;
            if (!(level ? hi - lo == 1 || hi - lo == 4 : hi - lo == 5) || !pairs.Add((lo, hi)))
                return false;
            if (level && lo % 5 == 1)
            {
                var arc = edge.Curve switch
                {
                    BSplineCurve spline => spline.Extract(edge.Interval),
                    HomogeneousBSplineCurve homogeneous when homogeneous.TryToBSplineCurve(out var spline) =>
                        spline.Extract(edge.Interval),
                    CircularArc3d circular when circular.StartAngleRadians == edge.Interval.Min &&
                        circular.EndAngleRadians == edge.Interval.Max => circular.ToBSplineCurve(),
                    _ => null
                };
                if (arc is null || !arc.TryReadOffsetCircle(tolerance, out var circle, out var angle) ||
                    !(Math.Abs(circle.Radius - radius) <= tolerance && Math.Abs(angle - Math.PI / 2) * radius <= tolerance &&
                      ToLocal(circle.Center).OffsetFrom(new(length, radius, lo < 5 ? 0 : height)).Length <= tolerance &&
                      arc.ControlPoints[0].OffsetFrom(points[a.Index].Point).Length <= tolerance &&
                      arc.ControlPoints[^1].OffsetFrom(points[b.Index].Point).Length <= tolerance))
                    return false;
            }
            else if (!FollowsBoxSegment(edge, points[a.Index].Point, points[b.Index].Point, tolerance))
                return false;
        }
        box = new(length, width, height, radius, forward ? law.StartRadius : law.EndRadius, forward ? law.EndRadius : law.StartRadius);
        placement = new(origin, axis, inset, depth);
        faces = order;
        return true;

        static int WallMask(int first, int last) => (1 << first) | (1 << last) | (1 << (first + 5)) | (1 << (last + 5));

        Point3d ToLocal(Point3d point)
        {
            var vector = point.OffsetFrom(origin);
            return new(vector.Dot(axis), vector.Dot(inset), vector.Dot(depth));
        }

        bool MatchesCylinderPatch(BSplineSurface surface)
        {
            if (surface.DegreeU == 2 && surface.DegreeV == 1)
                surface = surface.SwapUV();
            if (surface.DegreeU != 1 || surface.DegreeV != 2 || surface.ControlPoints.Length != 6 || surface.Weights.IsEmpty)
                return false;
            var low = ToLocal(surface.ControlPoints[0]);
            var reverseAngle = low.X > length + radius / 2;
            var reverseDepth = low.Z > height / 2;
            Point3d[] section = [template[1], new(lengthWithCorner, 0, 0), template[2]];
            for (var i = 0; i < surface.ControlPoints.Length; i++)
            {
                var index = reverseAngle ? 2 - i % 3 : i % 3;
                var at = section[index] with { Z = (i < 3) == reverseDepth ? height : 0 };
                if (!(ToLocal(surface.ControlPoints[i]).OffsetFrom(at).Length <= tolerance))
                    return false;
            }
            var w = surface.Weights;
            for (var i = 0; i < 3; i++)
                if (!(w[i] > 0 && w[i + 3] > 0 && Math.Abs(w[i] / w[0] - w[i + 3] / w[3]) * radius <= tolerance))
                    return false;
            return Math.Abs(w[1] / Math.Sqrt(w[0]) / Math.Sqrt(w[2]) - Math.Sqrt(.5)) * radius <= tolerance;
        }
    }
}
