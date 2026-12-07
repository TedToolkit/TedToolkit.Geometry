namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryReadPerimeterPlanes(Brep body, HashSet<BrepEdgeId> selection, double tolerance,
        out PerimeterPlane[] planes, out BrepVertexId[] top, out BrepVertexId[] bottom, out BrepEdgeId[] edges)
    {
        planes = [];
        top = [];
        bottom = [];
        edges = [];
        var count = body.Faces.Length - 2;
        if (count < 3 || selection.Count > count || body.Vertices.Length != 2L * count || body.Edges.Length != 3L * count ||
            body.GetMaterialCensus() != (1, 0) || !body.IsManifoldSolid)
            return false;
        var anchor = body.Vertices[0].Point;
        var mean = default(Vector3d);
        foreach (var vertex in body.Vertices)
            mean = mean.Add(vertex.Point.OffsetFrom(anchor).Divide(body.Vertices.Length));
        var center = anchor.Along(mean, 1);
        foreach (var edge in body.Edges)
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b ||
                !FollowsBoxSegment(edge, body.GetVertex(a).Point, body.GetVertex(b).Point, tolerance))
                return false;

        var faces = new PerimeterSourceFace[body.Faces.Length];
        var topFace = -1;
        for (var i = 0; i < faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var face = body.GetFace(id);
            if (face.Loops.Length != 1)
                return false;
            var loop = body.Loops[face.Loops[0].Index];
            var size = loop.Edges.Length;
            if (loop.TrimCount != size || (size != 4 && size != count))
                return false;
            var at = new BrepVertexId[size];
            var loopEdges = new HashSet<BrepEdgeId>();
            BrepVertexId next = default;
            for (var j = 0; j < at.Length; j++)
            {
                var use = loop.Edges[j];
                var edge = body.GetEdge(use.Edge);
                var first = edge.StartVertex!.Value;
                var last = edge.EndVertex!.Value;
                if (use.IsReversed)
                    (first, last) = (last, first);
                if ((j > 0 && first != next) || !loopEdges.Add(use.Edge))
                    return false;
                at[j] = first;
                next = last;
            }
            if (next != at[0] || at.Distinct().Count() != size)
                return false;

            var points = Array.ConvertAll(at, vertex => body.GetVertex(vertex).Point);
            var axisA = points[1].OffsetFrom(points[0]);
            var axisB = points[^1].OffsetFrom(points[0]);
            if (!axisA.TryNormalizeDirection(out var u) || !axisB.TryNormalizeDirection(out var v) ||
                !u.Cross(v).TryNormalizeDirection(out var winding))
                return false;
            var outward = winding.Dot(center.OffsetFrom(points[0])) > 0 ? winding.Scale(-1) : winding;
            if (!Frame3d.TryCreate(points[0], u, outward.Cross(u), out var chart))
                return false;
            for (var j = 0; j < points.Length; j++)
            {
                var start = points[j];
                var end = points[(j + 1) % size];
                var chord = end.OffsetFrom(start);
                if (!(chord.Length > tolerance && chord.TryNormalizeDirection(out var tangent)) ||
                    !(Math.Abs(start.OffsetFrom(points[0]).Dot(outward)) <= tolerance))
                    return false;
                var inside = winding.Cross(tangent);
                for (var k = 0; k < points.Length; k++)
                    if (k != j && k != (j + 1) % size && !(points[k].OffsetFrom(start).Dot(inside) > tolerance))
                        return false;
            }
            foreach (var point in face.Surface.ControlPoints)
                if (!(Math.Abs(point.OffsetFrom(points[0]).Dot(outward)) <= tolerance))
                    return false;
            foreach (var vertex in body.Vertices)
                if (vertex.Point.OffsetFrom(points[0]).Dot(outward) > tolerance)
                    return false;
            var local = Array.ConvertAll(points, chart.DropToPlane);
            var bounds = new Bounds2d(local.Min(point => point.X), local.Min(point => point.Y),
                local.Max(point => point.X), local.Max(point => point.Y));
            faces[i] = new(new(id, chart, bounds), at, loopEdges);
            if (topFace < 0 && size == count && selection.IsSubsetOf(loopEdges))
                topFace = i;
        }
        if (topFace < 0)
            return false;

        var topVertices = faces[topFace].Vertices.ToArray();
        top = topVertices;
        var lowerVertices = new BrepVertexId[count];
        bottom = lowerVertices;
        edges = new BrepEdgeId[count];
        planes = new PerimeterPlane[faces.Length];
        planes[count] = faces[topFace].Plane;
        var topNormal = planes[count].Inward;
        if (body.GetVertex(top[1]).Point.OffsetFrom(body.GetVertex(top[0]).Point).Cross(
            body.GetVertex(top[^1]).Point.OffsetFrom(body.GetVertex(top[0]).Point)).Dot(topNormal) < 0)
            Array.Reverse(top, 1, count - 1);
        var capVertices = new HashSet<BrepVertexId>(topVertices);
        for (var i = 0; i < top.Length; i++)
        {
            var from = top[i];
            var to = top[(i + 1) % count];
            var along = -1;
            BrepVertexId? below = null;
            for (var j = 0; j < body.Edges.Length; j++)
            {
                var edge = body.Edges[j];
                var other = edge.StartVertex == from ? edge.EndVertex : edge.EndVertex == from ? edge.StartVertex : null;
                if (other == to)
                    along = j;
                if (other is { } candidate && !capVertices.Contains(candidate))
                {
                    if (below is not null)
                        return false;
                    below = candidate;
                }
            }
            if (along < 0 || below is null)
                return false;
            edges[i] = new(along);
            bottom[i] = below.Value;
            var sideEdge = edges[i];
            var side = Array.FindIndex(faces, face => face.Plane.Id.Index != topFace && face.Edges.Contains(sideEdge));
            if (side < 0)
                return false;
            planes[i] = faces[side].Plane;
        }
        var baseFace = Array.FindIndex(faces, face => face.Vertices.Length == count && face.Vertices.All(lowerVertices.Contains));
        if (lowerVertices.Distinct().Count() != count || baseFace < 0)
            return false;
        planes[count + 1] = faces[baseFace].Plane;
        if (planes.Select(plane => plane.Id).Distinct().Count() != planes.Length)
            return false;
        for (var i = 0; i < count; i++)
        {
            var side = faces[planes[i].Id.Index].Vertices;
            var next = (i + 1) % count;
            if (side.Length != 4 || !side.Contains(top[i]) || !side.Contains(top[next]) ||
                !side.Contains(bottom[i]) || !side.Contains(bottom[next]))
                return false;
        }
        return true;
    }

    private readonly record struct PerimeterSourceFace(PerimeterPlane Plane, BrepVertexId[] Vertices, HashSet<BrepEdgeId> Edges);

    private static bool TryCreatePerimeterBand(Point3d start, Point3d end, Vector3d axis, Vector3d side, Vector3d top,
        Vector3d startCap, Vector3d endCap, double length, double startRadius, double endRadius, double tolerance,
        out PerimeterEdgeRound round)
    {
        round = default;
        var cosine = side.Dot(top);
        if (!(1 + cosine > AngularRoundoff && 1 - cosine > AngularRoundoff))
            return false;
        var opening = 1 + cosine;
        var shape = (1 - cosine) / opening;
        var bisector = side.Add(top).Divide(opening);
        var rate = (endRadius - startRadius) / length;
        var middleWeight = Math.Sqrt(opening / 2) / Math.Sqrt(1 + shape * rate * rate);
        Vector3d[] offsets = [bisector.Subtract(side), axis.Scale(shape * rate), bisector.Subtract(top)];
        var points = new Point3d[6];
        var weights = new double[6];
        if (!CutRow(start, startCap, startRadius, 0) || !CutRow(end, endCap, endRadius, 3))
            return false;

        var a = new RoundedInterval[3];
        var b = new RoundedInterval[3];
        var wa = new RoundedInterval[3];
        var wb = new RoundedInterval[3];
        for (var i = 0; i < 3; i++)
        {
            wa[i] = weights[i];
            wb[i] = weights[i + 3];
            a[i] = wa[i] * points[i].OffsetFrom(start).Dot(axis);
            b[i] = wb[i] * (points[i + 3].OffsetFrom(start).Dot(axis) - tolerance);
        }
        var upper = CubicEnvelopeFit.EncloseProduct(b, wa);
        var lower = CubicEnvelopeFit.EncloseProduct(a, wb);
        for (var i = 0; i < upper.Length; i++)
            if (!((upper[i] - lower[i]).Low > 0))
                return false;

        var surface = new BSplineSurface(1, 2, points, [0, 0, 1, 1], [0, 0, 0, 1, 1, 1], weights);
        var motion = axis.Add(bisector.Scale(rate));
        if (!motion.TryNormalizeDirection(out var coneAxis))
            return false;
        var sine = rate / motion.Length;
        var angle = Math.Asin(sine);
        var reference = startRadius > 0 ? start : end;
        var referenceRadius = startRadius > 0 ? startRadius : endRadius;
        var ball = reference.Along(bisector, referenceRadius);
        var center = ball.Along(coneAxis, -referenceRadius * sine);
        var radial = coneAxis.Scale(sine).Subtract(side);
        if (!Frame3d.TryCreateFromStep(center, coneAxis, radial, out var chart))
            return false;
        var radius = referenceRadius * Math.Sqrt((1 - sine) * (1 + sine));
        IBrepFaceLabel? label = rate == 0 ? new CylinderFaceLabel(chart, radius) :
            Math.Abs(angle) >= 1e-12 ? new ConeFaceLabel(chart, radius, angle) : null;
        round = new(new(surface, label), start, axis, side, top, length, startRadius, endRadius);
        return true;

        bool CutRow(Point3d origin, Vector3d normal, double radius, int row)
        {
            var alignment = normal.Dot(axis);
            if (!(Math.Abs(alignment) > AngularRoundoff))
                return false;
            for (var i = 0; i < 3; i++)
            {
                var offset = offsets[i];
                var shift = normal.Dot(offset) / alignment;
                var denominator = 1 + rate * shift;
                var weight = denominator * (i == 1 ? middleWeight : 1);
                if (!(denominator > AngularRoundoff && weight > 0 && double.IsFinite(weight)))
                    return false;
                // Project the touch conic along the cone's generators onto the end plane.
                points[row + i] = i == 1 ? origin : origin.Along(offset.Subtract(axis.Scale(shift)), radius / denominator);
                weights[row + i] = weight;
                if (!points[row + i].IsFinite)
                    return false;
            }
            return true;
        }
    }
}
