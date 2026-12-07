using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal static class PortableCurvatureGeometry
{
    internal static CircleRecord Circle { get; } = new(new(1, -2, .5), new(1, 0, 0), new(0, 1, 0), 3);

    internal static BrepRecord Edges()
    {
        var curve = CurveConverter.ToRecord(CurvatureSampleReference.Edge(false).Body.GetEdge(new(0)).Curve);
        var vertices = new List<VertexRecord>();
        var edges = new List<EdgeRecord>();
        Add(curve, 3, 6, closed: false);
        Add(curve, 2, 8, closed: true);
        Add(Circle, .27, 2.21, closed: false);
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [], [],
            [new([], [0, 1, 2])], [new(true, false, [new(0, false)])]);

        void Add(CurveRecord record, double start, double end, bool closed)
        {
            var geometry = CurveConverter.ToKernel(record);
            var firstIndex = vertices.Count;
            vertices.Add(Vertex(geometry.Evaluate(start)));
            if (!closed)
                vertices.Add(Vertex(geometry.Evaluate(end)));
            edges.Add(new(record, start, end, firstIndex, closed ? firstIndex : firstIndex + 1, false, null));
        }

        static VertexRecord Vertex(Point3d point) => new(new(point.X, point.Y, point.Z), null);
    }

    internal static BrepRecord Faces()
    {
        var faces = new[] { "cylinder", "pole", "crease" }
            .Select(name => BrepConverter.ToRecord(CurvatureSampleReference.Face(CurvatureSampleReference.Surface(name))).Faces[0]);
        return new(BrepRecord.CurrentVersion, [], [], [], [.. faces], [], []);
    }
}
