using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class BrepConeTurningNormalsTests
{
    private const double Radius = 10;
    private const double Height = 20;

    /// <summary>Uses the individual generator approach of every cone apex facet without changing its welded mesh.</summary>
    [Test]
    [Arguments(false, true)]
    [Arguments(true, true)]
    [Arguments(false, false)]
    public async Task Should_evaluate_the_normal_of_each_triangle_at_a_closed_cone_apex(bool shaped, bool keepAnalyticLabel)
    {
        var body = BrepPrimitives.CreateCone(Frame3d.Identity, Radius, 0, Height);
        var record = BrepConverter.ToRecord(body);
        if (!keepAnalyticLabel)
        {
            var wall = record.Faces.Single(face => face.SurfaceLabel is ConeSurfaceRecord);
            record = record with { Faces = record.Faces.SetItem(record.Faces.IndexOf(wall), wall with { SurfaceLabel = null }) };
        }
        var settings = Options(shaped, includeNormals: true);
        var direct = BrepTessellator.TessellateAll(record, settings);
        var plan = BrepTessellator.Prepare(record, settings, includeOpenGeometry: true);
        var prepared = plan.Evaluate();

        await Assert.That(direct.IsManifoldSolid()).IsTrue();
        await Assert.That(direct.PoleNormalFallbacks.IsEmpty).IsTrue();
        await Assert.That(prepared.CornerNormals.SequenceEqual(direct.CornerNormals)).IsTrue();
        await Assert.That(prepared.PoleNormalFallbacks.SequenceEqual(direct.PoleNormalFallbacks)).IsTrue();
        await CompareGeometry(direct, prepared);
        if (!shaped)
            await CompareGeometry(direct, BrepTessellator.TessellateAll(record, Options(shaped, includeNormals: false)));

        var index = direct.Vertices.IndexOf(new(0, 0, Height));
        await Assert.That(index).IsGreaterThanOrEqualTo(0);
        var apexCorners = 0;
        var angles = new HashSet<double>();
        var maximumChartError = 0d;
        var maximumGeneratorError = 0d;
        for (var i = 0; i < direct.Triangles.Length; i++)
        {
            var triangle = direct.Triangles[i];
            var normals = direct.CornerNormals[i];
            var uv = plan.GetCornerParameters(i);
            if (triangle.A == index)
                CheckCorner(normals.A, triangle.B, triangle.C, uv.A, uv.B, uv.C);
            else if (triangle.B == index)
                CheckCorner(normals.B, triangle.C, triangle.A, uv.B, uv.C, uv.A);
            else if (triangle.C == index)
                CheckCorner(normals.C, triangle.A, triangle.B, uv.C, uv.A, uv.B);

            void CheckCorner(Vector3d? normal, int before, int after, Point2d at, Point2d b, Point2d c)
            {
                apexCorners++;
                var actual = normal.GetValueOrDefault();
                angles.Add(Math.Round(Math.Atan2(actual.Y, actual.X), 8));
                var radial = Unit(Radial(direct.Vertices[before]).Add(Radial(direct.Vertices[after])));
                var generatorNormal = Unit(new(Height * radial.X, Height * radial.Y, Radius));
                maximumGeneratorError = Math.Max(maximumGeneratorError, Angle(actual, generatorNormal));

                var surface = body.GetFace(new(triangle.Face)).Surface;
                var (minimum, maximum) = surface.DomainU;
                var period = maximum - minimum;
                var offset = c.X - b.X;
                var foot = b.X + .5 * (offset - period * Math.Round(offset / period, MidpointRounding.AwayFromZero));
                if (foot < minimum)
                    foot += period;
                if (foot > maximum)
                    foot -= period;
                var (_, tangent, across) = surface.EvaluateWithDerivatives(foot, double.Lerp(at.Y, .5 * (b.Y + c.Y), .125));
                var chartNormal = Unit(tangent.Cross(across));
                if (chartNormal.Dot(generatorNormal) < 0)
                    chartNormal = chartNormal.Scale(-1);
                maximumChartError = Math.Max(maximumChartError, Angle(actual, chartNormal));
            }
        }
        await Assert.That(apexCorners).IsGreaterThan(shaped ? 4 : 8);
        await Assert.That(angles.Count).IsGreaterThan(shaped ? 4 : 8);
        await Assert.That(maximumChartError).IsLessThan(1e-6);
        // The native display regression measures physical generator bisectors. The shaped layout has
        // wider sectors, where the rational chart's angular foot need not bisect their world angles.
        if (!shaped)
            await Assert.That(maximumGeneratorError).IsLessThan(.5 * Math.PI / 180);
    }

    private static BrepTessellationOptions Options(bool shaped, bool includeNormals) => new(shaped ? .01 : .04, maximumEdgeLength: 2)
    {
        IncludeCornerNormals = includeNormals,
        UseStructuredFaceGrids = !shaped,
        MinimumTriangleAngleRadians = shaped ? 25 * Math.PI / 180 : null,
    };

    private static async Task CompareGeometry(BrepMesh expected, BrepMesh actual)
    {
        await Assert.That(actual.Vertices.SequenceEqual(expected.Vertices)).IsTrue();
        await Assert.That(actual.Triangles.SequenceEqual(expected.Triangles)).IsTrue();
        await Assert.That(actual.TopologicalVertices.SequenceEqual(expected.TopologicalVertices)).IsTrue();
        await Assert.That(actual.EdgeVertices.Length).IsEqualTo(expected.EdgeVertices.Length);
        for (var edge = 0; edge < expected.EdgeVertices.Length; edge++)
            await Assert.That(actual.EdgeVertices[edge].SequenceEqual(expected.EdgeVertices[edge])).IsTrue();
    }

    private static Vector3d Radial(Coordinate3 point) => Unit(new(point.X, point.Y, 0));
    private static Vector3d Unit(Vector3d direction) => direction.TryGetLengthAndDirection(out _, out var unit) ? unit :
        throw new InvalidOperationException("The normal witness has no finite direction.");
    private static double Angle(Vector3d actual, Vector3d expected) => actual == default ? double.PositiveInfinity :
        Math.Atan2(actual.Cross(expected).Length, actual.Dot(expected));
}
