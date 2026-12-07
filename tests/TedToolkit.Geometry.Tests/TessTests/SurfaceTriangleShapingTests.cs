using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SurfaceTriangleShapingTests
{
    [Test]
    public async Task Should_flip_a_chart_diagonal_whose_opposite_model_space_angles_exceed_pi()
    {
        Coordinate2[] corners = [new(0, 0), new(1, 0), new(1, 1), new(0, 1)];
        var record = Sheet(corners, new(3, 0, 0), new(-1, 2, 0));
        var chart = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01));
        var shaped = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01)
        {
            MinimumTriangleAngleRadians = Math.PI / 90,
        });
        await Assert.That(chart.Vertices.Length).IsEqualTo(4);
        await Assert.That(shaped.Vertices.Length).IsEqualTo(4);
        await Assert.That(Quality(chart).LongestSide).IsEqualTo(Math.Sqrt(20)).Within(1e-12);
        var quality = Quality(shaped);
        await Assert.That(quality.LongestSide).IsEqualTo(3).Within(1e-12);
        await Assert.That(shaped.FaceShapingLimits.IsEmpty).IsTrue();
        var native = (await ReadSolidCore())["oblique-shape-quality"];
        await Assert.That(quality.MinimumAngle).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(quality.LongestSide).IsEqualTo(native[1]).Within(1e-12);
    }

    [Test]
    public async Task Should_keep_triangle_quality_and_topology_on_the_sized_box()
    {
        var target = 25 * Math.PI / 180;
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 20, 10, 5));
        var shaped = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01, maximumEdgeLength: 2)
        {
            MinimumTriangleAngleRadians = target,
        });
        var observed = HollowCylinderTests.MeasureMesh(shaped);
        var native = await ReadSolidCore();
        var quality = Quality(shaped);
        await Assert.That(observed.OpenEdges).IsEqualTo((int)native["box-shape"][2]);
        await Assert.That(observed.InvalidEdges).IsEqualTo((int)native["box-shape"][3]);
        await Assert.That(observed.Euler).IsEqualTo((int)native["box-shape"][4]);
        await Assert.That(observed.Area).IsEqualTo(native["box-shape"][5]).Within(1e-9);
        await Assert.That(observed.Volume).IsEqualTo(native["box-shape"][6]).Within(1e-9);
        await Assert.That(quality.LongestSide).IsLessThanOrEqualTo(3 + 1e-9);
        await Assert.That(quality.MinimumAngle).IsGreaterThanOrEqualTo(target - 1e-9);
        await Assert.That(native["box-shape-quality"][0]).IsGreaterThanOrEqualTo(target - 1e-9);
        await Assert.That(shaped.FaceShapingLimits.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_split_an_encroached_edge_once_for_both_incident_faces()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 4, 1, 1));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01)
        {
            MinimumTriangleAngleRadians = 25 * Math.PI / 180,
        });
        var longEdges = mesh.EdgeVertices.Where(edge => Math.Abs(mesh.Vertices[edge[0]].X - mesh.Vertices[edge[^1]].X) == 4)
            .ToArray();
        await Assert.That(longEdges.Length).IsEqualTo(4);
        foreach (var edge in longEdges)
        {
            await Assert.That(edge.Length).IsEqualTo(3);
            await Assert.That(mesh.Vertices[edge[1]].X).IsEqualTo(2);
            for (var segment = 0; segment < 2; segment++)
            {
                var a = edge[segment];
                var b = edge[segment + 1];
                var incident = mesh.Triangles.Where(triangle => Contains(triangle, a) && Contains(triangle, b))
                    .Select(triangle => triangle.Face).Distinct().Count();
                await Assert.That(incident).IsEqualTo(2);
            }
        }
        var native = await ReadSolidCore();
        var quality = Quality(mesh);
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(geometry.OpenEdges).IsEqualTo((int)native["split-box"][2]);
        await Assert.That(geometry.InvalidEdges).IsEqualTo((int)native["split-box"][3]);
        await Assert.That(geometry.Volume).IsEqualTo(native["split-box"][6]).Within(1e-12);
        await Assert.That(quality.MinimumAngle).IsEqualTo(native["split-box-quality"][0]).Within(1e-12);
        await Assert.That(mesh.FaceShapingLimits.IsEmpty).IsTrue();

        static bool Contains(MeshTriangle triangle, int vertex) => triangle.A == vertex || triangle.B == vertex || triangle.C == vertex;
    }

    [Test]
    public async Task Should_insert_model_space_circumcenters_on_a_face_with_an_oblique_chart()
    {
        Coordinate2[] corners = [new(0, 0), new(1, 0), new(1, 1), new(0, 1)];
        var record = Sheet(corners, new(10, 0, 0), new(6, 8, 0));
        var initial = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.05, maximumEdgeLength: 1)
        {
            RefineSurfaceInterior = true,
        });
        var shaped = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.05, maximumEdgeLength: 1)
        {
            MinimumTriangleAngleRadians = 25 * Math.PI / 180,
        });
        var native = await ReadSolidCore();
        var quality = Quality(shaped);
        var geometry = HollowCylinderTests.MeasureMesh(shaped);
        var held = shaped.EdgeVertices.SelectMany(edge => edge).ToHashSet();
        var initialPoints = initial.Vertices.ToHashSet();
        await Assert.That(shaped.Vertices.Where((point, i) => !held.Contains(i) && !initialPoints.Contains(point)).Any()).IsTrue();
        await Assert.That(geometry.Area).IsEqualTo(native["oblique-refined"][5]).Within(1e-10);
        await Assert.That(geometry.InvalidEdges).IsEqualTo((int)native["oblique-refined"][3]);
        await Assert.That(geometry.OpenEdges).IsEqualTo(shaped.EdgeVertices.Sum(edge => edge.Length - 1));
        await Assert.That(quality.MinimumAngle).IsGreaterThan(Quality(initial).MinimumAngle);
        await Assert.That(quality.MinimumAngle).IsGreaterThanOrEqualTo(25 * Math.PI / 180 - 1e-9);
        await Assert.That(native["oblique-refined-quality"][0]).IsGreaterThanOrEqualTo(25 * Math.PI / 180 - 1e-9);
    }

    [Test]
    public async Task Should_retain_a_sharp_boundary_corner_and_report_its_angle()
    {
        Coordinate2[] corners = [new(0, 0), new(1, 0), new(0, 4)];
        var record = Sheet(corners, new(1, 0, 0), new(0, 1, 0));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01)
        {
            MinimumTriangleAngleRadians = Math.PI / 6,
        });
        await Assert.That(mesh.Vertices.Length).IsEqualTo(3);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(1);
        var limit = mesh.FaceShapingLimits.Single();
        await Assert.That(limit.Face).IsEqualTo(0);
        await Assert.That(limit.Reason).IsEqualTo(FaceShapingLimitReason.BoundaryCorner);
        await Assert.That(limit.MinimumAngleRadians).IsEqualTo(Math.Atan(.25)).Within(1e-12);
    }

    [Test]
    public async Task Should_report_an_unreached_angle_when_the_shaping_budget_is_zero()
    {
        Coordinate2[] corners = [new(0, 0), new(4, 0), new(4, 1), new(0, 1)];
        var mesh = BrepTessellator.TessellateAll(Sheet(corners, new(1, 0, 0), new(0, 1, 0)), new BrepTessellationOptions(.01)
        {
            MinimumTriangleAngleRadians = 25 * Math.PI / 180,
            MaximumInteriorPointsPerFace = 0,
        });
        await Assert.That(mesh.Vertices.Length).IsEqualTo(4);
        await Assert.That(mesh.FaceShapingLimits.Single().Reason).IsEqualTo(FaceShapingLimitReason.PointBudget);
        await Assert.That(mesh.FaceShapingLimits.Single().MinimumAngleRadians).IsEqualTo(Math.Atan(.25)).Within(1e-12);
    }

    [Test]
    public async Task Should_shape_the_curved_cylinder_wall_and_keep_the_shared_rims_closed()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 20));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01, maximumEdgeLength: 2)
        {
            MinimumTriangleAngleRadians = 25 * Math.PI / 180,
        });
        var wall = record.Faces.IndexOf(record.Faces.Single(face => face.SurfaceLabel is CylinderSurfaceRecord));
        var observations = await ReadSolidCore();
        var native = observations["cylinder-shape"];
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(geometry.OpenEdges).IsEqualTo((int)native[2]);
        await Assert.That(geometry.InvalidEdges).IsEqualTo((int)native[3]);
        await Assert.That(geometry.Euler).IsEqualTo((int)native[4]);
        await Assert.That(geometry.Area).IsEqualTo(native[5]).Within(6);
        await Assert.That(geometry.Volume).IsEqualTo(native[6]).Within(12);
        await Assert.That(Quality(mesh, wall).MinimumAngle).IsGreaterThanOrEqualTo(Math.PI / 9 - 1e-9);
        await Assert.That(observations["cylinder-shape-wall"][0]).IsGreaterThanOrEqualTo(Math.PI / 9 - 1e-9);
    }

    [Test]
    public async Task Should_fan_both_sphere_poles_with_closed_rings_and_model_space_angles()
    {
        var body = BrepPrimitives.CreateSphere(Frame3d.Identity, 10);
        var mesh = BrepTessellator.TessellateAll(BrepConverter.ToRecord(body), ShapedAtPoles(.01, 2));
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        var observations = await ReadSolidCore();
        var native = observations["sphere-poles"];
        await Assert.That(geometry.OpenEdges).IsEqualTo((int)native[2]);
        await Assert.That(geometry.InvalidEdges).IsEqualTo((int)native[3]);
        await Assert.That(geometry.Euler).IsEqualTo((int)native[4]);
        await Assert.That(geometry.Area).IsEqualTo(native[5]).Within(4);
        await Assert.That(geometry.Volume).IsEqualTo(native[6]).Within(12);
        await CheckFan(mesh, -10, observations["sphere-south-fan"], .01, SphereGap);
        await CheckFan(mesh, 10, observations["sphere-north-fan"], .01, SphereGap);
        await Assert.That(Quality(mesh).MinimumAngle).IsGreaterThanOrEqualTo(Math.PI / 9 - 1e-9);
        await Assert.That(observations["sphere-poles-quality"][0]).IsGreaterThanOrEqualTo(Math.PI / 9 - 1e-9);

        static double SphereGap(Coordinate3 p) => Math.Abs(10 - double.Hypot(double.Hypot(p.X, p.Y), p.Z));
    }

    [Test]
    public async Task Should_fan_the_cone_apex_and_retain_its_welded_seam()
    {
        var body = BrepPrimitives.CreateCone(Frame3d.Identity, 3, 0, 5);
        var mesh = BrepTessellator.TessellateAll(BrepConverter.ToRecord(body), ShapedAtPoles(.025, 1.5));
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        var observations = await ReadSolidCore();
        var native = observations["cone-pole"];
        await Assert.That(geometry.OpenEdges).IsEqualTo((int)native[2]);
        await Assert.That(geometry.InvalidEdges).IsEqualTo((int)native[3]);
        await Assert.That(geometry.Euler).IsEqualTo((int)native[4]);
        await Assert.That(geometry.Area).IsEqualTo(native[5]).Within(.7);
        await Assert.That(geometry.Volume).IsEqualTo(native[6]).Within(.7);
        await CheckFan(mesh, 5, observations["cone-tip-fan"], .025,
            p => Math.Abs(5 * double.Hypot(p.X, p.Y) + 3 * (p.Z - 5)) / Math.Sqrt(34));
    }

    private static BrepTessellationOptions ShapedAtPoles(double tolerance, double size) =>
        new(tolerance, maximumEdgeLength: size) { MinimumTriangleAngleRadians = 25 * Math.PI / 180 };

    private static async Task CheckFan(BrepMesh mesh, double z, double[] native, double chord, Func<Coordinate3, double> gap)
    {
        var pole = Enumerable.Range(0, mesh.Vertices.Length).Single(i => mesh.Vertices[i] == new Coordinate3(0, 0, z));
        var fan = mesh.Triangles.Where(t => t.A == pole || t.B == pole || t.C == pole).ToArray();
        await Assert.That(fan.Length).IsEqualTo((int)native[0]);
        var ring = fan.SelectMany(t => new[] { t.A, t.B, t.C }).Where(index => index != pole).GroupBy(index => index);
        await Assert.That(ring.All(use => use.Count() == 2)).IsTrue();
        await Assert.That(Quality(mesh with { Triangles = [.. fan] }).MinimumAngle).IsGreaterThanOrEqualTo(Math.PI / 9 - 1e-9);
        var turns = fan.Select(t =>
        {
            var pair = new[] { t.A, t.B, t.C }.Where(index => index != pole).ToArray();
            return AngleAt(mesh.Vertices[pole], mesh.Vertices[pair[0]], mesh.Vertices[pair[1]]);
        }).ToArray();
        await Assert.That(turns.Min()).IsEqualTo(native[1]).Within(1e-3);
        await Assert.That(turns.Max()).IsEqualTo(native[2]).Within(1e-3);
        var sag = 0d;
        foreach (var triangle in fan)
        {
            var (a, b, c) = (mesh.Vertices[triangle.A], mesh.Vertices[triangle.B], mesh.Vertices[triangle.C]);
            sag = Math.Max(sag, gap(new((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3, (a.Z + b.Z + c.Z) / 3)));
            sag = Math.Max(sag, Math.Max(gap(Middle(a, b)), Math.Max(gap(Middle(b, c)), gap(Middle(c, a)))));
        }
        await Assert.That(sag).IsLessThanOrEqualTo(chord + 1e-12);

        static Coordinate3 Middle(Coordinate3 a, Coordinate3 b) => new((a.X + b.X) * .5, (a.Y + b.Y) * .5, (a.Z + b.Z) * .5);
    }

    private static BrepRecord Sheet(Coordinate2[] uv, Coordinate3 axisU, Coordinate3 axisV)
    {
        var points = uv.Select(p => new Coordinate3(p.X * axisU.X + p.Y * axisV.X,
            p.X * axisU.Y + p.Y * axisV.Y, 0)).ToArray();
        var edges = new EdgeRecord[uv.Length];
        var trims = new TrimRecord[uv.Length];
        for (var i = 0; i < uv.Length; i++)
        {
            var next = (i + 1) % uv.Length;
            edges[i] = new(new SegmentRecord(points[i], points[next]), 0, 1, i, next, false, null);
            trims[i] = new(i, null, false, new SplineCurve2dRecord(1, [uv[i], uv[next]], [0, 0, 1, 1]));
        }
        var face = FaceRecord.FromPlane(new PlaneSurfaceRecord(default, axisU, axisV),
            new(0, 0, uv.Max(p => p.X), uv.Max(p => p.Y)), [0]);
        return new(BrepRecord.CurrentVersion, [.. points.Select(point => new VertexRecord(point, null))],
            [.. edges], [new([.. trims])], [face], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }

    internal static (double MinimumAngle, double LongestSide) Quality(BrepMesh mesh, int? face = null)
    {
        var smallest = Math.PI;
        var longest = 0d;
        foreach (var triangle in mesh.Triangles)
        {
            if (face.HasValue && triangle.Face != face.Value)
                continue;
            int[] indices = [triangle.A, triangle.B, triangle.C];
            for (var i = 0; i < 3; i++)
            {
                var origin = mesh.Vertices[indices[i]];
                var a = mesh.Vertices[indices[(i + 1) % 3]];
                var b = mesh.Vertices[indices[(i + 2) % 3]];
                smallest = Math.Min(smallest, AngleAt(origin, a, b));
                longest = Math.Max(longest, double.Hypot(double.Hypot(a.X - origin.X, a.Y - origin.Y), a.Z - origin.Z));
            }
        }
        return (smallest, longest);
    }

    private static double AngleAt(Coordinate3 origin, Coordinate3 a, Coordinate3 b)
    {
        var (x, y, z) = (a.X - origin.X, a.Y - origin.Y, a.Z - origin.Z);
        var (p, q, r) = (b.X - origin.X, b.Y - origin.Y, b.Z - origin.Z);
        var sine = double.Hypot(double.Hypot(y * r - z * q, z * p - x * r), x * q - y * p);
        return Math.Atan2(sine, x * p + y * q + z * r);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("mesh_refinement", "TEDTOOLKIT_MESH_REFINEMENT_SOLIDCORE_REFERENCE");
}
