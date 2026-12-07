using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class PlanarFaceTests
{
    private static readonly FaceDomainRecord Modeled = new(-2, -1, 3, 4);
    private static readonly Bounds2d Trimmed = new(-1, 0, 2, 2);

    [Test]
    public async Task Should_preserve_native_planar_charts_and_trimmed_geometry()
    {
        var rust = await SolidCoreReference.ReadObservations("planar_face", "TEDTOOLKIT_PLANAR_FACE_SOLIDCORE_REFERENCE");
        (string Name, PlanarSurfaceRecord Plane, double Skew)[] cases =
        [
            ("axes", new PlaneSurfaceRecord(new(4, -2, 1), new(2, 0, 0), new(0, 3, 4)), 0),
            ("points", new PlaneThroughPointsRecord(new(4, -2, 1), new(6, -2, 1), new(5, 1, 5)), 1),
        ];

        foreach (var item in cases)
        {
            var plane = (PlanarSurface3d)SurfaceConverter.ToKernel(item.Plane);
            var built = BrepPrimitives.CreatePlanarRectangle(plane, Trimmed);
            var original = BrepConverter.ToRecord(built);
            await Assert.That(original.Faces[0].Plane).IsEqualTo(item.Plane);
            await Assert.That(original.Faces[0].Surface).IsNull();
            var record = original with { Faces = [original.Faces[0] with { ModeledDomain = Modeled }] };
            var json = JsonSerializer.Serialize(record);
            var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!);
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body.Copy()))).IsEqualTo(json);
            var face = body.GetFace(new(0));
            await Assert.That(face.Surface.DomainU).IsEqualTo((-2d, 3d));
            await Assert.That(face.Surface.DomainV).IsEqualTo((-1d, 4d));
            await Assert.That(face.Plane!.DefiningPoints).IsEqualTo(plane.DefiningPoints);

            for (var i = 0; i < 3; i++)
            {
                var key = $"{item.Name}-{i}";
                var reference = rust[key];
                var (u, v) = (reference[0], reference[1]);
                var sample = face.Surface.EvaluateWithDerivatives(u, v);
                var expected = new Point3d(4 + 2 * u + item.Skew * v, -2 + 3 * v, 1 + 4 * v);
                await GeometryAssert.Close(Distance(sample.Point, expected), 0, key + " affine definition");
                double[] values = [u, v, sample.Point.X, sample.Point.Y, sample.Point.Z, sample.DerivativeU.X,
                    sample.DerivativeU.Y, sample.DerivativeU.Z, sample.DerivativeV.X, sample.DerivativeV.Y, sample.DerivativeV.Z];
                for (var coordinate = 0; coordinate < values.Length; coordinate++)
                {
                    await GeometryAssert.Close(values[coordinate], reference[coordinate], key + " SolidCore");
                }
            }
            await AssertTrimLifts(body, face);
            var area = BrepOperations.Measure(record).SurfaceArea;
            await GeometryAssert.Close(area, 60, item.Name + " trimmed area");
            var referenceMesh = rust[$"{item.Name}-mesh"];
            await Assert.That(referenceMesh.AsSpan(2, 3).SequenceEqual(new[] { 4d, 0d, 1d })).IsTrue();
            await GeometryAssert.Close(area, referenceMesh[5], item.Name + " SolidCore mesh area");
            var nativeBody = rust[$"{item.Name}-body"];
            if (item.Skew == 0)
            {
                await Assert.That(nativeBody.AsSpan(0, 4).SequenceEqual(new[] { 1d, 4d, 4d, 1d })).IsTrue();
                await GeometryAssert.Close(area, nativeBody[4], item.Name + " SolidCore kernel area");
            }
            else
                await Assert.That(nativeBody[0]).IsEqualTo(0d);

            var transform = new Transform3d(new(3, 4, 5), new(-2, 0, 0), new(0, 3, 0), new(0, 0, 1));
            var moved = body.Transform(transform);
            var movedFace = moved.GetFace(new(0));
            await Assert.That(movedFace.Plane!.Evaluate(.25, .75)).IsEqualTo(transform.Transform(plane.Evaluate(.25, .75)));
            var movedRecord = BrepConverter.ToRecord(moved);
            await Assert.That(movedRecord.Faces[0].Plane!.GetType()).IsEqualTo(item.Plane.GetType());
            await Assert.That(movedRecord.Faces[0].ModeledDomain).IsEqualTo(Modeled);
            await AssertTrimLifts(moved, movedFace);
        }
    }

    [Test]
    public async Task Should_measure_and_mesh_a_closed_body_with_direct_planar_supports()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var shear = new Transform3d(new(1, 2, 3), new(1, 0, 0), new(.5, 1, 0), new(0, 0, 1));
        var body = box.Transform(shear);
        var splineRecord = BrepConverter.ToRecord(body);
        var planes = ImmutableArray.CreateBuilder<FaceRecord>(body.Faces.Length);
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var support = body.GetFace(new(i)).Surface;
            var (uStart, uEnd) = support.DomainU;
            var (vStart, vEnd) = support.DomainV;
            var (point, u, v) = support.EvaluateWithDerivatives(uStart, vStart);
            Coordinate3 origin = new(point.X - u.X * uStart - v.X * vStart, point.Y - u.Y * uStart - v.Y * vStart,
                point.Z - u.Z * uStart - v.Z * vStart);
            var plane = new PlaneSurfaceRecord(origin, new(u.X, u.Y, u.Z), new(v.X, v.Y, v.Z));
            var old = splineRecord.Faces[i];
            planes.Add(FaceRecord.FromPlane(plane, new(uStart, vStart, uEnd, vEnd), old.Loops, old.FirstSideIsReversed, old.MassAttribute));
        }
        var directRecord = splineRecord with { Faces = planes.MoveToImmutable() };
        await Assert.That(BrepConverter.ToKernel(directRecord).IsManifoldSolid).IsTrue();
        var measures = BrepOperations.Measure(directRecord);
        await GeometryAssert.Close(measures.SurfaceArea, 28 + 12 * Math.Sqrt(5), "sheared box area");
        await GeometryAssert.Close(measures.Volume, 24, "sheared box volume");

        var mesh = BrepTessellator.Tessellate(directRecord);
        var legacyMesh = BrepTessellator.Tessellate(splineRecord);
        await Assert.That(mesh.Vertices.Length).IsEqualTo(8);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(12);
        await Assert.That(mesh.Vertices.AsSpan().SequenceEqual(legacyMesh.Vertices.AsSpan())).IsTrue();
        await Assert.That(mesh.Triangles.AsSpan().SequenceEqual(legacyMesh.Triangles.AsSpan())).IsTrue();
        for (var i = 0; i < mesh.EdgeVertices.Length; i++)
            await Assert.That(mesh.EdgeVertices[i].AsSpan().SequenceEqual(legacyMesh.EdgeVertices[i].AsSpan())).IsTrue();
    }

    [Test]
    public async Task Should_reject_invalid_planar_face_definitions()
    {
        var original = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 3));
        var spline = original.Faces[0];
        var plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        var direct = FaceRecord.FromPlane(plane, new(0, 0, 2, 3), spline.Loops);
        FaceRecord[] invalid =
        [
            direct with { ModeledDomain = null },
            direct with { ModeledDomain = new(1, 0, 1, 3) },
            direct with { ModeledDomain = new(0, 0, 2, double.PositiveInfinity) },
            direct with { Surface = spline.Surface },
            direct with { SurfaceLabel = new BallPatchSurfaceRecord(default, 1) },
            direct with { Plane = plane with { AxisV = new(1, 0, 0) } },
        ];
        foreach (var face in invalid)
        {
            Func<Brep> import = () => BrepConverter.ToKernel(original with { Faces = [face] });
            await Assert.That(import).Throws<ArgumentException>();
        }
    }

    private static async Task AssertTrimLifts(Brep body, BrepFace face)
    {
        var loop = face.Loops[0];
        for (var i = 0; i < body.GetLoop(loop).TrimCount; i++)
        {
            var trim = body.GetLoopTrim(new(new(0), false), loop, i);
            var uv = trim.ParameterCurve.Evaluate(.375);
            var point = face.Surface.Evaluate(uv.X, uv.Y);
            var edgePoint = body.GetEdge(trim.Edge!.Value).Curve.Evaluate(.375);
            await GeometryAssert.Close(Distance(point, edgePoint), 0, $"trim {i} lifts to its edge");
        }
    }

    private static double Distance(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
}
