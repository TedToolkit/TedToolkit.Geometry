using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class GetFaceSurfaceFeetTests
{
    [Test]
    [Arguments("plane")]
    [Arguments("spline")]
    [Arguments("saddle")]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("sphere")]
    [Arguments("torus")]
    public async Task Should_measure_feet_on_the_definition_beyond_the_face_trims(string kind)
    {
        var (body, face, points) = CreateCase(kind);
        var native = await CurvatureSampleReference.Read();
        var rows = native[$"surface-feet-{kind}"];
        var result = body.GetFaceSurfaceFeet(face, points);
        await Assert.That(result.Length * 7).IsEqualTo(rows.Length);
        for (var i = 0; i < result.Length; i++)
        {
            var at = 7 * i;
            var foot = result[i];
            await Assert.That(foot.HasValue).IsEqualTo(rows[at] != 0).Because($"target {points[i]}");
            if (foot is not { } witness)
                continue;
            var position = witness.Position;
            await Assert.That(position.OffsetFrom(new(rows[at + 3], rows[at + 4], rows[at + 5])).Length).IsLessThan(2e-6);
            await Assert.That(witness.Distance).IsEqualTo(rows[at + 6]).Within(2e-6);
            await Assert.That(witness.Distance).IsEqualTo(position.OffsetFrom(points[i]).Length).Within(1e-10);
            if (kind is "spline" or "saddle")
            {
                await Assert.That(witness.Parameters.X).IsEqualTo(rows[at + 1]).Within(1e-8);
                await Assert.That(witness.Parameters.Y).IsEqualTo(rows[at + 2]).Within(1e-8);
            }
        }

        if (kind == "plane")
        {
            await Assert.That(result[0]!.Value.Parameters).IsEqualTo(new Point2d(3, -4));
            await Assert.That(body.GetFace(face).Surface.ActiveSurfaceBounds.Contains(result[0]!.Value.Parameters)).IsFalse();
        }
        if (kind == "spline")
        {
            await Assert.That(result[0]!.Value.Position.OffsetFrom(new(1.5, .75, 0)).Length).IsLessThan(1e-13);
            await Assert.That(body.GetFace(face).Surface.ActiveSurfaceBounds.Contains(result[0]!.Value.Parameters)).IsFalse();
            await Assert.That(result[^1]).IsNull();
        }
        if (kind == "saddle")
        {
            var expected = new Point3d(.4, .3, .12);
            await Assert.That(result[0]!.Value.Position.OffsetFrom(expected).Length).IsLessThan(1e-8);
            await Assert.That(body.GetFace(face).Surface.ActiveSurfaceBounds.Contains(result[0]!.Value.Parameters)).IsFalse();
        }
        if (kind == "cylinder")
        {
            await Assert.That(result[0]!.Value.Parameters.X).IsEqualTo(1.5 * Math.PI).Within(1e-12);
            await Assert.That(result[0]!.Value.Parameters.Y).IsEqualTo(12).Within(1e-12);
        }

        if (!native.TryGetValue($"ops-surface-gaps-{kind}", out var gaps))
            return;
        var record = BrepConverter.ToRecord(body);
        var targets = points.Select(p => new Coordinate3(p.X, p.Y, p.Z)).ToArray();
        var distances = BrepOperations.GetFaceSurfaceGaps(record, face, targets);
        for (var i = 0; i < distances.Length; i++)
        {
            await Assert.That(distances[i].HasValue).IsEqualTo(gaps[2 * i] != 0);
            if (distances[i] is { } distance)
                await Assert.That(distance).IsEqualTo(gaps[2 * i + 1]).Within(2e-6);
        }
    }

    [Test]
    public async Task Should_validate_a_batch_and_keep_the_closed_support_boundary_tolerance()
    {
        var (body, face, points) = CreateCase("spline");
        var exact = body.GetFaceSurfaceFeet(face, points, modelTolerance: 1e-8);
        await Assert.That(exact[1].HasValue).IsTrue();
        await Assert.That(exact[2]).IsNull();
        await Assert.That(body.GetFaceSurfaceFeet(face, []).Length).IsEqualTo(0);
        Action nonfinite = () => body.GetFaceSurfaceFeet(face, [default, new(0, double.NaN, 0)]);
        await Assert.That(nonfinite).Throws<ArgumentException>();
        Action invalidFace = () => body.GetFaceSurfaceFeet(new(7), points);
        await Assert.That(invalidFace).Throws<ArgumentOutOfRangeException>();
    }

    private static (Brep Body, BrepFaceId Face, Point3d[] Points) CreateCase(string kind)
    {
        var frame = Frame3d.Identity;
        return kind switch
        {
            "plane" => (BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
                new(0, 0, 2, 3)), new(0), [new(3, -4, 2), new(.4, .6, -1)]),
            "spline" => (SplineFace([default, new(0, 3, 0), new(2, 0, 0), new(2, 3, 0)]), new(0),
                [new(1.5, .75, 2), new(2, 1.5, 2), new(2.000003, 1.5, 2), new(2.1, 1.5, 2)]),
            "saddle" => (SplineFace([new(-1, -1, 1), new(-1, 1, -1), new(1, -1, -1), new(1, 1, 1)]), new(0),
                [new(.394, .292, .14)]),
            "cylinder" => Radial<CylinderFaceLabel>(BrepPrimitives.CreateCylinder(frame, 3, 5), [new(0, -5, 12), new(4, 0, -3)]),
            "cone" => Radial<ConeFaceLabel>(BrepPrimitives.CreateCone(frame, 4, 2, 6),
                [new(2, 0, 8), new(-7, 0, -2), new(0, 0, 12), new(0, 0, 13)]),
            "sphere" => Radial<SphereFaceLabel>(BrepPrimitives.CreateSphere(frame, 2), [new(0, 0, 5), new(-3, 4, 0)]),
            _ => Radial<TorusFaceLabel>(BrepPrimitives.CreateTorus(frame, 5, 2), [new(0, -8, 3), new(2, 0, -2)]),
        };

        static (Brep, BrepFaceId, Point3d[]) Radial<T>(Brep body, Point3d[] points) where T : IBrepFaceLabel
        {
            var index = Array.FindIndex(body.Faces.ToArray(), face => face.SurfaceLabel is T);
            return (body, new(index), points);
        }

        static Brep SplineFace(Coordinate3[] controls)
        {
            var face = new FaceRecord(new(1, 1, [.. controls],
                [0, 0, 1, 1], [0, 0, 1, 1], []), [], false, null) { ModeledDomain = new(.2, .25, .6, .7) };
            return BrepConverter.ToKernel(new(BrepRecord.CurrentVersion, [], [], [], [face], [], []));
        }
    }
}
