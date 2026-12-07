using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class GetFaceSurfaceTests
{
    private static readonly FaceDomainRecord Domain = new(.2, .15, .8, .75);
    private static readonly FrameRecord Frame = new(default, new(1, 0, 0), new(0, 1, 0));

    /// <summary>Checks position, natural normal, and projection in the chart of the portable face.</summary>
    [Test]
    [Arguments("plane")]
    [Arguments("plane-corner")]
    [Arguments("saddle")]
    [Arguments("fold")]
    [Arguments("cylinder")]
    public async Task Should_match_the_native_chart_and_local_projection(string name)
    {
        var record = CreateFace(name);
        var (parameters, target, seed) = name switch
        {
            "plane" => (new Point2d(.4, .5), new Point3d(13, 1.9, .4), new Point2d(-2, 2)),
            "plane-corner" => (new Point2d(.4, .5), new Point3d(8, 4, -3), new Point2d(.45, .45)),
            "saddle" => (new Point2d(.31, .62), new Point3d(.7, 1.4, 1.2), new Point2d(.7, .25)),
            "fold" => (new Point2d(.5, .6), new Point3d(1.5, 1.5, 1), new Point2d(.64, .4)),
            _ => (new Point2d(.33, .56), new Point3d(3.5, 2, 1.6), new Point2d(.63, .6)),
        };
        var expected = (await ReadNative())[$"face-{name}"];
        var face = BrepOperations.GetFaceSurface(record, new(0));
        var position = face.Evaluate(parameters);
        var hasNormal = face.TryGetNormal(parameters, out var normal);
        var converged = face.TryGetClosestPoint(target, seed, out var closest);

        await Assert.That(hasNormal).IsTrue();
        await Assert.That(converged).IsTrue();
        double[] actual = [face.Label is not null || face.Plane is not null ? 1 : 0,
            face.Domain.Min.X, face.Domain.Max.X, face.Domain.Min.Y, face.Domain.Max.Y,
            position.X, position.Y, position.Z, normal.X, normal.Y, normal.Z, closest.Parameters.X, closest.Parameters.Y,
            closest.Position.X, closest.Position.Y, closest.Position.Z, closest.Distance];
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(2e-12).Because($"query field {i}");
        await Assert.That(closest.Position.OffsetFrom(face.Evaluate(closest.Parameters)).Length).IsLessThan(1e-13);
    }

    /// <summary>Checks that a missing spline chart, invalid index, or nonfinite guess is refused.</summary>
    [Test]
    public async Task Should_refuse_an_undefined_chart_and_nonfinite_inputs()
    {
        var cylinder = CreateFace("cylinder");
        var missingForm = cylinder with { Faces = [cylinder.Faces[0] with { Surface = null }] };
        var expected = (await ReadNative())["face-invalid"];
        await Assert.That(expected[0]).IsEqualTo(1d);
        await Assert.That(expected[1]).IsEqualTo(1d);
        Action undefined = () => BrepOperations.GetFaceSurface(missingForm, new(0));
        Action outside = () => BrepOperations.GetFaceSurface(cylinder, new(1));
        await Assert.That(undefined).Throws<ArgumentException>();
        await Assert.That(outside).Throws<ArgumentOutOfRangeException>();
        var surface = BrepOperations.GetFaceSurface(cylinder, new(0));
        Action guess = () => surface.TryGetClosestPoint(default, new(double.NaN, .5), out _);
        await Assert.That(guess).Throws<ArgumentException>();
    }

    private static BrepRecord CreateFace(string name)
    {
        var face = name switch
        {
            "plane" or "plane-corner" => FaceRecord.FromPlane(new PlaneSurfaceRecord(new(10, 1, 2), new(0, 2, 0), new(0, 0, -3)),
                Domain, [], firstSideIsReversed: true),
            "saddle" => new FaceRecord(new(1, 1, [default, new(0, 3, 0), new(2, 0, 0), new(2, 3, 4)],
                [0, 0, 1, 1], [0, 0, 1, 1], []), [], false, null) { ModeledDomain = Domain },
            "fold" => new FaceRecord(new(1, 1, [default, new(0, 3, 0), new(1, 0, 0), new(1, 3, 0), new(2, 0, 2), new(2, 3, 2)],
                [0, 0, .5, 1, 1], [0, 0, 1, 1], []), [], false, null) { ModeledDomain = Domain },
            _ => new FaceRecord(new(2, 1, [new(3, 0, 0), new(3, 0, 4), new(3, 3, 0), new(3, 3, 4), new(0, 3, 0), new(0, 3, 4)],
                [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, Math.Sqrt(.5), Math.Sqrt(.5), 1, 1]), [], false, null)
                { ModeledDomain = Domain, SurfaceLabel = new CylinderSurfaceRecord(Frame, 3) },
        };
        return new(BrepRecord.CurrentVersion, [], [], [], [face], [], []);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
