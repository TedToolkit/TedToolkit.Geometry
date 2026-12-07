using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class DogboneFacePickTests
{
    /// <summary>Returns native nearest-face picks in portable order, including the trimmed floor, tie and reach boundaries.</summary>
    [Test]
    public async Task Should_pick_the_nearest_trimmed_face_in_record_order()
    {
        // solidcore-ops/src/dogbone_tests.rs::a_pick_means_the_exact_face_nearest_it.
        var tool = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(10, 8, 4)), 20, 14, 7);
        var pocket = CreatePocket(tool);
        var body = BrepConverter.ToKernel(pocket, validateTopology: true);
        var floor = FaceOn(body, static bounds => bounds.Z, 4);
        var wall = FaceOn(body, static bounds => bounds.X, 10);
        BrepFaceId? tie = floor.Index < wall.Index ? floor : wall;

        var picked = BrepOperations.PickDogboneFaces(pocket,
            [new(20, 15, 4), new(10.5, 15, 4.2), new(10.2, 15, 4.5), new(9, 15, 4.5), new(100, 100, 100), new(10, 15, 4)], 2);
        BrepFaceId?[] expected = [floor, floor, wall, wall, null, tie];
        await Assert.That(picked.SequenceEqual(expected)).IsTrue();

        var atReach = BrepOperations.PickDogboneFaces(pocket, [new(20, 15, 4.25), new(20, 15, 4.5)], .25);
        await Assert.That(atReach[0]).IsEqualTo((BrepFaceId?)floor);
        await Assert.That(atReach[1].HasValue).IsFalse();
        var onEdge = BrepOperations.PickDogboneFaces(pocket, [new(10, 15, 4)], 0);
        await Assert.That(onEdge[0]).IsEqualTo(tie);

        var options = new DogboneBodyOptions(new(1.5, new DogboneStyle.Normal()));
        var plan = BrepOperations.PlanDogboneReliefs(pocket, options, faces: [picked[0]!.Value]);
        await Assert.That(plan.Tools.Length).IsEqualTo(4);
        await Assert.That(plan.Skipped.IsEmpty).IsTrue();
    }

    /// <summary>Separates picks near a cylindrical wall from nearer picks on the flat floor using the exact wall radius.</summary>
    [Test]
    public async Task Should_pick_the_exact_circular_pocket_wall_instead_of_a_faceted_surrogate()
    {
        // solidcore-ops/src/dogbone_tests.rs::a_pick_beside_a_round_wall_is_decided_on_the_exact_wall.
        var tool = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(20, 15, 4)), 5, 7);
        var pocket = CreatePocket(tool);
        var body = BrepConverter.ToKernel(pocket, validateTopology: true);
        var floor = FaceOn(body, static bounds => bounds.Z, 4);
        var wall = new BrepFaceId(Enumerable.Range(0, pocket.Faces.Length)
            .Single(i => pocket.Faces[i].SurfaceLabel is CylinderSurfaceRecord { Radius: 5 }));
        (double Cosine, double Sine)[] directions = [(1, 0), (0, 1), (.6, .8), (-.8, .6), (-.6, -.8), (.28, -.96)];
        var points = new Coordinate3[2 * directions.Length];
        for (var i = 0; i < directions.Length; i++)
        {
            var (c, s) = directions[i];
            points[2 * i] = new(20 + 4.9 * c, 15 + 4.9 * s, 4.08);
            points[2 * i + 1] = new(20 + 4.9 * c, 15 + 4.9 * s, 4.12);
        }

        var picked = BrepOperations.PickDogboneFaces(pocket, points, 2);

        await Assert.That(picked.Length).IsEqualTo(points.Length);
        for (var i = 0; i < directions.Length; i++)
        {
            await Assert.That(picked[2 * i]).IsEqualTo((BrepFaceId?)floor).Because($"Floor towards {directions[i]}");
            await Assert.That(picked[2 * i + 1]).IsEqualTo((BrepFaceId?)wall).Because($"Wall towards {directions[i]}");
        }
    }

    /// <summary>Preserves empty results and refuses the invalid batch sizes and coordinates in the native picker.</summary>
    [Test]
    public async Task Should_validate_the_portable_pick_batch()
    {
        var stock = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 10));

        await Assert.That(BrepOperations.PickDogboneFaces(stock, [], 0)).IsEmpty();
        foreach (var reach in new[] { -1d, double.NaN, double.PositiveInfinity })
            await Assert.That(() => BrepOperations.PickDogboneFaces(stock, [new(20, 15, 4)], reach)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.PickDogboneFaces(stock, [new(20, 15, 4), new(double.NaN, 0, 0)], 2))
            .Throws<ArgumentException>();
        var many = new Coordinate3[10_001];
        await Assert.That(() => BrepOperations.PickDogboneFaces(stock, many, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.PickDogboneFaces(stock, [new(20, 15, 4)], 1, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static BrepRecord CreatePocket(Brep tool)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 10);
        var pocket = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(stock), BrepConverter.ToRecordWithRadialUses(tool),
            BrepBooleanOperation.Difference);
        pocket.ValidateTopology(requireMatchingTrimParameters: true);
        return pocket;
    }

    private static BrepFaceId FaceOn(Brep body, Func<Bounds3d, ParameterInterval> coordinate, double level) =>
        Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).Single(face =>
        {
            var interval = coordinate(body.GetFaceBounds(face, modelTolerance: 0));
            return Math.Abs(interval.Min - level) < 1e-9 && Math.Abs(interval.Max - level) < 1e-9;
        });
}
