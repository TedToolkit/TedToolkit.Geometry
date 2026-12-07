using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RoundBoxEdgesTests
{
    /// <summary>Builds the pinned fully rounded cube and reports the cylinders before the spherical corners.</summary>
    [Test]
    public async Task Should_round_the_whole_cube_and_return_cylinders_before_corner_patches()
    {
        var cube = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var source = BrepConverter.ToRecord(cube);
        var before = JsonSerializer.Serialize(source);

        await Assert.That(BrepOperations.TryRoundAllBoxEdges(source, 1, out var result, out var made)).IsTrue();

        var rounded = result!;
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        var rebuilt = BrepConverter.ToKernel(rounded, validateTopology: true);
        await Assert.That(rebuilt.IsManifoldSolid).IsTrue();
        await Assert.That(rebuilt.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((26, 48, 24));
        await Assert.That(rounded.Edges.All(edge => edge.Uses is { } uses && uses.Length == 2)).IsTrue();
        var ids = Enumerable.Range(0, rounded.Faces.Length).Select(index => new BrepFaceId(index));
        var expectedCylinders = ids.Where(id => rounded.Faces[id.Index].SurfaceLabel is CylinderSurfaceRecord);
        var expectedCorners = ids.Where(id => rounded.Faces[id.Index].SurfaceLabel is BallPatchSurfaceRecord);
        await Assert.That(made.Length).IsEqualTo(20);
        var cylinders = made.Take(12);
        var corners = made.Skip(12);
        await Assert.That(cylinders.SequenceEqual(expectedCylinders)).IsTrue();
        await Assert.That(corners.SequenceEqual(expectedCorners)).IsTrue();
        await Assert.That(cylinders.All(id => rounded.Faces[id.Index].SurfaceLabel is CylinderSurfaceRecord { Radius: 1 })).IsTrue();
        var centers = corners.Select(id => rounded.Faces[id.Index].SurfaceLabel).OfType<BallPatchSurfaceRecord>()
            .Where(ball => ball.Radius == 1).Select(ball => ball.Center).ToHashSet();
        var limits = new[] { 1d, 9d };
        var expectedCenters = from x in limits from y in limits from z in limits select new Coordinate3(x, y, z);
        await Assert.That(centers.SetEquals(expectedCenters)).IsTrue();

        var measured = BrepOperations.Measure(rounded, 1e-8);
        await Assert.That(measured.SurfaceArea).IsEqualTo(384 + 52 * Math.PI).Within(1e-7);
        await Assert.That(measured.Volume).IsEqualTo(896 + 76 * Math.PI / 3).Within(1e-7);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    /// <summary>Compares the full rounded-box topology and measures with historical native FilletSession results.</summary>
    [Test]
    [Arguments("regular", false, 1.25)]
    [Arguments("shallow", true, .875)]
    public async Task Should_match_the_archived_closed_rounded_box_geometry(string key, bool shallow, double radius)
    {
        var reference = await SolidCoreReference.ReadObservations("rounded_boxes", "TEDTOOLKIT_ROUNDED_BOXES_SOLIDCORE_REFERENCE");
        var box = shallow ? BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-13, 4, 8)), 11, 7, 3)
            : BrepPrimitives.CreateBox(Frame3d.Identity, 6, 8, 10);

        await Assert.That(BrepOperations.TryRoundAllBoxEdges(BrepConverter.ToRecord(box), radius, out var result, out _)).IsTrue();

        var rounded = result!;
        var expected = reference[key];
        double[] topology = [rounded.Vertices.Length, rounded.Edges.Length, rounded.Faces.Length, rounded.Regions.Length];
        await Assert.That(topology.SequenceEqual(expected[..4])).IsTrue();
        var measured = BrepOperations.Measure(rounded, 1e-8);
        await Assert.That(measured.SurfaceArea).IsEqualTo(expected[7]).Within(1e-7);
        await Assert.That(measured.Volume).IsEqualTo(expected[8]).Within(1e-7);
    }

    /// <summary>Requires the shortest dimension to leave a positive straight span beyond the construction tolerance.</summary>
    [Test]
    [Arguments(.9, 1e-8, true)]
    [Arguments(1d, 1e-8, false)]
    [Arguments(1.1, 1e-8, false)]
    [Arguments(.9999, .001, false)]
    public async Task Should_require_clearance_beyond_twice_the_radius(double radius, double tolerance, bool fits)
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 2, 10));

        var succeeded = BrepOperations.TryRoundAllBoxEdges(source, radius, out var result, out var made, tolerance);

        await Assert.That(succeeded).IsEqualTo(fits);
        await Assert.That(result is not null).IsEqualTo(fits);
        await Assert.That(made.Length).IsEqualTo(fits ? 20 : 0);
    }

    /// <summary>Reports failure with no output faces for a valid solid outside the rectangular construction.</summary>
    [Test]
    public async Task Should_refuse_a_valid_nonrectangular_solid()
    {
        var cylinder = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 8));

        await Assert.That(BrepOperations.TryRoundAllBoxEdges(cylinder, 1, out var result, out var made)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made).IsEmpty();
    }

    /// <summary>Rejects invalid numeric inputs and mismatched portable trim intervals.</summary>
    [Test]
    public async Task Should_reject_invalid_inputs()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));
        var loop = source.Loops[0];
        var trim = loop.Trims[0] with { ParameterInterval = new(.1, .9) };
        var mismatched = source with { Loops = source.Loops.SetItem(0, loop with { Trims = loop.Trims.SetItem(0, trim) }) };

        await Assert.That(() => BrepOperations.TryRoundAllBoxEdges(source, double.NaN, out _, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.TryRoundAllBoxEdges(source, 1, out _, out _, 0))
            .Throws<ArgumentOutOfRangeException>();
        mismatched.ValidateTopology();
        await Assert.That(() => BrepOperations.TryRoundAllBoxEdges(mismatched, 1, out _, out _)).Throws<ArgumentException>();
    }
}
