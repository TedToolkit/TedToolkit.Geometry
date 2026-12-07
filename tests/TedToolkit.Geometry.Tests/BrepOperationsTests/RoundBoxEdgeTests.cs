using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RoundBoxEdgeTests
{
    /// <summary>Rounds the pinned cube edge and emits the cylindrical face and a closed radial record.</summary>
    [Test]
    public async Task Should_return_the_round_face_and_keep_the_source_record()
    {
        var cube = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var source = BrepConverter.ToRecord(cube);
        var selected = Pick(cube, new(5, 0, 0));
        var original = JsonSerializer.Serialize(source);

        await Assert.That(BrepOperations.TryRoundBoxEdge(source, selected, 1, out var result, out var roundFace)).IsTrue();

        var rounded = result!;
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        var rebuilt = BrepConverter.ToKernel(rounded, validateTopology: true);
        await Assert.That(rebuilt.IsManifoldSolid).IsTrue();
        await Assert.That(rebuilt.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((7, 15, 10));
        await Assert.That(rounded.Edges.All(edge => edge.Uses is { } uses && uses.Length == 2)).IsTrue();
        await Assert.That(rounded.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord)).IsEqualTo(1);
        var cylinder = (CylinderSurfaceRecord)rounded.Faces[roundFace.Index].SurfaceLabel!;
        await Assert.That(cylinder.Radius).IsEqualTo(1d).Within(1e-12);
        var frame = FrameConverter.ToKernel(cylinder.Frame);
        await Assert.That(frame.ZAxis.Cross(new(1, 0, 0)).Length).IsLessThan(1e-9);
        await Assert.That(new Point3d(5, 1, 1).OffsetFrom(frame.Origin).Cross(frame.ZAxis).Length).IsLessThan(1e-9);
        await Assert.That(rebuilt.GetVolume(1e-8)).IsEqualTo(1000 - 10 * (1 - Math.PI / 4)).Within(1e-7);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
    }

    /// <summary>Replays the topology and measures from the historical native FilletSession box captures.</summary>
    [Test]
    [Arguments("single", false, .75)]
    [Arguments("wide", true, 4d)]
    public async Task Should_match_the_archived_single_edge_round_geometry(string key, bool alongY, double radius)
    {
        var reference = await SolidCoreReference.ReadObservations("selected_box_rounds", "TEDTOOLKIT_SELECTED_BOX_ROUNDS_SOLIDCORE_REFERENCE");
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 6, 8, 10);
        var edge = Pick(box, alongY ? new(0, 4, 0) : new(0, 0, 5));

        await Assert.That(BrepOperations.TryRoundBoxEdge(BrepConverter.ToRecord(box), edge, radius,
            out var result, out _)).IsTrue();

        var rounded = result!;
        var expected = reference[key];
        double[] topology = [rounded.Vertices.Length, rounded.Edges.Length, rounded.Faces.Length, rounded.Regions.Length];
        await Assert.That(topology.SequenceEqual(expected[..4])).IsTrue();
        var measured = BrepOperations.Measure(rounded, 1e-8);
        await Assert.That(measured.SurfaceArea).IsEqualTo(expected[7]).Within(1e-7);
        await Assert.That(measured.Volume).IsEqualTo(expected[8]).Within(1e-7);
    }

    /// <summary>Checks the native narrow-box fit and refusal against the full available support width.</summary>
    [Test]
    [Arguments(1.5, true)]
    [Arguments(3d, false)]
    public async Task Should_admit_the_radius_only_while_the_planar_supports_fit(double radius, bool fits)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 2, 10);
        var source = BrepConverter.ToRecord(box);
        var edge = Pick(box, new(5, 0, 10));

        var succeeded = BrepOperations.TryRoundBoxEdge(source, edge, radius, out var rounded, out _);

        await Assert.That(succeeded).IsEqualTo(fits);
        await Assert.That(rounded is not null).IsEqualTo(fits);
    }

    /// <summary>Leaves a valid cylinder unrounded because the portable operation requires a rectangular solid.</summary>
    [Test]
    public async Task Should_refuse_a_valid_nonrectangular_solid()
    {
        var cylinder = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 8));

        await Assert.That(BrepOperations.TryRoundBoxEdge(cylinder, new(0), 1, out var result, out _)).IsFalse();
        await Assert.That(result).IsNull();
    }

    /// <summary>Rejects an invalid source edge and an invalid radius through the portable API.</summary>
    [Test]
    public async Task Should_reject_an_out_of_range_edge_or_a_nonfinite_radius()
    {
        var box = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));

        await Assert.That(() => BrepOperations.TryRoundBoxEdge(box, new(box.Edges.Length), 1, out _, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.TryRoundBoxEdge(box, new(0), double.NaN, out _, out _))
            .Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Rejects a shortened UV trim traversing an unshortened spatial edge.</summary>
    [Test]
    public async Task Should_reject_a_trim_interval_that_does_not_match_its_edge()
    {
        var cube = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var source = BrepConverter.ToRecord(cube);
        var loop = source.Loops[0];
        var trim = loop.Trims[0] with { ParameterInterval = new(.1, .9) };
        var mismatched = source with { Loops = source.Loops.SetItem(0, loop with { Trims = loop.Trims.SetItem(0, trim) }) };

        mismatched.ValidateTopology();
        await Assert.That(() => BrepOperations.TryRoundBoxEdge(mismatched, Pick(cube, new(5, 0, 0)), 1, out _, out _))
            .Throws<ArgumentException>();
    }

    private static BrepEdgeId Pick(Brep body, Point3d midpoint)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            if (edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length <= 1e-9)
                return new(i);
        }
        throw new InvalidOperationException("The box edge is missing.");
    }
}
