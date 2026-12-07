using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundBoxCornerTests
{
    private const double Radius = 1.25;
    private static readonly double[] Lengths = [6, 8, 10];

    /// <summary>Returns the requested cylinders in order and their shared spherical octant on a closed body.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_round_three_incident_edges_and_return_the_corner_patch_last(bool moved)
    {
        var frame = Frame3d.Identity;
        if (moved)
            await Assert.That(Frame3d.TryCreate(new(2, -6, 9), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var source = BrepPrimitives.CreateBox(frame, Lengths[0], Lengths[1], Lengths[2]);
        var record = BrepConverter.ToRecord(source);
        var original = JsonSerializer.Serialize(record);
        Point3d corner = moved ? new(6, 0, 10) : default;
        Vector3d[] inward = [new(moved ? -1 : 1, 0, 0), new(0, 1, 0), new(0, 0, moved ? -1 : 1)];
        int[] order = moved ? [1, 2, 0] : [2, 0, 1];
        var rounds = order.Select(axis => new BrepEdgeRound(Pick(source, frame.ToWorld(corner.Along(inward[axis], Lengths[axis] / 2))), Radius)).ToArray();
        var expectedCenter = frame.ToWorld(corner.Along(inward[0].Add(inward[1]).Add(inward[2]), Radius));

        await Assert.That(BrepOperations.TryRoundBoxCorner(record, rounds, out var result, out var made)).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedBoxEdges(record, rounds, out _, out _)).IsFalse();

        var rounded = result!;
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(rounded, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((10, 21, 13));
        await Assert.That(made.Length).IsEqualTo(4);
        await Assert.That(made.Distinct().Count()).IsEqualTo(4);
        await Assert.That(rounded.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord)).IsEqualTo(3);
        await Assert.That(rounded.Faces.Count(face => face.SurfaceLabel is BallPatchSurfaceRecord)).IsEqualTo(1);
        await Assert.That(rounded.Edges.All(edge => edge.Uses is { } uses && uses.Length == 2)).IsTrue();

        var ball = (BallPatchSurfaceRecord)rounded.Faces[made[3].Index].SurfaceLabel!;
        await Assert.That(ball.Radius).IsEqualTo(Radius);
        await Assert.That(new Point3d(ball.Center.X, ball.Center.Y, ball.Center.Z).OffsetFrom(expectedCenter).Length).IsLessThan(1e-9);
        await Assert.That(body.GetFace(made[3]).TryGetBallPatch(out _)).IsTrue();
        var ballEdges = FaceEdges(rounded, made[3]).ToArray();
        await Assert.That(ballEdges.Length).IsEqualTo(3);
        for (var i = 0; i < 3; i++)
        {
            var label = (CylinderSurfaceRecord)rounded.Faces[made[i].Index].SurfaceLabel!;
            await Assert.That(label.Radius).IsEqualTo(Radius);
            var axis = frame.ToWorld(inward[order[i]]);
            var cylinder = FrameConverter.ToKernel(label.Frame);
            await Assert.That(cylinder.ZAxis.Cross(axis).Length).IsLessThan(1e-9);
            await Assert.That(expectedCenter.OffsetFrom(cylinder.Origin).Cross(axis).Length).IsLessThan(1e-9);

            var common = FaceEdges(rounded, made[i]).Intersect(ballEdges).ToArray();
            await Assert.That(common.Length).IsEqualTo(1);
            var seam = body.Edges[common[0]];
            var radial = seam.Curve.Evaluate(seam.Interval.Midpoint).OffsetFrom(expectedCenter);
            await Assert.That(radial.Length).IsEqualTo(Radius).Within(1e-9);
            await Assert.That(Math.Abs(radial.Dot(axis))).IsLessThan(1e-9);
        }

        // Outside the corner cube, each section loses a square minus a quarter disk. Inside it, an octant remains.
        var square = Radius * Radius;
        var sections = Lengths.Sum() - 3 * Radius;
        var endCut = square * (1 - Math.PI / 4);
        var area = 376 - 2 * Radius * Lengths.Sum() + 3 * square - 3 * endCut +
            Math.PI / 2 * Radius * sections + Math.PI / 2 * square;
        var volume = 480 - sections * endCut - Radius * square * (1 - Math.PI / 6);
        var measured = BrepOperations.Measure(rounded, 1e-8);
        await Assert.That(measured.SurfaceArea).IsEqualTo(area).Within(376e-7);
        await Assert.That(measured.Volume).IsEqualTo(volume).Within(480e-7);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);
    }

    /// <summary>Refuses mixed radii, an omitted incident edge, disjoint edges, and a selected spline carrier.</summary>
    [Test]
    [Arguments("unequal")]
    [Arguments("mitre")]
    [Arguments("disjoint")]
    [Arguments("spline")]
    public async Task Should_refuse_requests_outside_the_exact_corner(string kind)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, Lengths[0], Lengths[1], Lengths[2]);
        var record = BrepConverter.ToRecord(source);
        var x = new BrepEdgeRound(Pick(source, new(3, 0, 0)), Radius);
        var y = new BrepEdgeRound(Pick(source, new(0, 4, 0)), Radius);
        var z = new BrepEdgeRound(Pick(source, new(0, 0, 5)), Radius);
        BrepEdgeRound[] rounds = kind switch
        {
            "unequal" => [x, y, new(z.Edge, 1.5)],
            "mitre" => [x, y],
            "disjoint" => [x, y, new(Pick(source, new(6, 8, 5)), Radius)],
            "spline" => [x, y, z],
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
        if (kind == "spline")
        {
            var form = BrepConverter.WithAnalyticEdgeForm(record.Edges[z.Edge.Index]);
            record = record with { Edges = record.Edges.SetItem(z.Edge.Index, form) };
            record.ValidateTopology(requireMatchingTrimParameters: true);
        }

        await Assert.That(BrepOperations.TryRoundBoxCorner(record, rounds, out var result, out var made)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
    }

    private static IEnumerable<int> FaceEdges(BrepRecord record, BrepFaceId face) =>
        record.Loops[record.Faces[face.Index].Loops.Single()].Trims.Where(trim => trim.Edge.HasValue).Select(trim => trim.Edge!.Value);

    private static BrepEdgeId Pick(Brep source, Point3d midpoint)
    {
        for (var i = 0; i < source.Edges.Length; i++)
        {
            var edge = source.Edges[i];
            if (edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length <= 1e-9)
                return new(i);
        }
        throw new InvalidOperationException("The source edge is missing.");
    }
}
