using System.Collections.Immutable;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormPipePathTests
{
    private static readonly Point3d Origin = default;
    private static readonly Point3d X = new(1, 0, 0);
    private static readonly Point3d Y = new(0, 1, 0);

    [Test]
    public async Task Should_keep_the_native_network_node_path_and_endpoint_order()
    {
        var native = await ReadNative();
        Coordinate3 atX = new(1, 0, 0);
        Coordinate3 atJoint = new(1, 1, 0);
        ImmutableArray<Coordinate3>[] input =
        [
            [default, default, atX],
            [new(1, FormPipePaths3d.JoinTolerance / 2, 0), atJoint],
            [atJoint, default, atJoint],
        ];
        await Assert.That(FormPipePathOperations.TryPrepareNetwork(input, out var network)).IsTrue();
        var output = new List<double> { network!.Nodes.Length, network.Paths.Length };
        output.AddRange(network.Nodes.SelectMany(Values));
        foreach (var pair in network.EndpointNodes)
        {
            output.Add(pair.Start);
            output.Add(pair.End);
        }
        foreach (var path in network.Paths)
        {
            output.Add(path.Length);
            output.AddRange(path.SelectMany(Values));
        }
        await SplineSpaceTests.Match(output.ToArray(), native["network"], "portable prepared network");
        await Assert.That(network.Paths[1][0]).IsEqualTo(network.Paths[0][^1]);
        await Assert.That(network.EndpointNodes[2].Start).IsEqualTo(network.EndpointNodes[2].End);
        await Assert.That(input[1][0].Y).IsGreaterThan(0);
    }

    [Test]
    public async Task Should_refuse_native_network_budget_and_bad_sources_and_orient_ports()
    {
        var native = await ReadNative();
        Point3d[] repeated = [Origin, Origin];
        Point3d[] unbounded = [Origin, new(100_001, 0, 0)];
        Point3d[] nonfinite = [Origin, new(double.NaN, 0, 0)];
        Point3d[] shortPath = [Origin, new(FormPipePaths3d.JoinTolerance * .9, 0, 0)];
        var tooMany = Enumerable.Repeat(X, 16_385).ToArray();
        await SplineSpaceTests.Match([
            Flag(!FormPipePaths3d.TryPrepareNetwork([], out _)), Flag(!FormPipePaths3d.TryPrepareNetwork([repeated], out _)),
            Flag(!FormPipePaths3d.TryPrepareNetwork([unbounded], out _)), Flag(!FormPipePaths3d.TryPrepareNetwork([nonfinite], out _)),
            Flag(!FormPipePaths3d.TryPrepareNetwork([shortPath], out _)), Flag(!FormPipePaths3d.TryPrepareNetwork([tooMany, tooMany], out _)),
        ], native["network-refusals"], "network bounds");
        var tangent = new Vector3d(1, -4, 2);
        await Assert.That(FormPipePaths3d.TryOrientPortTangent(tangent, FormPipePathEnd.Start, out var start)).IsTrue();
        await Assert.That(FormPipePaths3d.TryOrientPortTangent(tangent, FormPipePathEnd.End, out var end)).IsTrue();
        await SplineSpaceTests.Match([
            start.X, start.Y, start.Z, end.X, end.Y, end.Z,
            Flag(!FormPipePaths3d.TryOrientPortTangent(tangent, (FormPipePathEnd)2, out _)),
            Flag(!FormPipePaths3d.TryOrientPortTangent(default, FormPipePathEnd.Start, out _)),
        ], native["outward"], "directed ports");
    }

    [Test]
    public async Task Should_trim_and_sample_native_paths_at_arc_distance_in_stable_order()
    {
        var native = await ReadNative();
        Point3d[] path = [Origin, new(2, 0, 0), new(2, 3, 0), new(6, 3, 0)];
        await Assert.That(FormPipePaths3d.TryGetLength(path, out var length)).IsTrue();
        await Assert.That(FormPipePaths3d.TryTrim(path, 1.5, 2, out var retained)).IsTrue();
        await SplineSpaceTests.Match([length, .. retained.SelectMany(Values)], native["trim"], "both trim distances");
        await Assert.That(FormPipePaths3d.TryGetLength(retained, out var trimmedLength)).IsTrue();
        await Assert.That(trimmedLength).IsEqualTo(5.5);

        Point3d[] shortPath = [Origin, new(2, 0, 0)];
        Point3d[] backwards = [new(2, 6, 0), new(2, 0, 0)];
        await Assert.That(FormPipePaths3d.TrySample([new(shortPath), new(backwards, false)], 2, 0, out var weighted)).IsTrue();
        await SplineSpaceTests.Match(weighted.SelectMany(Values).ToArray(), native["samples-reversed"], "length weighted intervals");
        Point3d[] a = [Origin, X];
        Point3d[] b = [X, new(2, 0, 0)];
        await Assert.That(FormPipePaths3d.TrySample([new(a), new(b)], 1, 3, out var tied)).IsTrue();
        await SplineSpaceTests.Match(tied.SelectMany(Values).ToArray(), native["samples-tie"], "stable tie");
        await Assert.That(weighted.Count(p => p == new Point3d(2, 0, 0))).IsEqualTo(1);

        Point3d[] collapsed = [Origin, Origin];
        await SplineSpaceTests.Match([
            Flag(!FormPipePaths3d.TryGetLength([Origin], out _)), Flag(!FormPipePaths3d.TryTrim(path, -1, 0, out _)),
            Flag(!FormPipePaths3d.TryTrim([Origin, new(10, 0, 0)], 4, 5, out _)),
            Flag(!FormPipePaths3d.TrySample([new(collapsed)], 1, 0, out _)),
            Flag(!FormPipePaths3d.TrySample([new(path)], 0, 0, out _)),
            Flag(!FormPipePaths3d.TrySample([new(path)], 1, 4, out _)),
        ], native["path-refusals"], "invalid path distances and sample counts");
    }

    [Test]
    public async Task Should_measure_native_junction_clearance_and_reject_shallow_or_excess_branches()
    {
        var native = await ReadNative();
        var axis = Branch(X, 2);
        await Assert.That(FormPipePaths3d.TryGetJunctionClearance([], out var empty)).IsTrue();
        await Assert.That(FormPipePaths3d.TryGetJunctionClearance([axis, Branch(new(-1, 0, 0), 4)], out var opposite)).IsTrue();
        await Assert.That(FormPipePaths3d.TryGetJunctionClearance([axis, Branch(Y, 3)], out var square)).IsTrue();
        await Assert.That(FormPipePaths3d.TryGetJunctionClearance([axis, Branch(Angle(10.1), 2)], out var shallow)).IsTrue();
        await SplineSpaceTests.Match([
            empty, opposite, square, shallow,
            Flag(!FormPipePaths3d.TryGetJunctionClearance([axis, Branch(Angle(9.9), 2)], out _)),
            Flag(!FormPipePaths3d.TryGetJunctionClearance(Enumerable.Repeat(axis, 7).ToArray(), out _)),
            Flag(!FormPipePaths3d.TryGetJunctionClearance([Branch(X, .09)], out _)),
            Flag(!FormPipePaths3d.TryGetJunctionClearance([Branch(Origin, .1)], out _)),
        ], native["clearance"], "branch angle and diameter budgets");
        await Assert.That(shallow).IsGreaterThan(square);
        await Assert.That(FormPipePaths3d.SupportsBranchCount(6)).IsTrue();
        await Assert.That(FormPipePaths3d.SupportsBranchCount(7)).IsFalse();

        static Point3d Angle(double degrees)
        {
            var (sin, cos) = Math.SinCos(degrees * Math.PI / 180);
            return new(cos, sin, 0);
        }
    }

    private static PipeBranchChord Branch(Point3d end, double diameter) => new(new(Origin, end), diameter);
    private static double[] Values(Point3d point) => [point.X, point.Y, point.Z];
    private static double[] Values(Coordinate3 point) => [point.X, point.Y, point.Z];
    private static double Flag(bool condition) => condition ? 1 : 0;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("form_pipe_paths", "TEDTOOLKIT_FORM_PIPE_PATHS_REFERENCE");
}
