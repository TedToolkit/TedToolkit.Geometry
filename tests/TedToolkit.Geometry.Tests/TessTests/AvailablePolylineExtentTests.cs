// Adapts solidcore-tess/src/mesher/size.rs::extent and solidcore/src/eval/curve.rs::leader.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class AvailablePolylineExtentTests
{
    private const double Chord = .01;
    private const double Length = 8;
    private static readonly Coordinate3 GoodStart = new(0, -2, -2);
    private static readonly Coordinate3 GoodEnd = new(Length, -2, -2);
    private static readonly Coordinate3 Origin = default;
    private static readonly Coordinate3 Corner = new(5, 0, 0);
    private static readonly Coordinate3 Finish = new(0, 5, 2);

    /// <summary>Sizes the surviving wire from finite, clamped polyline probes and keeps the refused edge empty.</summary>
    [Test]
    [Arguments("ascending", 5)]
    [Arguments("reversed", 5)]
    [Arguments("outside", 5)]
    [Arguments("nonfinite", 4)]
    [Arguments("default-points", 4)]
    [Arguments("nonfinite-point", 5)]
    public async Task Should_use_native_polyline_quartiles_for_available_mesh_sizing(string scenario, int expected)
    {
        // Exact curve from tests/Reference/SolidCore/src/sweep_record_curves.rs, assembled into two wires.
        var profile = new PolylineRecord([Origin, Corner, new(5, 5, 0), Finish]);
        var edge = new EdgeRecord(profile, 0, 3, 2, 3, false, null) { Uses = [] };
        var isolated = new BrepRecord(BrepRecord.CurrentVersion, [new(Origin, null), new(Finish, null)],
            [edge with { StartVertex = 0, EndVertex = 1 }], [], [], [new ShellRecord([], [0])], [new RegionRecord(true, false, [new(0, false)])]);
        isolated.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(isolated, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var held = body.CheckEdgeGeometry(new(0));
        await Assert.That((held.StartGap, held.EndGap)).IsEqualTo(((double?)0, (double?)0));
        await Assert.That(held.ApproximateLength!.Value).IsEqualTo(10 + Math.Sqrt(29)).Within(1e-12);

        var curve = CurveConverter.ToKernel(profile);
        Coordinate3[] basePoints = [GoodStart, GoodEnd, Origin, Finish, new(2, -2, -2), new(4, -2, -2), new(6, -2, -2)];
        Coordinate3[] full = [new(3.75, 5, .5), new(5, 2.5, 0), new(3.75, 0, 0)];
        Coordinate3[] clamped = [Finish, Corner, Origin]; // Raw stations 3.5, 1 and -1.5 on [6,-4].
        var parameters = new[] { 2.25, 1.5, .75 };
        await Assert.That(parameters.Select(t =>
        {
            var p = curve.Evaluate(t);
            return new Coordinate3(p.X, p.Y, p.Z);
        }).SequenceEqual(full)).IsTrue();
        await Assert.That(NativeCount(basePoints)).IsEqualTo(4);
        await Assert.That(NativeCount([.. basePoints, .. full])).IsEqualTo(5);
        await Assert.That(NativeCount([.. basePoints, .. clamped])).IsEqualTo(5);
        await Assert.That(NativeCount([.. basePoints, Corner])).IsEqualTo(4);

        var length = scenario == "nonfinite-point" ? 7.25 : Length;
        if (scenario == "nonfinite-point")
        {
            // At t=1 raw interpolation sees 0*infinity. The two clamped endpoints survive.
            Coordinate3[] shorter = [GoodStart, new(length, -2, -2), Origin, Finish,
                new(length / 4, -2, -2), new(length / 2, -2, -2), new(3 * length / 4, -2, -2)];
            await Assert.That(NativeCount(shorter, length)).IsEqualTo(4);
            await Assert.That(NativeCount([.. shorter, Finish, Origin], length)).IsEqualTo(5);
            await Assert.That(NativeCount([.. shorter, .. clamped], length)).IsEqualTo(4);
        }

        var selected = scenario switch
        {
            "ascending" => edge,
            "reversed" => edge with { Start = 3, End = 0 },
            "outside" => edge with { Start = 6, End = -4 },
            "nonfinite" => edge with { End = double.PositiveInfinity },
            "default-points" => edge with { Curve = profile with { Points = default }, Start = 3, End = 0 },
            "nonfinite-point" => edge with
            {
                Curve = profile with { Points = profile.Points.SetItem(2, new(double.PositiveInfinity, 5, 0)) },
                Start = 6,
                End = -4,
            },
            _ => throw new ArgumentOutOfRangeException(nameof(scenario)),
        };
        var input = WireBody(selected, length);
        if (scenario == "ascending")
            input.ValidateTopology(requireMatchingTrimParameters: true);
        var options = new BrepTessellationOptions(Chord) { UseFaceSizing = true };
        var direct = BrepTessellator.TessellateAvailable(input, options);
        var prepared = BrepTessellator.PrepareAvailable(input, options).Evaluate();
        foreach (var mesh in new[] { direct, prepared })
        {
            var nodes = mesh.EdgeVertices[0];
            await Assert.That(nodes.Length).IsEqualTo(expected);
            await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(2);
            await Assert.That(mesh.TopologicalVertices.Length).IsEqualTo(4);
            await Assert.That((int?)nodes[0]).IsEqualTo(mesh.TopologicalVertices[0]);
            await Assert.That((int?)nodes[^1]).IsEqualTo(mesh.TopologicalVertices[1]);
            for (var i = 0; i < nodes.Length; i++)
                await Assert.That(Gap(mesh.Vertices[nodes[i]], new(length * i / (nodes.Length - 1), -2, -2))).IsLessThan(1e-12);

            var polylineNodes = mesh.EdgeVertices[1];
            if (scenario == "ascending")
            {
                await Assert.That(polylineNodes.Length).IsGreaterThanOrEqualTo(4);
                await Assert.That((int?)polylineNodes[0]).IsEqualTo(mesh.TopologicalVertices[2]);
                await Assert.That((int?)polylineNodes[^1]).IsEqualTo(mesh.TopologicalVertices[3]);
                await Assert.That(mesh.Vertices[polylineNodes[0]]).IsEqualTo(Origin);
                await Assert.That(mesh.Vertices[polylineNodes[^1]]).IsEqualTo(Finish);
                await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
            }
            else
            {
                await Assert.That(polylineNodes.IsEmpty).IsTrue();
                await Assert.That(mesh.TopologicalVertices[2]).IsNull();
                await Assert.That(mesh.TopologicalVertices[3]).IsNull();
                var refusal = mesh.UnsampledEdges.Single();
                await Assert.That(refusal.Edge).IsEqualTo(1);
                await Assert.That(refusal.Reason).Contains("finite and increasing");
            }
            await Assert.That(mesh.Triangles.IsEmpty && mesh.UnmeshedFaces.IsEmpty && mesh.EdgeFaces.All(faces => faces.IsEmpty)).IsTrue();
        }
        await Assert.That(prepared.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(prepared.UnsampledEdges.SequenceEqual(direct.UnsampledEdges)).IsTrue();
    }

    private static BrepRecord WireBody(EdgeRecord profile, double length)
    {
        var healthy = new EdgeRecord(new SegmentRecord(GoodStart, new(length, -2, -2)), 0, 1, 0, 1, false, null) { Uses = [] };
        return new BrepRecord(BrepRecord.CurrentVersion, [new(GoodStart, null), new(new(length, -2, -2), null), new(Origin, null), new(Finish, null)],
            [healthy, profile], [], [], [new ShellRecord([], [0]), new ShellRecord([], [1])],
            [new RegionRecord(true, false, [new(0, false), new(1, false)])]);
    }

    private static int NativeCount(Coordinate3[] points, double length = Length)
    {
        var center = new Coordinate3(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
        return 1 + (int)Math.Ceiling(length / Math.Max(Chord, .4 * points.Max(p => Gap(p, center))));
    }

    private static double Gap(Coordinate3 a, Coordinate3 b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
}
