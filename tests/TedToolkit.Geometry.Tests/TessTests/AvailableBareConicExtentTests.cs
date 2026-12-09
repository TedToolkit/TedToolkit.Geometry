// Adapts solidcore-tess/src/mesher/size.rs::extent for raw analytic conics.

using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class AvailableBareConicExtentTests
{
    private const double Chord = .01;
    private const double Length = 10;
    private static readonly Coordinate3 LineStart = new(0, -2, -3);
    private static readonly Coordinate3 LineEnd = new(Length, -2, -3);
    private static readonly Coordinate3 Center = new(1.5, -2.25, 3.125);
    private static readonly Coordinate3 XAxis = new(.6, .8, 0);

    /// <summary>Uses bare conic points in their raw radian clock while leaving the failed edge omitted.</summary>
    [Test]
    [Arguments(true, 1d, false, 5)]
    [Arguments(false, 1d, false, 5)]
    [Arguments(true, 5d, false, 3)]
    [Arguments(false, 5d, false, 4)]
    [Arguments(true, 5d, true, 6)]
    public async Task Should_size_surviving_wire_from_refused_bare_conic(bool circle, double yScale, bool nonfinite, int expected)
    {
        // Frame and radii from solidcore-convert/tests/round_trip.rs::curves, placed in a source-derived wire body.
        var (rx, ry) = circle ? (2.5, 2.5) : (3d, 1.25);
        var yAxis = new Coordinate3(0, 0, yScale);
        CurveRecord curve = circle ? new CircleRecord(Center, XAxis, yAxis, rx) : new EllipseRecord(Center, XAxis, yAxis, rx, ry);
        var seam = new Coordinate3(Center.X + XAxis.X * rx, Center.Y + XAxis.Y * rx, Center.Z);
        // Reverse the second full turn. All finite probes are above the conventional 0..Tau domain.
        var failed = new EdgeRecord(curve, nonfinite ? 0 : 2 * Math.Tau, nonfinite ? double.PositiveInfinity : Math.Tau,
            2, 2, false, null) { Uses = [] };
        var input = WireBody(seam, failed);
        var clean = WireBody(seam, null);

        Coordinate3[] baseline = [LineStart, LineEnd, seam, new(2.5, -2, -3), new(5, -2, -3), new(7.5, -2, -3)];
        var opposite = new Coordinate3(Center.X - XAxis.X * rx, Center.Y - XAxis.Y * rx, Center.Z);
        var rawRadius = ry * yScale;
        Coordinate3[] raw = [new(Center.X, Center.Y, Center.Z - rawRadius), opposite,
            new(Center.X, Center.Y, Center.Z + rawRadius)];
        await Assert.That(ExpectedNodes(baseline)).IsEqualTo(6);
        await Assert.That(ExpectedNodes(nonfinite ? baseline : [.. baseline, .. raw])).IsEqualTo(expected);
        await Assert.That(ExpectedNodes([.. baseline, new Coordinate3(Center.X, Center.Y, Center.Z - ry), opposite,
            new(Center.X, Center.Y, Center.Z + ry)])).IsEqualTo(5);

        var options = new BrepTessellationOptions(Chord) { UseFaceSizing = true };
        var control = BrepTessellator.TessellateAvailable(clean, options);
        await Assert.That(control.EdgeVertices[0].Length).IsEqualTo(6);
        var direct = BrepTessellator.TessellateAvailable(input, options);
        var prepared = BrepTessellator.PrepareAvailable(input, options).Evaluate();
        foreach (var mesh in new[] { direct, prepared })
        {
            var nodes = mesh.EdgeVertices[0];
            await Assert.That(nodes.Length).IsEqualTo(expected);
            await Assert.That((int?)nodes[0]).IsEqualTo(mesh.TopologicalVertices[0]);
            await Assert.That((int?)nodes[^1]).IsEqualTo(mesh.TopologicalVertices[1]);
            for (var i = 0; i < nodes.Length; i++)
                await Assert.That(Gap(mesh.Vertices[nodes[i]], new(Length * i / (nodes.Length - 1), -2, -3))).IsLessThan(1e-12);
            await Assert.That(mesh.TopologicalVertices[2]).IsNull();
            await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(2);
            await Assert.That(mesh.EdgeVertices[1].IsEmpty).IsTrue();
            var refusal = mesh.UnsampledEdges.Single();
            await Assert.That(refusal.Edge).IsEqualTo(1);
            await Assert.That(refusal.Reason).Contains("finite and increasing");
            await Assert.That(mesh.Triangles.IsEmpty && mesh.UnmeshedFaces.IsEmpty && mesh.EdgeFaces.All(faces => faces.IsEmpty)).IsTrue();
        }
        await Assert.That(prepared.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(prepared.UnsampledEdges.SequenceEqual(direct.UnsampledEdges)).IsTrue();
    }

    private static BrepRecord WireBody(Coordinate3 seam, EdgeRecord? conic)
    {
        var line = new EdgeRecord(new SegmentRecord(LineStart, LineEnd), 0, 1, 0, 1, false, null) { Uses = [] };
        return new BrepRecord(BrepRecord.CurrentVersion, [new(LineStart, null), new(LineEnd, null), new(seam, null)],
            conic is null ? [line] : [line, conic], [], [],
            [new ShellRecord([], [0]), conic is null ? ShellRecord.FromVertex(2) : new ShellRecord([], [1])],
            [new RegionRecord(true, false, [new(0, false), new(1, false)])]);
    }

    private static int ExpectedNodes(Coordinate3[] points)
    {
        var center = new Coordinate3(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
        return 1 + (int)Math.Ceiling(Length / Math.Max(Chord, .4 * points.Max(p => Gap(p, center))));
    }

    private static double Gap(Coordinate3 a, Coordinate3 b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
}
