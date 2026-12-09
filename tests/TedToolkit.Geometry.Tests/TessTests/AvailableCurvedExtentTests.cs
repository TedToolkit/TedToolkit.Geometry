// Adapts solidcore-tess/src/mesher/size.rs::extent using the saved #190 rational rim.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class AvailableCurvedExtentTests
{
    private const double Chord = .01;
    private const double Length = 12;
    private static readonly Coordinate3 GoodStart = new(0, 0, 2);
    private static readonly Coordinate3 GoodEnd = new(Length, 0, 2);

    /// <summary>Uses the held spline clock for available sizing and preserves the rejected edge's source slot.</summary>
    [Test]
    [Arguments("reversed", 3)]
    [Arguments("cartesian", 3)]
    [Arguments("unusable", 6)]
    [Arguments("default-controls", 6)]
    [Arguments("nonfinite", 6)]
    public async Task Should_measure_available_extent_from_finite_quartiles_of_a_refused_spline(string shape, int expected)
    {
        var stock = ReadStock();
        var saved = stock.Edges[2];
        var circle = (CircleRecord)saved.CurveLabel!;
        var form = (HomogeneousSplineCurveRecord)saved.Curve;
        var seam = stock.Vertices[saved.StartVertex!.Value].Point;
        var held = CurveConverter.ToKernel(form);
        var ascending = saved with { StartVertex = 2, EndVertex = 2, Uses = [] };
        var descending = ascending with { Start = saved.End, End = saved.Start };
        var rejected = shape switch
        {
            "reversed" => descending,
            "cartesian" => descending with
            {
                Curve = new SplineCurveRecord(form.Degree,
                    [.. form.Controls.Select(control => new Coordinate3(
                        control.Numerator.X / control.Weight, control.Numerator.Y / control.Weight, control.Numerator.Z / control.Weight))],
                    form.Knots, [.. form.Controls.Select(control => control.Weight)]),
            },
            "unusable" => descending with { Curve = form with { Knots = [] } },
            "default-controls" => descending with { Curve = form with { Controls = default } },
            "nonfinite" => ascending with { End = double.PositiveInfinity },
            _ => throw new ArgumentOutOfRangeException(nameof(shape)),
        };
        var options = new BrepTessellationOptions(Chord) { UseFaceSizing = true };
        var clean = MakeWires(seam, null);
        var admitted = MakeWires(seam, ascending);
        clean.ValidateTopology(requireMatchingTrimParameters: true);
        admitted.ValidateTopology(requireMatchingTrimParameters: true);

        // Reversing a complete circle visits −Y, −X, +Y in native clock order.
        Coordinate3[] quarterPoints = [Orbit(circle, 0, -1), Orbit(circle, -1, 0), Orbit(circle, 0, 1)];
        Coordinate3[] cleanPoints = [GoodStart, GoodEnd, seam, new(3, 0, 2), new(6, 0, 2), new(9, 0, 2)];
        var exactQuarterGap = quarterPoints.Select((point, i) =>
        {
            var t = saved.End + (saved.Start - saved.End) * (i + 1) / 4;
            var actual = held.Evaluate(t);
            return Gap(point, new(actual.X, actual.Y, actual.Z));
        }).Max();

        await Assert.That(BrepConverter.ToKernel(stock, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(saved.EndVertex).IsEqualTo(saved.StartVertex);
        await Assert.That((held.DomainStart, held.DomainEnd)).IsEqualTo((saved.Start, saved.End));
        await Assert.That(exactQuarterGap).IsLessThan(1e-12);
        await Assert.That(ExpectedNodes(cleanPoints)).IsEqualTo(6);
        await Assert.That(ExpectedNodes([.. cleanPoints, .. quarterPoints])).IsEqualTo(3);
        await Assert.That(BrepTessellator.TessellateAvailable(clean, options).EdgeVertices[0].Length).IsEqualTo(6);
        var ascendingMesh = BrepTessellator.TessellateAvailable(admitted, options);
        await Assert.That(ascendingMesh.EdgeVertices[0].Length).IsEqualTo(3);
        await Assert.That(ascendingMesh.EdgeVertices[1].Length).IsGreaterThan(3);
        await Assert.That(ascendingMesh.UnsampledEdges.IsEmpty).IsTrue();

        var input = MakeWires(seam, rejected);
        var direct = BrepTessellator.TessellateAvailable(input, options);
        var prepared = BrepTessellator.PrepareAvailable(input, options).Evaluate();
        foreach (var mesh in new[] { direct, prepared })
        {
            var nodes = mesh.EdgeVertices[0];
            await Assert.That(nodes.Length).IsEqualTo(expected);
            await Assert.That(mesh.TopologicalVertices.Length).IsEqualTo(3);
            await Assert.That((int?)nodes[0]).IsEqualTo(mesh.TopologicalVertices[0]);
            await Assert.That((int?)nodes[^1]).IsEqualTo(mesh.TopologicalVertices[1]);
            await Assert.That(mesh.TopologicalVertices[2]).IsNull();
            for (var i = 0; i < nodes.Length; i++)
                await Assert.That(Gap(mesh.Vertices[nodes[i]], new(Length * i / (nodes.Length - 1), 0, 2))).IsLessThan(1e-12);

            await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(2);
            await Assert.That(mesh.EdgeVertices[1].IsEmpty).IsTrue();
            await Assert.That(mesh.UnsampledEdges.Length).IsEqualTo(1);
            await Assert.That(mesh.UnsampledEdges[0].Edge).IsEqualTo(1);
            await Assert.That(mesh.UnsampledEdges[0].Reason).Contains("finite and increasing");
            await Assert.That(mesh.Triangles.IsEmpty && mesh.UnmeshedFaces.IsEmpty && mesh.EdgeFaces.All(faces => faces.IsEmpty)).IsTrue();
        }
        await Assert.That(prepared.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(prepared.UnsampledEdges.SequenceEqual(direct.UnsampledEdges)).IsTrue();
    }

    private static BrepRecord ReadStock()
    {
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", "190-fillet-rim-as-tall-as-wall.bodies.json.gz"));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != "883C9020A8497FCDB54E90E045FE319D524AB44CF77EB3632E40EACE95015FA6")
            throw new InvalidDataException("The #190 circle source differs from the pin.");
        input.Position = 0;
        using var zip = new GZipStream(input, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(zip);
        return BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b2"));
    }

    private static BrepRecord MakeWires(Coordinate3 seam, EdgeRecord? rim)
    {
        var line = new EdgeRecord(new SegmentRecord(GoodStart, GoodEnd), 0, 1, 0, 1, false, null) { Uses = [] };
        return new BrepRecord(BrepRecord.CurrentVersion, [new(GoodStart, null), new(GoodEnd, null), new(seam, null)],
            rim is null ? [line] : [line, rim], [], [],
            [new ShellRecord([], [0]), rim is null ? ShellRecord.FromVertex(2) : new ShellRecord([], [1])],
            [new RegionRecord(true, false, [new(0, false), new(1, false)])]);
    }

    private static int ExpectedNodes(Coordinate3[] points)
    {
        var center = new Coordinate3(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
        var side = Math.Max(Chord, .4 * points.Max(point => Gap(point, center)));
        return 1 + (int)Math.Ceiling(Length / side);
    }

    private static Coordinate3 Orbit(CircleRecord circle, double x, double y) => new(
        circle.Center.X + circle.Radius * (circle.XAxis.X * x + circle.YAxis.X * y),
        circle.Center.Y + circle.Radius * (circle.XAxis.Y * x + circle.YAxis.Y * y),
        circle.Center.Z + circle.Radius * (circle.XAxis.Z * x + circle.YAxis.Z * y));

    private static double Gap(Coordinate3 a, Coordinate3 b) =>
        double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
}
