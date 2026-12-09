// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays pinned quality mesh preparation and the retained native free-wire refusal observations.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class QualityFreeWireRefusalTests
{
    private const int SourceEdge = 3;
    private const int ValidWire = 12;
    private const int BadWire = 13;

    [Test]
    [Arguments("reversed")]
    [Arguments("projective")]
    [Arguments("collapsed")]
    public async Task Should_report_the_failed_wire_and_keep_the_complete_strict_quality_mesh(string defect)
    {
        var stock = ReadBox();
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(stock, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var shared = stock.Edges[SourceEdge];
        await Assert.That(shared.Uses is { Length: 2 }).IsTrue();
        var wire = shared with { Uses = [] };
        var good = WithWires(stock, wire);
        var broken = defect switch
        {
            "reversed" => ReverseClock(wire),
            "projective" => ProjectiveWire(stock, wire),
            "collapsed" => wire with { End = wire.Start },
            _ => throw new ArgumentOutOfRangeException(nameof(defect)),
        };
        var input = WithWires(stock, wire, broken);
        var before = JsonSerializer.Serialize(input);
        var specification = new BrepMeshSpecification(.01, maximumSideLength: 4);
        var size = Math.Sqrt(152);
        var control = BrepTessellator.CreateMesh(good, specification, size);
        var controlPlan = BrepTessellator.PrepareQualityMesh(good, specification, size).Evaluate();
        var direct = BrepTessellator.CreateMesh(input, specification, size);
        var plan = BrepTessellator.PrepareQualityMesh(input, specification, size);
        var evaluated = plan.Evaluate();
        // Native edge sampling uses the same t1 <= t0 refusal for reversed and collapsed ranges.
        var native = (await SolidCoreReference.ReadObservations("partial_tessellation",
            "TEDTOOLKIT_PARTIAL_TESSELLATION_REFERENCE"))[defect == "projective" ? "bad-wire-projective" : "bad-wire"];

        await Assert.That(control.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(control.Triangles.Length).IsEqualTo(42);
        await Assert.That(control.EdgeVertices[ValidWire].Length).IsEqualTo(5);
        foreach (var mesh in new[] { direct, evaluated })
        {
            await Assert.That(mesh.Triangles.SequenceEqual(control.Triangles)).IsTrue();
            await Assert.That(mesh.Triangles.All(triangle => mesh.Vertices[triangle.A] == control.Vertices[triangle.A] &&
                mesh.Vertices[triangle.B] == control.Vertices[triangle.B] && mesh.Vertices[triangle.C] == control.Vertices[triangle.C])).IsTrue();
            await Assert.That(mesh.TopologicalVertices.SequenceEqual(control.TopologicalVertices)).IsTrue();
            await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(BadWire + 1);
            await Assert.That(mesh.EdgeVertices.Take(ValidWire).Zip(control.EdgeVertices)
                .All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();
            await Assert.That(mesh.EdgeFaces.Take(BadWire).Zip(control.EdgeFaces)
                .All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();
            await Assert.That(mesh.EdgeSamplingLimits.SequenceEqual(control.EdgeSamplingLimits)).IsTrue();
            await Assert.That(mesh.FaceRefinementLimits.SequenceEqual(control.FaceRefinementLimits)).IsTrue();
            await Assert.That(mesh.FaceShapingLimits.SequenceEqual(control.FaceShapingLimits)).IsTrue();
            await Assert.That(mesh.IsManifoldSolid()).IsTrue();
            await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo((int)native[1]);
            await Assert.That(mesh.UnmeshedFaces.Length).IsEqualTo((int)native[2]);
            await Assert.That(mesh.UnsampledEdges.Length).IsEqualTo((int)native[3]);
            await Assert.That(mesh.EdgeVertices.Count(samples => !samples.IsEmpty)).IsEqualTo((int)native[4]);
            await Assert.That(mesh.EdgeVertices.Count(samples => samples.IsEmpty)).IsEqualTo((int)native[5]);
            await Assert.That(mesh.GetSurfaceArea()).IsEqualTo(native[6]).Within(1e-9);
            await Assert.That(mesh.GetSignedVolume()).IsEqualTo(240d).Within(1e-9);
            await Assert.That(mesh.EdgeFaces[BadWire].IsEmpty).IsTrue();
            await Assert.That(mesh.EdgeVertices[BadWire].IsEmpty).IsTrue();
            await Assert.That(mesh.UnsampledEdges.Single().Edge).IsEqualTo(BadWire);
            var reason = mesh.UnsampledEdges[0].Reason;
            await Assert.That(reason).Contains(defect == "projective" ? "finite Cartesian projection" : "finite and increasing");
            if (defect == "collapsed")
                await Assert.That(reason).Contains("[0, 0]");
            var stations = mesh.EdgeVertices[ValidWire];
            // Native extent keeps the two finite exterior quartiles of the failed projective wire.
            // Its larger body-size target gives a different, still valid, count on the surviving wire.
            await Assert.That(stations.Length).IsEqualTo(defect == "projective" ? 4 : 5);
            for (var i = 0; i < stations.Length; i++)
            {
                var station = mesh.Vertices[stations[i]];
                await Assert.That(station.X).IsEqualTo(10 * (1 - i / (stations.Length - 1d))).Within(1e-12);
                await Assert.That((station.Y, station.Z)).IsEqualTo((6d, 4d));
            }
            await Assert.That((int?)stations[0]).IsEqualTo(mesh.TopologicalVertices[wire.StartVertex!.Value]);
            await Assert.That((int?)stations[^1]).IsEqualTo(mesh.TopologicalVertices[wire.EndVertex!.Value]);
        }

        await Assert.That(evaluated.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(evaluated.EdgeVertices.Zip(direct.EdgeVertices)
            .All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();
        await Assert.That(evaluated.CornerNormals.SequenceEqual(controlPlan.CornerNormals)).IsTrue();
        await Assert.That(evaluated.CornerNormals.Length).IsEqualTo(42);
        await Assert.That(evaluated.UnsampledEdges.SequenceEqual(direct.UnsampledEdges)).IsTrue();
        await Assert.That(plan.Evaluate().UnsampledEdges.SequenceEqual(evaluated.UnsampledEdges)).IsTrue();
        await Assert.That(() => plan.Evaluate(new CancellationToken(canceled: true))).Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_a_face_owned_edge_strict_without_an_authored_radial_order(bool alsoListedAsWire)
    {
        var stock = ReadBox();
        var shared = ReverseClock(stock.Edges[SourceEdge]) with { Uses = null };
        var input = stock with { Edges = stock.Edges.SetItem(SourceEdge, shared) };
        if (alsoListedAsWire)
            input = AddWireShell(input, [SourceEdge]);
        var specification = new BrepMeshSpecification(.01, maximumSideLength: 4);
        var size = Math.Sqrt(152);
        await Assert.That(() => BrepTessellator.CreateMesh(input, specification, size)).Throws<ArgumentException>();
        await Assert.That(() => BrepTessellator.PrepareQualityMesh(input, specification, size)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_propagate_an_exception_from_the_size_field_on_a_valid_free_wire()
    {
        var input = new BrepRecord(BrepRecord.CurrentVersion, [new(default, null), new(new(10, 0, 0), null)],
            [new(new SegmentRecord(default, new(10, 0, 0)), 0, 1, 0, 1, false, null) { Uses = [] }],
            [], [], [new([], [0])], [new(true, false, [new(0, false)])]);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var specification = new BrepMeshSpecification(.01, maximumSideLength: 4);
        await Assert.That(() => BrepTessellator.CreateMesh(input, specification, 10, BrokenField)).Throws<ArithmeticException>();
        await Assert.That(() => BrepTessellator.PrepareQualityMesh(input, specification, 10, BrokenField)).Throws<ArithmeticException>();

        static double BrokenField(Point3d _) => throw new ArithmeticException("The caller's size field failed.");
    }

    private static BrepRecord WithWires(BrepRecord stock, params EdgeRecord[] wires) => AddWireShell(
        stock with { Edges = [.. stock.Edges, .. wires] }, [.. Enumerable.Range(stock.Edges.Length, wires.Length)]);

    private static BrepRecord AddWireShell(BrepRecord stock, System.Collections.Immutable.ImmutableArray<int> wires)
    {
        var exterior = Enumerable.Range(0, stock.Regions.Length).Single(index => stock.Regions[index].IsExterior);
        return stock with
        {
            Shells = [.. stock.Shells, new ShellRecord([], wires)],
            Regions = stock.Regions.SetItem(exterior, stock.Regions[exterior] with
            {
                Shells = [.. stock.Regions[exterior].Shells, new(stock.Shells.Length, false)],
            }),
        };
    }

    private static EdgeRecord ReverseClock(EdgeRecord edge) => edge with { Start = edge.End, End = edge.Start };

    private static EdgeRecord ProjectiveWire(BrepRecord stock, EdgeRecord edge)
    {
        var start = stock.Vertices[edge.StartVertex!.Value].Point;
        var end = stock.Vertices[edge.EndVertex!.Value].Point;
        return edge with
        {
            Curve = new HomogeneousSplineCurveRecord(1, [new(start, 1), new(new(-end.X, -end.Y, -end.Z), -1)], [0, 0, 1, 1]),
            CurveLabel = null,
            NativeCarrier = null,
            Start = 0,
            End = 1,
        };
    }

    private static BrepRecord ReadBox()
    {
        const string hash = "6934EA2B26B3D1B0B3F0224615FF3A93E51368D593558F031004A5ACFF52FDDB";
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", "box_10x6x4.json.gz"));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException("The saved native Tess box differs from the pin.");
        input.Position = 0;
        using var gzip = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        return BrepConverter.FromSolidCoreRecord(document.RootElement);
    }
}
