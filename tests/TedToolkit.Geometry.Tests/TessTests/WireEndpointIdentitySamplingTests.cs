// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the endpoint identity rule in solidcore-tess/src/mesher/edges.rs::sample_edge_sized.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class WireEndpointIdentitySamplingTests
{
    [Test]
    [Arguments(false, true, 2)]
    [Arguments(true, true, 5)]
    [Arguments(false, false, 2)]
    public async Task Should_use_the_topological_identity_of_a_curved_wire_endpoint(bool sameVertexId, bool samePosition, int count)
    {
        const double chord = .25;
        const double zone = .125;
        var stock = ReadStock();
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        var rimId = new BrepEdgeId(2);
        var rim = stock.Edges[rimId.Index];
        var curve = source.GetEdge(rimId).Curve;
        await Assert.That(curve is HomogeneousBSplineCurve && rim.CurveLabel is CircleRecord { Radius: 13 }).IsTrue();

        // Keep the entire archived carrier and sample a short active interval on its original clock.
        var interval = new ParameterInterval(rim.Start, rim.Start + (rim.End - rim.Start) / 1024);
        var stations = Enumerable.Range(0, 5).Select(i => curve.Evaluate(interval.Evaluate(i / 4d))).ToArray();
        var span = new LineSegment3d(stations[0], stations[^1]);
        var headingChange = 2 * stations[2].OffsetFrom(stations[0]).AngleTo(stations[^1].OffsetFrom(stations[2]));
        await Assert.That(stations[^1].OffsetFrom(stations[0]).Length).IsLessThan(chord);
        await Assert.That(stations.Skip(1).Take(3).Max(point => span.ClosestPointTo(point).Distance)).IsLessThan(chord);
        await Assert.That(headingChange).IsLessThan(Math.PI / 2);

        var startPoint = Point(samePosition ? stations[2] : stations[0]);
        var endPoint = Point(samePosition ? stations[2] : stations[^1]);
        VertexRecord[] vertices = sameVertexId ? [new(startPoint, null) { Tolerance = zone }] :
            [new(startPoint, null) { Tolerance = zone }, new(endPoint, null) { Tolerance = zone }];
        var wire = rim with
        {
            Start = interval.Min, End = interval.Max, StartVertex = 0, EndVertex = sameVertexId ? 0 : 1,
            Uses = [], NativeCarrier = null,
        };
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. vertices], [wire], [], [],
            [new ShellRecord([], [0])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var wireId = new BrepEdgeId(0);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.GetEdge(wireId).Interval).IsEqualTo(interval);
        await Assert.That(body.CheckEdgeGeometry(wireId).Issues).IsEqualTo(BrepEdgeGeometryIssues.None);

        var specification = new BrepMeshSpecification(chord, maximumSideLength: 1);
        var options = new BrepTessellationOptions(chord, maximumEdgeLength: 1);
        BrepMesh[] meshes =
        [
            BrepTessellator.CreateMesh(record, specification, 1),
            BrepTessellator.PrepareQualityMesh(record, specification, 1).Evaluate(),
            BrepTessellator.TessellateAll(record, options),
            BrepTessellator.Prepare(record, options, includeOpenGeometry: true).Evaluate(),
            BrepTessellator.TessellateAvailable(record, options),
            BrepTessellator.PrepareAvailable(record, options).Evaluate(),
        ];
        foreach (var mesh in meshes)
        {
            var samples = mesh.EdgeVertices.Single();
            await Assert.That(samples.Length).IsEqualTo(count);
            await Assert.That(mesh.TopologicalVertices.Length).IsEqualTo(vertices.Length);
            await Assert.That((int?)samples[0]).IsEqualTo(mesh.TopologicalVertices[0]);
            await Assert.That((int?)samples[^1]).IsEqualTo(mesh.TopologicalVertices[^1]);
            await Assert.That(samples[0] == samples[^1]).IsEqualTo(sameVertexId);
            await Assert.That(mesh.Vertices[samples[0]]).IsEqualTo(startPoint);
            await Assert.That(mesh.Vertices[samples[^1]]).IsEqualTo(endPoint);
            for (var i = 1; i + 1 < samples.Length; i++)
                await Assert.That(mesh.Vertices[samples[i]]).IsEqualTo(Point(stations[i]));
            await Assert.That(mesh.EdgeFaces.Single().IsEmpty && mesh.Triangles.IsEmpty).IsTrue();
            await Assert.That(mesh.EdgeSamplingLimits.IsEmpty && mesh.UnsampledEdges.IsEmpty).IsTrue();
        }
    }

    private static Coordinate3 Point(Point3d point) => new(point.X, point.Y, point.Z);

    private static BrepRecord ReadStock()
    {
        const string name = "190-fillet-rim-as-tall-as-wall.bodies.json.gz";
        const string hash = "883C9020A8497FCDB54E90E045FE319D524AB44CF77EB3632E40EACE95015FA6";
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException("The #190 input differs from the pin.");
        input.Position = 0;
        using var zip = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(zip);
        return BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b2"));
    }
}
