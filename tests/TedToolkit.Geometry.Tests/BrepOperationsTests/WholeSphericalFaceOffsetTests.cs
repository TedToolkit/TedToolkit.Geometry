// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the sole-face offset of SolidCore gallery #2939.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class WholeSphericalFaceOffsetTests
{
    /// <summary>Moves the archived sphere and preserves its meridian, poles, and oriented region boundaries.</summary>
    [Test]
    [Arguments(2d, 12d, false)]
    [Arguments(-2d, 8d, false)]
    [Arguments(2d, 12d, true)]
    public async Task Should_move_the_sole_spherical_face_and_keep_the_authored_meridian(double distance, double radius, bool placed)
    {
        var source = ReadSource();
        if (placed)
        {
            var placement = new Transform3d(new(37, -100, 29), new(0, 1, 0), new(0, 0, 1));
            source = BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(source, validateTopology: true).Transform(placement));
        }
        var before = JsonSerializer.Serialize(source);
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(original.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var normalized = BrepConverter.ToRecordWithRadialUses(original);
        var basis = (SphereSurfaceRecord)source.Faces[0].SurfaceLabel!;
        await Assert.That(basis.Radius).IsEqualTo(10d).Within(1e-12);
        const double tolerance = 2e-5;

        var moved = BrepOperations.OffsetFaces(source, [new(0)], distance, tolerance);
        BrepConverter.ValidateRecord(moved);
        var result = BrepConverter.ToKernel(moved, validateTopology: true);
        var check = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(check.IsValid).IsTrue().Because(string.Join(" | ", check.Findings));
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((moved.Faces.Length, moved.Edges.Length, moved.Vertices.Length)).IsEqualTo((1, 1, 2));
        await Assert.That(moved.Tolerance).IsEqualTo((double?)tolerance);
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(4 * Math.PI * radius * radius * radius / 3).Within(1e-4);
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(4 * Math.PI * radius * radius).Within(1e-4);

        var sphere = (SphereSurfaceRecord)moved.Faces[0].SurfaceLabel!;
        await Assert.That(sphere.Radius).IsEqualTo(radius).Within(1e-10);
        await Assert.That(Distance(sphere.Frame.Origin, basis.Frame.Origin)).IsLessThanOrEqualTo(1e-10);
        await Assert.That(Distance(sphere.Frame.XAxis, basis.Frame.XAxis)).IsLessThanOrEqualTo(1e-12);
        await Assert.That(Distance(sphere.Frame.YAxis, basis.Frame.YAxis)).IsLessThanOrEqualTo(1e-12);
        await Assert.That((moved.Faces[0].ModeledDomain, moved.Faces[0].FirstSideIsReversed))
            .IsEqualTo((source.Faces[0].ModeledDomain, source.Faces[0].FirstSideIsReversed));
        await Assert.That(JsonSerializer.Serialize(moved.Loops)).IsEqualTo(JsonSerializer.Serialize(source.Loops));
        // The same boundary can be stored with either shell orientation and corresponding reversed region uses.
        await Assert.That(JsonSerializer.Serialize(moved.Shells)).IsEqualTo(JsonSerializer.Serialize(normalized.Shells));
        await Assert.That(JsonSerializer.Serialize(moved.Regions)).IsEqualTo(JsonSerializer.Serialize(normalized.Regions));
        var exterior = ReadRegionBoundary(source, isExterior: true);
        var material = ReadRegionBoundary(source, isExterior: false);
        await Assert.That((exterior.Face, material.Face)).IsEqualTo((0, 0));
        await Assert.That(exterior.IsReversed != material.IsReversed).IsTrue();
        await Assert.That(ReadRegionBoundary(moved, isExterior: true)).IsEqualTo(exterior);
        await Assert.That(ReadRegionBoundary(moved, isExterior: false)).IsEqualTo(material);

        var oldSeam = source.Edges[0];
        var seam = moved.Edges[0];
        await Assert.That((seam.Start, seam.End, seam.StartVertex, seam.EndVertex, seam.IsRayTraversalReversed))
            .IsEqualTo((oldSeam.Start, oldSeam.End, oldSeam.StartVertex, oldSeam.EndVertex, oldSeam.IsRayTraversalReversed));
        var uses = seam.Uses!.Value;
        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(uses[0].IsUpper != uses[1].IsUpper && uses.SequenceEqual(oldSeam.Uses!.Value)).IsTrue();
        await Assert.That(uses.SequenceEqual(normalized.Edges[0].Uses!.Value)).IsTrue();
        await Assert.That(result.TryBoundEdgeTrimGap(new(0), 1e-8, out _)).IsTrue();
        var ratio = radius / basis.Radius;
        await Assert.That(seam.Tolerance).IsEqualTo(oldSeam.Tolerance * ratio).Within(1e-15);
        for (var i = 0; i < moved.Vertices.Length; i++)
        {
            var previous = source.Vertices[i];
            var vertex = moved.Vertices[i];
            await Assert.That(Distance(vertex.Point, Scale(previous.Point))).IsLessThanOrEqualTo(1e-9);
            await Assert.That(Distance(vertex.Point, sphere.Frame.Origin)).IsEqualTo(radius).Within(1e-9);
            await Assert.That(vertex.Tolerance).IsEqualTo(previous.Tolerance * ratio).Within(1e-15);
        }
        var oldCurve = original.GetEdge(new(0));
        var newCurve = result.GetEdge(new(0));
        for (var i = 0; i <= 8; i++)
        {
            var parameter = oldCurve.Interval.Evaluate(i / 8d);
            var p = oldCurve.Curve.Evaluate(parameter);
            var q = newCurve.Curve.Evaluate(parameter);
            await Assert.That(Distance(new(q.X, q.Y, q.Z), Scale(new(p.X, p.Y, p.Z)))).IsLessThanOrEqualTo(1e-9);
        }

        var history = BrepOperations.OffsetFacesWithHistory(source, [new(0)], distance, tolerance);
        history.History.ValidateCounts(new(1, 1), [new(1, 1)]);
        await Assert.That(JsonSerializer.Serialize(history.Body)).IsEqualTo(JsonSerializer.Serialize(moved));
        await Assert.That(history.History.Faces[0].Change).IsEqualTo(BrepHistoryChange.Modified);
        await Assert.That(history.History.Faces[0].Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, 0));
        await Assert.That(history.History.Edges[0].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, 0));
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);

        Coordinate3 Scale(Coordinate3 point)
        {
            var center = basis.Frame.Origin;
            return new(center.X + (point.X - center.X) * ratio, center.Y + (point.Y - center.Y) * ratio,
                center.Z + (point.Z - center.Z) * ratio);
        }
    }

    [Test]
    public async Task Should_refuse_a_consumed_sphere_and_keep_the_existing_selection_checks()
    {
        var source = ReadSource();
        var before = JsonSerializer.Serialize(source);
        await Assert.That(() => BrepOperations.OffsetFaces(source, [new(0)], -10)).Throws<InvalidOperationException>();
        await Assert.That(() => BrepOperations.OffsetFacesWithHistory(source, [new(0)], -10)).Throws<InvalidOperationException>();
        await Assert.That(() => BrepOperations.OffsetFaces(source, [], 2)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.OffsetFaces(source, [new(0), new(0)], 2)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.OffsetFaces(source, [new(1)], 2)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.OffsetFaces(source, [new(0)], 2, cancellationToken: new(canceled: true)))
            .Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    private static double Distance(Coordinate3 first, Coordinate3 second) =>
        double.Hypot(double.Hypot(first.X - second.X, first.Y - second.Y), first.Z - second.Z);

    private static (int Face, bool IsReversed) ReadRegionBoundary(BrepRecord body, bool isExterior)
    {
        var region = body.Regions.Single(region => region.IsExterior == isExterior && !region.IsVoid);
        var shell = region.Shells.Single();
        var face = body.Shells[shell.Shell].Faces.Single();
        return (face.Face, face.IsReversed ^ shell.IsReversed);
    }

    private static BrepRecord ReadSource()
    {
        const string name = "2939-offset-face-sphere.bodies.json.gz";
        const string hash = "643C968ACBA2B770CBBBF6CC42AD006CB2C75FF79B74FBB43D4293DA42086265";
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException($"The saved native #2939 fixture '{name}' differs from the pin.");
        input.Position = 0;
        using var archive = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(archive);
        return BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b7"));
    }
}
