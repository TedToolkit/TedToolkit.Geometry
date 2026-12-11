// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the accepted and refused stair pairs in solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PlanarStairRolloverPublicTests
{
    [Test]
    [Arguments(.4, false)]
    [Arguments(.4, true)]
    [Arguments(1d, false)]
    public async Task Should_publish_the_lower_cliff_rollover_and_keep_the_original_record(double concaveRadius, bool reverse)
    {
        var input = ReadStock();
        var snapshot = JsonSerializer.Serialize(input);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length)).IsEqualTo((9, 20, 13));
        var convex = new BrepEdgeRound(Pick(stock, new(0, -5, 0)), 1);
        var concave = new BrepEdgeRound(Pick(stock, new(5, 0, 0)), concaveRadius);
        BrepEdgeRound[] selection = reverse ? [concave, convex] : [convex, concave];

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, selection, out var output, out var faces, out var refusal);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        if (concaveRadius == 1)
        {
            await Assert.That(accepted).IsFalse();
            await Assert.That(output).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            return;
        }
        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal).IsNull();
        if (output is null)
            throw new InvalidOperationException("The supported lower rollover must publish a portable solid.");

        await Assert.That(faces.Select(face => face.Index).ToArray().SequenceEqual([9, 10, 11])).IsTrue();
        var encoded = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(output)) ??
            throw new InvalidOperationException("The rounded record did not survive serialization.");
        encoded.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(encoded, validateTopology: true);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((12, 29, 19));
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(2998.2077578655476).Within(2e-6);
        await Assert.That(result.GetFace(faces[0]).SurfaceLabel is CylinderFaceLabel { Radius: 1 }).IsTrue();
        await Assert.That(result.GetFace(faces[1]).SurfaceLabel is TorusFaceLabel { MajorRadius: 1.4, MinorRadius: .4 }).IsTrue();
        await Assert.That(result.GetFace(faces[2]).SurfaceLabel is CylinderFaceLabel { Radius: .4 }).IsTrue();
    }

    private static BrepRecord ReadStock()
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);

        var stock = Brep.Boolean(Box(new(0, -10, -10), 10, 20, 10), Box(default, 10, 10, 10),
            BrepBooleanOperation.Union).Imprint(Box(new(-5, 0, 0), 5, 10, 10));
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => body.ClosestPointOnEdge(id, point) is
            { Distance: <= 1e-8, EdgeParameter: { } t } && body.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);
}
