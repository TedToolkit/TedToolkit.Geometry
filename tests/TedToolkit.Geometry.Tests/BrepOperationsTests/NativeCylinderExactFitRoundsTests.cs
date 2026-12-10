// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeCylinderExactFitRoundsTests
{
    /// <summary>Builds both native fillet_wr300_320 upper-rim rounds from the original R10/H20 primitive.</summary>
    [Test]
    [Arguments(9.99, 4, 5)]
    [Arguments(10d, 3, 4)]
    public async Task Should_round_the_primitive_cylinder_to_its_native_fit(double radius, int faceCount, int edgeCount)
    {
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 20));
        var before = JsonSerializer.Serialize(record);
        var stock = BrepConverter.ToKernel(record, validateTopology: true);
        var top = ReadRim(stock, 20);
        var bottom = ReadRim(stock, 0);
        var wall = stock.GetRadialEdgeUses(top).ToArray().Single(use => stock.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel).Face;
        var lower = stock.GetRadialEdgeUses(bottom).ToArray().Single(use => use.Face != wall).Face;
        var seam = stock.GetLoop(stock.GetFace(wall).Loops[0]).Edges.ToArray().GroupBy(use => use.Edge)
            .Single(group => group.Count() == 2).Key;

        var accepted = ExactRoundBuilder.TryInsertCircularRound(stock, top, radius, out var direct, out var roundFace);
        await Assert.That(accepted).IsTrue();
        await Assert.That(ReferenceEquals(direct!.GetFace(lower), stock.GetFace(lower))).IsTrue();
        await Assert.That(ReferenceEquals(direct!.GetEdge(bottom).Curve, stock.GetEdge(bottom).Curve)).IsTrue();
        await Assert.That(ReferenceEquals(direct!.GetEdge(seam).Curve, stock.GetEdge(seam).Curve)).IsTrue();
        await Assert.That(direct!.GetEdge(seam).Interval).IsEqualTo(new ParameterInterval(0, (20 - radius) / 20));
        await Assert.That(direct!.GetEdge(top).Interval).IsEqualTo(stock.GetEdge(top).Interval);

        var portable = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, [new(top, radius)], out var result,
            out var added, out var refusal);
        await Assert.That(portable).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(added.Single()).IsEqualTo(roundFace);
        await Assert.That(JsonSerializer.Serialize(result)).IsEqualTo(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(direct!)));
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);

        var portableRecord = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result))!;
        portableRecord.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portableRecord, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length))
            .IsEqualTo((faceCount, edgeCount, 3, faceCount));

        var a = 10 - radius;
        var station = 20 - radius;
        var volume = Math.PI * (100 * station + a * a * radius + Math.PI * a * radius * radius / 2 + 2 * radius * radius * radius / 3);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-5);
        var face = body.GetFace(roundFace);
        var trims = face.Loops.ToArray().SelectMany(loop => Enumerable.Range(0, body.GetLoop(loop).TrimCount)
            .Select(body.GetLoop(loop).GetTrim)).ToArray();
        if (radius == 10)
        {
            await Assert.That(face.SurfaceLabel is SphereFaceLabel { Radius: 10 } sphere && sphere.Frame.Origin == new Point3d(0, 0, 10)).IsTrue();
            var pole = trims.Single(trim => trim.SingularVertex.HasValue).SingularVertex!.Value;
            await Assert.That(body.GetVertex(pole).Point).IsEqualTo(new Point3d(0, 0, 20));
        }
        else
        {
            await Assert.That(face.SurfaceLabel is TorusFaceLabel torus && torus.MajorRadius == a && torus.MinorRadius == radius).IsTrue();
            await Assert.That(trims.All(trim => trim.SingularVertex is null)).IsTrue();
            var capRail = body.GetEdge(ReadRim(body, 20));
            var point = capRail.Curve.Evaluate(capRail.Interval.Evaluate(.37));
            await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(a).Within(1e-10);
            await Assert.That(capRail.Interval).IsEqualTo(stock.GetEdge(top).Interval);
        }
    }

    private static BrepEdgeId ReadRim(Brep body, double z) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            return edge.StartVertex == edge.EndVertex && edge.Curve.Evaluate(edge.Interval.Min).Z == z;
        });
}
