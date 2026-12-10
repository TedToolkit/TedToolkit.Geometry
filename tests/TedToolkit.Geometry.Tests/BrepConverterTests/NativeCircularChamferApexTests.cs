// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeCircularChamferApexTests
{
    /// <summary>Consumes the complete native #17198 disk, retaining a cylinder and one conical apex.</summary>
    [Test]
    public async Task Should_consume_the_cylinder_top_to_an_apex()
    {
        var (stock, rim, cap) = ReadStock();
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var lowerRim = ReadEdge(stock, edge => edge.StartVertex == edge.EndVertex &&
            edge.Curve.Evaluate(edge.Interval.Min).Z == 0);
        var lowerCap = stock.GetRadialEdgeUses(lowerRim).ToArray().Single(use =>
            stock.GetFace(use.Face).SurfaceLabel is not CylinderFaceLabel).Face;
        var seam = ReadEdge(stock, edge => edge.StartVertex != edge.EndVertex);
        var originalSeam = stock.GetEdge(seam);
        var native = ChamferSize.FromSetbacks(10, 10);

        var inserted = ExactRoundBuilder.TryInsertCircularChamfer(stock, rim, cap, native, out var result, out var made);

        await Assert.That(inserted).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(before);
        await Assert.That(ReferenceEquals(stock.GetFace(lowerCap), result!.GetFace(lowerCap))).IsTrue();
        await Assert.That(ReferenceEquals(stock.GetEdge(lowerRim).Curve, result!.GetEdge(lowerRim).Curve)).IsTrue();
        await Assert.That(ReferenceEquals(originalSeam.Curve, result!.GetEdge(seam).Curve)).IsTrue();
        await Assert.That(result!.GetEdge(seam).Interval).IsEqualTo(new ParameterInterval(0, .5));

        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(result!)))!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((3, 4, 3, 3));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(4000 * Math.PI / 3).Within(1e-6);

        var face = body.GetFace(made);
        var cone = face.SurfaceLabel as ConeFaceLabel ?? throw new InvalidOperationException("The apex face must have its exact cone support.");
        await Assert.That(cone.Frame.Origin).IsEqualTo(new Point3d(0, 0, 10));
        await Assert.That(cone.RadiusAtOrigin).IsEqualTo(10d);
        await Assert.That(cone.HalfAngleRadians).IsEqualTo(-Math.PI / 4);
        var loop = body.GetLoop(face.Loops[0]);
        var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
        var singular = trims.Single(trim => trim.SingularVertex.HasValue);
        await Assert.That(body.GetVertex(singular.SingularVertex!.Value).Point).IsEqualTo(new Point3d(0, 0, 20));
        var seamUses = trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge)
            .Single(group => group.Count() == 2).ToArray();
        await Assert.That(seamUses[0].IsReversed).IsNotEqualTo(seamUses[1].IsReversed);
    }

    /// <summary>Refuses a chamfer that would extend past the axis.</summary>
    [Test]
    public async Task Should_refuse_an_exterior_chamfer_past_the_axis()
    {
        var (stock, rim, cap) = ReadStock();
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var size = ChamferSize.FromSetbacks(10.1, 10.1);
        await Assert.That(ExactRoundBuilder.TryInsertCircularChamfer(stock, rim, cap, size, out var result, out _)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(before);
    }

    private static (Brep Stock, BrepEdgeId Rim, BrepFaceId Cap) ReadStock()
    {
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 20));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(record, validateTopology: true);
        var angle = 100 * Math.PI / 180;
        if (stock.ClosestEdgeTo(new(10 * Math.Cos(angle), 10 * Math.Sin(angle), 20)) is not { Edge: { } rim, Distance: <= 1e-8 })
            throw new InvalidOperationException("The native circular chamfer guide was not found.");
        var cap = stock.GetRadialEdgeUses(rim).ToArray().Single(use =>
            stock.GetFace(use.Face).SurfaceLabel is not CylinderFaceLabel).Face;
        return (stock, rim, cap);
    }

    private static BrepEdgeId ReadEdge(Brep body, Func<BrepEdge, bool> matches) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => matches(body.GetEdge(id)));
}
