// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeCircularChamferRetainedCapTests
{
    /// <summary>Retains the small disk in the regular cases immediately before the #17198 apex.</summary>
    [Test]
    [Arguments(9.9, true)]
    [Arguments(9.9, false)]
    [Arguments(9.99, true)]
    [Arguments(9.99, false)]
    public async Task Should_retain_the_disk_and_the_named_first_rail(double setback, bool capFirst)
    {
        var topRadius = 10 - setback;
        var wallEnd = 20 - setback;
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 20));
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var topRim = ReadRim(stock, 20);
        var bottomRim = ReadRim(stock, 0);
        var uses = stock.GetRadialEdgeUses(topRim).ToArray();
        var wall = uses.Single(use => stock.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel).Face;
        var cap = uses.Single(use => use.Face != wall).Face;
        var lower = stock.GetRadialEdgeUses(bottomRim).ToArray().Single(use => use.Face != wall).Face;
        var seam = stock.GetLoop(stock.GetFace(wall).Loops[0]).Edges.ToArray().GroupBy(use => use.Edge)
            .Single(group => group.Count() == 2).Key;

        var inserted = ExactRoundBuilder.TryInsertCircularChamfer(stock, topRim, capFirst ? cap : wall,
            ChamferSize.FromSetbacks(setback, setback), out var result, out var made);

        await Assert.That(inserted).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(before);
        await Assert.That(ReferenceEquals(result!.GetFace(lower), stock.GetFace(lower))).IsTrue();
        await Assert.That(ReferenceEquals(result!.GetFace(cap), stock.GetFace(cap))).IsTrue();
        await Assert.That(ReferenceEquals(result!.GetEdge(bottomRim).Curve, stock.GetEdge(bottomRim).Curve)).IsTrue();
        await Assert.That(ReferenceEquals(result!.GetEdge(seam).Curve, stock.GetEdge(seam).Curve)).IsTrue();
        await Assert.That(result!.GetEdge(seam).Interval).IsEqualTo(new ParameterInterval(0, wallEnd / 20));
        await Assert.That(result!.GetEdge(topRim).Interval).IsEqualTo(stock.GetEdge(topRim).Interval);

        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(result!)))!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var full = restored.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(restored.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((restored.Faces.Length, restored.Edges.Length, restored.Vertices.Length, restored.Loops.Length))
            .IsEqualTo((4, 5, 3, 4));
        var volume = Math.PI * (100 * wallEnd + setback * (100 + 10 * topRadius + topRadius * topRadius) / 3);
        await Assert.That(restored.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-6);

        var bevel = restored.GetFace(made);
        await Assert.That(bevel.SurfaceLabel is ConeFaceLabel).IsTrue();
        var domain = bevel.Surface.ActiveSurfaceBounds;
        await Assert.That(domain.U).IsEqualTo(stock.GetEdge(topRim).Interval);
        var firstRail = bevel.Surface.Evaluate(domain.U.Min, domain.V.Min);
        await Assert.That(firstRail.Z).IsEqualTo(capFirst ? 20 : wallEnd).Within(1e-12);
        await Assert.That(double.Hypot(firstRail.X, firstRail.Y)).IsEqualTo(capFirst ? topRadius : 10).Within(1e-12);
        var top = restored.GetLoop(restored.GetFace(cap).Loops[0]).Edges[0].Edge;
        await Assert.That(restored.GetEdge(top).Interval).IsEqualTo(stock.GetEdge(topRim).Interval);
        await Assert.That(double.Hypot(restored.GetEdge(top).Curve.Evaluate(domain.U.Min).X,
            restored.GetEdge(top).Curve.Evaluate(domain.U.Min).Y)).IsEqualTo(topRadius).Within(1e-12);
    }

    private static BrepEdgeId ReadRim(Brep body, double z) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            return edge.StartVertex == edge.EndVertex && edge.Curve.Evaluate(edge.Interval.Min).Z == z;
        });
}
