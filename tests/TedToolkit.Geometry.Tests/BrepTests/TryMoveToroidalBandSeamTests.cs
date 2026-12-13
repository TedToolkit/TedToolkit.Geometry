// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the shortest gap of solidcore-ops/tests/blend.rs's #19689 half torus.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class TryMoveToroidalBandSeamTests
{
    /// <summary>Moves the half torus meridian into its notch when both new endpoints are inside the stored tube chart.</summary>
    [Test]
    public async Task Should_move_the_seam_between_two_trimmed_torus_boundaries()
    {
        const double major = 1.8;
        const double minor = .6;
        const double notch = .07;
        var radius = major + minor;
        var phi = Math.Asin((9e-5 + notch) / radius);
        var (sin, cos) = Math.SinCos(phi);
        var direction = new Vector3d(cos, sin, 0);
        var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, major, minor);
        var below = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-3.4, -3.4, -1.6)), 6.8, 6.8, 1.6);
        var cutter = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(direction.Scale(radius)), notch, .3);
        var half = BrepOperations.Boolean(Record(torus), Record(below), BrepBooleanOperation.Difference);
        var sharp = BrepOperations.Boolean(half, Record(cutter), BrepBooleanOperation.Difference);
        sharp.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(sharp, validateTopology: true);
        var wall = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => stock.GetFace(id).SurfaceLabel is TorusFaceLabel);
        var cap = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => stock.GetFace(id) is { Plane: not null, Loops.Length: 2 });

        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.TryMoveToroidalBandSeam(wall, Frame3d.Identity.XAxis, out var kept)).IsFalse();
        await Assert.That(ReferenceEquals(stock, kept)).IsTrue();
        await Assert.That(stock.TryMoveToroidalBandSeam(wall, direction, out var moved)).IsTrue();
        var result = Record(moved);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(result, validateTopology: true);
        var wallFace = restored.GetFace(wall);
        var label = (TorusFaceLabel)wallFace.SurfaceLabel!;
        var seam = restored.GetFaceEdgeIds(wall).Single(id => restored.GetRadialEdgeUses(id) is [var a, var b] &&
            a.Face == wall && b.Face == wall && a.IsUpper != b.IsUpper);
        var range = restored.GetEdge(seam).Interval;
        var expectedHeight = Math.Sqrt(minor * minor - (minor - notch) * (minor - notch));
        var endHeights = new[] { restored.GetEdge(seam).StartVertex!.Value, restored.GetEdge(seam).EndVertex!.Value }
            .Select(id => restored.GetVertex(id).Point.Z).Order().ToArray();

        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(restored.Faces.Length).IsEqualTo(stock.Faces.Length);
        await Assert.That(restored.GetFace(cap).Loops.Length).IsEqualTo(2);
        await Assert.That(wallFace.Loops.Length).IsEqualTo(1);
        await Assert.That(label.Frame.XAxis.Subtract(direction).Length).IsLessThan(1e-10);
        await Assert.That(range.Min).IsGreaterThan(wallFace.Surface.ActiveSurfaceBounds.V.Min);
        await Assert.That(range.Max).IsLessThan(wallFace.Surface.ActiveSurfaceBounds.V.Max);
        await Assert.That(endHeights[0]).IsEqualTo(0).Within(1e-10);
        await Assert.That(endHeights[1]).IsEqualTo(expectedHeight).Within(1e-5);
        await Assert.That(restored.TryBoundEdgeTrimGap(seam, 1e-8, out _)).IsTrue();
        await Assert.That(restored.GetVolume(1e-8)).IsEqualTo(stock.GetVolume(1e-8)).Within(1e-8);
    }

    private static BrepRecord Record(Brep body) => BrepConverter.ToRecordWithRadialUses(body);
}
