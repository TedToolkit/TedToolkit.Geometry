// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/src/offset/tests.rs::drilled_half_torus and its two shell cases.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class NativeDrilledHalfTorusShellTests
{
    /// <summary>Shells the trimmed full torus with its actual blind drill and preserves only the applicable inset meridian.</summary>
    [Test]
    [Arguments(37.04998, .8, 3607.14296142514, false)]
    [Arguments(37, .01, 47.4980209984037, true)]
    public async Task Should_shell_stock_cut_from_the_full_torus(double center, double wall, double volume, bool retainedSeam)
    {
        var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, 30, 8);
        var upper = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-40, -40, 0)), 80, 80, 16);
        var half = Brep.Boolean(torus, upper, BrepBooleanOperation.Intersection);
        var drill = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(center, 0, 0)), .95, 4);
        var source = Brep.Boolean(half, drill, BrepBooleanOperation.Difference);
        var opening = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => source.GetFace(id).Loops.Length == 3 && source.GetFace(id).Plane is not null);
        var sourceTorus = source.Faces.ToArray().Single(face => face.SurfaceLabel is TorusFaceLabel);
        await Assert.That(sourceTorus.NurbsForm.ControlPointCountV).IsEqualTo(9);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var portable = BrepOperations.Shell(BrepConverter.ToRecordWithRadialUses(source), -wall, [opening]);

        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-5);
        await Assert.That(result.Faces.Length).IsEqualTo(retainedSeam ? 9 : 8);
        var inset = Enumerable.Range(0, result.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => result.GetFace(id).SurfaceLabel is TorusFaceLabel label && Math.Abs(label.MinorRadius - (8 - wall)) < 1e-8);
        var outwardMeridians = Enumerable.Range(0, result.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
        {
            var edge = result.GetEdge(id);
            return edge.StartVertex is { } first && edge.EndVertex is { } last && first != last &&
                result.GetVertex(first).Point.X > center && result.GetVertex(last).Point.X > center &&
                result.GetRadialEdgeUses(id) is [var a, var b] && a.Face == inset && b.Face == inset && a.IsUpper != b.IsUpper;
        }).ToArray();
        await Assert.That(outwardMeridians.Length).IsEqualTo(retainedSeam ? 1 : 0);
    }
}
