// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts wr697_end_and_join.rs::a_mixed_convexity_end_on_a_sloped_wall_has_its_closed_form.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeSlopedLedgeRoundTests
{
    /// <summary>Rounds the lower ledge to the continued sloped wall without changing the held edge carriers.</summary>
    [Test]
    public async Task Should_end_the_native_ledge_round_on_the_continued_sloped_wall()
    {
        const double radius = 2;
        const double volume = 17550 - 78 + 19.4 * Math.PI;
        var stock = ReadStock();
        var before = JsonSerializer.Serialize(stock);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        if (source.ClosestEdgeTo(new(30, 0, 10)) is not { Edge: { } guide, Distance: <= 1e-8 })
            throw new InvalidOperationException("The native ledge guide was not found.");
        await Assert.That(source.GetEdge(guide).Interval).IsEqualTo(new ParameterInterval(.5, 1));

        var accepted = BrepOperations.TryRoundSelectedEdges(stock, [new(guide, radius)], out var portable, out var made);
        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(1);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);

        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(portable))!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((9, 21, 14));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-6);
        await Assert.That(body.Vertices.ToArray().Count(vertex =>
            vertex.Point.OffsetFrom(new(20.6, 0, 8)).Length <= 1e-8)).IsEqualTo(1);

        var roundedFace = body.GetFace(made[0]);
        var cylinder = roundedFace.SurfaceLabel as CylinderFaceLabel ??
            throw new InvalidOperationException("The selected ledge must produce a cylindrical band.");
        await Assert.That(cylinder.Radius).IsEqualTo(radius);
        await Assert.That(Math.Abs(cylinder.Frame.ZAxis.X)).IsEqualTo(1d);
        await Assert.That(roundedFace.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, radius))).IsTrue();

        var untouched = source.Vertices.ToArray().Where(vertex => !IsOldLedgeEnd(vertex.Point)).ToArray();
        await Assert.That(untouched.Length).IsEqualTo(10);
        await Assert.That(untouched.Single(vertex => vertex.Point == new Point3d(20, 30, 10)).Tolerance).IsEqualTo(1e-5);
        var resultVertices = body.Vertices.ToArray();
        foreach (var original in untouched)
        {
            var verticesAtPoint = resultVertices.Where(vertex => vertex.Point == original.Point).ToArray();
            await Assert.That(verticesAtPoint.Length).IsEqualTo(1);
            await Assert.That(verticesAtPoint.Single().Tolerance).IsEqualTo(original.Tolerance);
        }

        var held = 0;
        var shortened = 0;
        var extended = 0;
        for (var i = 0; i < stock.Edges.Length; i++)
        {
            if (i == guide.Index)
                continue;
            var old = source.GetEdge(new(i));
            var a = source.GetVertex(old.StartVertex!.Value).Point;
            var b = source.GetVertex(old.EndVertex!.Value).Point;
            var movedStart = IsOldLedgeEnd(a);
            var movedEnd = IsOldLedgeEnd(b);
            if ((movedStart || movedEnd) && (movedStart ? b : a) == new Point3d(17, 0, 20))
            {
                extended++;
                continue;
            }
            var original = stock.Edges[i];
            var carrier = JsonSerializer.Serialize(original.Curve);
            var matching = record.Edges.Where(edge => JsonSerializer.Serialize(edge.Curve) == carrier &&
                edge.IsRayTraversalReversed == original.IsRayTraversalReversed && edge.Tolerance == original.Tolerance &&
                (movedStart ? edge.Start > original.Start : edge.Start == original.Start) &&
                (movedEnd ? edge.End < original.End : edge.End == original.End)).ToArray();
            await Assert.That(matching.Length).IsEqualTo(1);
            if (movedStart || movedEnd)
                shortened++;
            else
                held++;
        }
        await Assert.That((held, shortened, extended)).IsEqualTo((13, 3, 1));
    }

    private static bool IsOldLedgeEnd(Point3d point) => point is { X: 20 or 40, Y: 0, Z: 10 };

    private static BrepRecord ReadStock()
    {
        if (!Frame3d.TryCreateOrthonormal(default, new(1, 0, 0), new(0, 0, -1), out var frame))
            throw new InvalidOperationException("The vertical profile needs a finite frame.");
        var profile = new PlanarProfileLoop([
            new ProfileLine(new(0, -10), new(0, -20)), new ProfileLine(new(0, -20), new(17, -20)),
            new ProfileLine(new(17, -20), new(20, -10)), new ProfileLine(new(20, -10), new(0, -10)),
        ]);
        var lower = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 10);
        var upper = BrepPrimitives.CreateProfilePrism(new(profile), frame, 0, 30);
        return BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(lower),
            BrepConverter.ToRecordWithRadialUses(upper), BrepBooleanOperation.Union);
    }
}
