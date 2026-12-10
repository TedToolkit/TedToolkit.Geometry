// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Replays the solid case of deform/brep.rs::dome_control_surface_shapes_box_and_sheet.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class NativeNormalDomeBoxMorphTests
{
    /// <summary>Carries the solid's positive normal height onto the native quadratic dome with its topology and UV clocks.</summary>
    [Test]
    public async Task Should_morph_the_native_box_along_the_dome_normals()
    {
        const double tolerance = .01;
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 2);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var map = CreateDomeMap();

        await Assert.That(BrepOperations.TryMorph(input, map, tolerance, out var moved)).IsTrue();
        var record = moved ?? throw new InvalidOperationException("The outward normal layer must produce a solid.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record.Loops)).IsEqualTo(JsonSerializer.Serialize(input.Loops));

        await AssertCenter(new(5, 5, 0), new(5, 5, 3));
        await AssertCenter(new(5, 5, 2), new(5, 5, 5));
        var rim = Enumerable.Range(0, source.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = source.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint) == new Point3d(0, 5, 2);
        });
        var former = source.GetEdge(rim);
        var after = body.GetEdge(rim);
        var normalLength = Math.Sqrt(2.44);
        var flank = new Point3d(-2.4 / normalLength, 5, 2 / normalLength);
        await Assert.That(after.Interval).IsEqualTo(former.Interval);
        await Assert.That(after.Curve.Evaluate(after.Interval.Midpoint).OffsetFrom(flank).Length).IsLessThanOrEqualTo(tolerance / 4);
        await Assert.That(body.TryBoundEdgeTrimGap(rim, tolerance, out var lift)).IsTrue();
        await Assert.That(lift).IsLessThanOrEqualTo(tolerance);

        var volume = body.GetVolume(1e-5);
        await Assert.That(volume).IsGreaterThan(220);
        await Assert.That(volume).IsLessThan(360);

        async Task AssertCenter(Point3d original, Point3d expected)
        {
            var id = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i)).Single(face =>
            {
                var chart = source.GetFace(face).Surface;
                var middle = chart.ActiveSurfaceBounds.Midpoint;
                return chart.Evaluate(middle.X, middle.Y) == original;
            });
            var uv = source.GetFace(id).Surface.ActiveSurfaceBounds.Midpoint;
            var point = body.GetFace(id).Surface.Evaluate(uv.X, uv.Y);
            await Assert.That(point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(tolerance / 4);
        }
    }

    /// <summary>Rejects a height that reverses a corner direction of the native normal layer.</summary>
    [Test]
    public async Task Should_refuse_the_box_when_the_dome_normals_cross()
    {
        // The corner principal curvatures are ±.48. The smaller tangential derivative
        // of the normal map changes sign before the top of this stock.
        var input = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 2.1));
        await Assert.That(BrepOperations.TryMorph(input, CreateDomeMap(), .01, out var moved)).IsFalse();
        await Assert.That(moved).IsNull();
    }

    private static SurfaceMorphMap CreateDomeMap()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var dome = new BSplineSurface(2, 2,
            [new(0, 0, 0), new(0, 5, 0), new(0, 10, 0),
             new(5, 0, 0), new(5, 5, 12), new(5, 10, 0),
             new(10, 0, 0), new(10, 5, 0), new(10, 10, 0)],
            [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
        return new(plane, new(0, 0, 10, 10), dome, new(0, 0, 1, 1),
            new(OffsetMode: SurfaceMorphOffsetMode.NormalToNormal));
    }
}
