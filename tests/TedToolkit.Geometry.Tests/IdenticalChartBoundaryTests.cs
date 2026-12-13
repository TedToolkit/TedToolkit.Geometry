// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises an owned region boundary in the identical spline chart of topology/face/p3.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class IdenticalChartBoundaryTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Coincident_saddles_keep_the_authored_spatial_boundary_and_both_trim_clocks(bool reverse, bool swap)
    {
        var (source, entire) = CreateSheets(reverse, 6e-5, 1e-4);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var first = swap ? entire : source;
        var second = swap ? source : entire;
        var result = first.IntersectBoundary(new(0), second, new(0), 1e-7);
        await Assert.That(result.Curves.Length).IsEqualTo(4);
        var lower = result.Curves.ToArray().Single(c => Math.Abs(c.FirstParameters.Evaluate(.5).Y - .25) < 1e-12);
        await Assert.That(lower.Interval).IsEqualTo(new ParameterInterval(.25, .75));
        await Assert.That(lower.IsCoincidentBoundary).IsTrue();
        foreach (var t in new[] { .25, .375, .5, .625, .75 })
        {
            var u = reverse ? 1 - t : t;
            var expected = source.GetEdge(new(0)).Curve.Evaluate(u);
            await Assert.That(lower.Curve.Evaluate(t).OffsetFrom(expected).Length).IsLessThan(1e-14);
            await Assert.That(lower.FirstParameters.Evaluate(t)).IsEqualTo(new Point2d(u, .25));
            await Assert.That(lower.SecondParameters.Evaluate(t)).IsEqualTo(new Point2d(u, .25));
        }
    }

    [Test]
    public async Task Zero_zone_saddles_accept_registered_isocurves_and_refuse_a_nonzero_spatial_gap()
    {
        var (clean, peer) = CreateSheets(false, 0, 0);
        await Assert.That(clean.IntersectBoundary(new(0), peer, new(0), 1e-4).Curves.Length).IsEqualTo(4);
        var (off, _) = CreateSheets(false, 1e-6, 0);
        await Assert.That(() => off.IntersectBoundary(new(0), peer, new(0), 1e-4)).Throws<ArithmeticException>();
    }

    private static (Brep Source, Brep Entire) CreateSheets(bool reverse, double height, double zone)
    {
        var surface = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var entire = BrepPrimitives.CreateSurfaceSheet(surface, tolerance: zone);
        var inner = BrepPrimitives.CreateSurfaceSheet(surface, new Bounds2d(.25, .25, .75, .75), zone);
        var record = BrepConverter.ToRecordWithRadialUses(inner);
        var face = record.Faces[0] with { Surface = BrepConverter.ToRecord(entire).Faces[0].Surface, ModeledDomain = null };
        var edge = record.Edges[0];
        var spatial = (SplineCurveRecord)edge.Curve;
        if (height != 0)
        {
            var mid = new Coordinate3(.5 - .25 * height, .25 - .5 * height, .125 + height);
            spatial = new(2, [spatial.Controls[0], mid, spatial.Controls[^1]], [.25, .25, .25, .75, .75, .75], []);
        }
        edge = edge with { Curve = spatial, IsRayTraversalReversed = reverse, Tolerance = Math.Max(zone, height) };
        record = record with { Edges = record.Edges.SetItem(0, edge), Faces = record.Faces.SetItem(0, face) };
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return (BrepConverter.ToKernel(record, true), entire);
    }
}
