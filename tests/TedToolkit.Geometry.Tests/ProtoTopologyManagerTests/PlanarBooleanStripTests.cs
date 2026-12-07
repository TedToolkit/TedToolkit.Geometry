// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarBooleanStripTests
{
    private const double Tolerance = 1e-5;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_declare_the_endpoints_of_a_retained_exit_before_creating_vertices(bool notch)
    {
        const double width = 5e-5;
        (double X, double Y)[] outline = notch
            ? [(-2, -1), (1, -1), (1, 0), (width, 0), (width, 2), (1, 2), (1, 3), (-2, 3)]
            : [(-2, -1), (1, -1), (1, 3), (-2, 3)];
        var a = Polygon(outline);
        var left = Rectangle(new(0, 0, -width * .1), -1, -width, 0);
        var right = Rectangle(default, -width, 2, .1);
        var b = BrepStitcher.IntoShell([left, right], 1e-8).Body;
        var result = ProtoTopologyManager.IntersectBodyFaces(a, b, Tolerance, applyBooleanStripRules: true);
        var bands = result.Topology.DeclaredContacts.ToArray();
        foreach (var y in new[] { 0d, 2d })
        {
            var end = new Point3d(0, y, 0);
            var nearby = new Point3d(-width, y, -width * .1);
            await Assert.That(bands.Any(region => region.Contains(end) && region.Contains(nearby))).IsTrue()
                .Because($"expected an endpoint contact at y={y} ({bands.Length} contacts)");
            if (notch)
                await Assert.That(bands.Any(region => region.Contains(nearby) && region.Contains(new(width, y, 0)))).IsTrue();
        }
    }

    [Test]
    [Arguments("strip", .0001, -.0001, .1, 0d, 1e-5, false, 0d)]
    [Arguments("exit", 1d, -.0001, .1, 0d, 1e-5, false, 0d)]
    [Arguments("touch", 0d, 0d, .1, 0d, 1e-5, false, 0d)]
    [Arguments("bowed", .0001, -.0001, .1, .01, 1e-5, false, 0d)]
    [Arguments("grown", .0001, -.0001, .1, 0d, .001, false, 0d)]
    [Arguments("reversed", .0001, -.0001, .1, 0d, 1e-5, true, 0d)]
    [Arguments("translated", .0001, -.0001, .1, 0d, 1e-5, false, 1e7)]
    [Arguments("parallel", .0001, -.0001, 1e-7, 0d, 1e-5, false, 0d)]
    public async Task Should_compare_the_certificate_for_both_operand_orders(string name, double right, double left,
        double slope, double bow, double edgeTolerance, bool reversed, double shift)
    {
        var origin = new Point3d(shift, shift, shift);
        var first = Rectangle(origin, -2, right, 0, bow, edgeTolerance);
        var second = Rectangle(origin, left, 2, slope);
        var planeA = new PlanarSurface3d(origin, new(1, 0, 0), new(0, 1, 0));
        var planeB = new PlanarSurface3d(origin, new(1, 0, slope), new(0, reversed ? -1 : 1, 0));

        var expected = (await Observations())[name][0] == 1;
        await Assert.That(ProtoTopologyManager.IsCrossingInsidePlanarStrip((first, new(0)), planeA, (second, new(0)), planeB))
            .IsEqualTo(expected);
        await Assert.That(ProtoTopologyManager.IsCrossingInsidePlanarStrip((second, new(0)), planeB, (first, new(0)), planeA))
            .IsEqualTo(expected);
    }

    [Test]
    [Arguments(.0001, 0)]
    [Arguments(1d, 1)]
    public async Task Should_filter_the_false_crossing_before_publishing_proto_topology(double right, int count)
    {
        var a = Rectangle(default, -2, right, 0);
        var b = Rectangle(default, -.0001, 2, .1);
        var geometric = ProtoTopologyManager.IntersectBodyFaces(a, b, Tolerance);
        var filtered = ProtoTopologyManager.IntersectBodyFaces(a, b, Tolerance, applyBooleanStripRules: true);
        await Assert.That(geometric.Edges.Length).IsEqualTo(1);
        await Assert.That(filtered.Edges.Length).IsEqualTo(count);
        await Assert.That(filtered.IsolatedVertices.IsEmpty).IsTrue();
        await Assert.That(filtered.CoincidentFaces.IsEmpty).IsTrue();
        if (count == 1)
        {
            var edge = filtered.Topology.GetEdge(filtered.Edges[0]);
            await Assert.That(edge.Curve.Evaluate(edge.Interval.Min).MaximumMagnitude).IsLessThan(3);
            var span = edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(edge.Curve.Evaluate(edge.Interval.Min));
            await Assert.That(span.Length).IsEqualTo(2d).Within(1e-8);
        }
    }

    [Test]
    [Arguments("band-line", 10d, 0d)]
    [Arguments("band-bowed", 10d, 3e-5)]
    [Arguments("band-short", 9.5, 0d)]
    [Arguments("band-far-end", 9.999981, 0d)]
    public async Task Should_compare_strip_coverage_offsets_and_endpoint_slack(string name, double end, double bow)
    {
        var expected = (await Observations())[name];
        var a = new Point3d(0, 1e-4, 0);
        var b = new Point3d(end, 1e-4, 0);
        RoundedVector3d[] hull = [new(a), new(new Point3d(5, 1e-4 + bow, 0)), new(b)];
        var crossing = new LineSegment3d(default, new(10, 0, 0));
        var accepted = ProtoTopologyManager.TryReadStripOffset(crossing, a, b, hull, Tolerance, 2e-5, out var offset, out var slack);
        await Assert.That(accepted).IsEqualTo(expected[0] == 1);
        if (accepted)
        {
            await Assert.That(offset.Subtract(new(expected[1], expected[2], expected[3])).Length).IsLessThan(1e-15);
            await Assert.That(Math.Abs(slack - expected[4])).IsLessThan(5e-14);
            var contact = new ContactRegion3d(new(crossing.End, crossing.End.Along(offset, 1)), 2e-5 + slack);
            await Assert.That(contact.Contains(b)).IsTrue();
        }
    }

    private static Brep Rectangle(Point3d origin, double lo, double hi, double slope, double bow = 0, double edgeTolerance = Tolerance)
    {
        Point3d At(double x, double y) => origin.Along(new(x, y, slope * x), 1);
        var low = At(lo, 0);
        var start = At(hi, 0);
        var end = At(hi, 2);
        var high = At(lo, 2);
        ICurve3d edge = bow == 0 ? new LineSegment3d(start, end) :
            BSplineCurve.CreateCubicFromControlPoints([start, At(hi + bow, .7), At(hi + bow, 1.3), end]);
        var body = BrepPrimitives.CreatePlanarFaces([new LineSegment3d(low, start), edge,
            new LineSegment3d(end, high), new LineSegment3d(high, low)]);
        return new Brep(body.Vertices.ToArray(), Array.ConvertAll(body.Edges.ToArray(), e => e with { Tolerance = edgeTolerance }),
            body.Loops.ToArray(), body.Faces.ToArray(), body.Shells.ToArray(), body.Regions.ToArray(), Tolerance);
    }

    private static Brep Polygon((double X, double Y)[] outline)
    {
        var edges = new ICurve3d[outline.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            var a = outline[i];
            var b = outline[(i + 1) % edges.Length];
            edges[i] = new LineSegment3d(new(a.X, a.Y, 0), new(b.X, b.Y, 0));
        }
        return BrepPrimitives.CreatePlanarFaces(edges);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Observations() =>
        SolidCoreReference.ReadObservations("planar_boolean_strips", "TEDTOOLKIT_PLANAR_BOOLEAN_STRIPS_REFERENCE");
}
