// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class CylinderAxialExtentParityTests
{
    private const double Tolerance = 1e-5;

    [Test]
    public async Task Should_read_the_standard_cylinder_extent_relative_to_its_frame()
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, 3)), 2.5, 5);
        var face = CylinderFace(body, 2.5);
        await Assert.That(body.GetCylinderAngleInV(face)).IsFalse();
        var extent = body.GetCylinderAxialExtent(face, Tolerance);
        await Assert.That(extent.HasValue).IsTrue();
        var result = extent.GetValueOrDefault();
        await Assert.That(result.WithinTolerance).IsTrue();
        await Assert.That(result.Range.Min).IsEqualTo(0d).Within(1e-9);
        await Assert.That(result.Range.Max).IsEqualTo(5d).Within(1e-9);
    }

    [Test]
    public async Task Should_distinguish_swapped_forms_and_fall_back_to_axial_seam_parameter_spans()
    {
        var body = QueryBody(2.5, [], domainEnd: 4);
        await Assert.That(body.GetCylinderAngleInV(new(0))).IsTrue();

        // The native fallback inspects a twice-used seam when the support's derivatives
        // cannot settle the chart orientation.
        var support = new BSplineSurface(1, 1,
            [default, default, default, default], [0, 0, 1, 1], [0, 0, 1, 1]);
        var seam = new BrepEdge(new LineSegment3d(new(2.5, 0, 0), new(2.5, 0, 4)), new(0, 1), null, null);
        var axialU = new LineSegment3d(default, new(4, 0, 0));
        var axialV = new LineSegment3d(default, new(0, 4, 0));

        await Assert.That(SeamBody(axialU).GetCylinderAngleInV(new(0))).IsTrue();
        await Assert.That(SeamBody(axialV).GetCylinderAngleInV(new(0))).IsFalse();
        var largeAxialU = new LineSegment3d(new(2e20, 3e20, 0), new(2e20 + 1e7, 3e20, 0));
        await Assert.That(SeamBody(largeAxialU).GetCylinderAngleInV(new(0))).IsTrue();
        await Assert.That(body.GetCylinderAngleInV(new(1))).IsNull();
        await Assert.That(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1).GetCylinderAngleInV(new(0))).IsNull();

        Brep SeamBody(ICurve3d pcurve) => new([], [seam],
            [new BrepLoop([new BrepEdgeUse(new(0), false, pcurve), new BrepEdgeUse(new(0), true, pcurve)])],
            [new BrepFace(support, [new(0)], false, surfaceLabel: new CylinderFaceLabel(Frame3d.Identity, 2.5))], [], []);
    }

    [Test]
    [Arguments(0d)]
    [Arguments(Math.PI)]
    public async Task Should_find_the_elliptical_rim_extremum_over_its_actual_interval(double start)
    {
        // p(theta) = (100 cos(theta), 100 sin(theta), 200 - 20 sin(theta)).
        // For the trimmed half of the ellipse, both endpoints are at z = 200.
        if (!Frame3d.TryCreateOrthonormal(new(0, 0, 200), new(1, 0, 0), new(0, 100, -20), out var frame))
            throw new InvalidOperationException("The native ellipse frame cannot be constructed.");
        var top = new Ellipse3d(frame, 100, double.Hypot(100, 20));
        var body = QueryBody(100, [new(top, new(start, Math.Tau), null, null)]);
        var extent = body.GetCylinderAxialExtent(new(0), Tolerance);
        await Assert.That(extent.HasValue).IsTrue();
        var result = extent.GetValueOrDefault();
        await Assert.That(result.WithinTolerance).IsTrue();
        await Assert.That(result.Range.Min).IsEqualTo(0d).Within(1e-9);
        await Assert.That(result.Range.Max).IsEqualTo(220d).Within(1e-9);
    }

    [Test]
    public async Task Should_find_the_interior_rational_bezier_rim_peak()
    {
        // The three exact 120-degree rational arcs from SolidCore's query.rs.
        var sqrt3 = Math.Sqrt(3);
        Point3d Point(double x, double y) => new(x, y, 200 - .2 * y);
        var top = new BSplineCurve(2,
            [Point(100, 0), Point(100, 100 * sqrt3), Point(-50, 50 * sqrt3),
                Point(-200, 0), Point(-50, -50 * sqrt3), Point(100, -100 * sqrt3), Point(100, 0)],
            [0, 0, 0, 1, 1, 2, 2, 3, 3, 3], [1, .5, 1, .5, 1, .5, 1]);
        var body = QueryBody(100, [new(top, new(0, 3), null, null)]);
        var extent = body.GetCylinderAxialExtent(new(0), Tolerance);
        await Assert.That(extent.HasValue).IsTrue();
        var result = extent.GetValueOrDefault();
        await Assert.That(result.WithinTolerance).IsTrue();
        await Assert.That(result.Range.Min).IsEqualTo(0d).Within(1e-9);
        await Assert.That(result.Range.Max).IsEqualTo(220d).Within(Tolerance);
    }

    [Test]
    public async Task Should_measure_the_traced_intersection_of_the_bore_and_the_curved_roof()
    {
        // The host's ring fixture cuts a radius-2.5 bore with a radius-50 cylinder
        // whose axis is parallel to Y and passes through z = 55. Keep the real
        // intersection trace and start the edge at its lowest point, so both
        // endpoint heights are 5 while the two interior peaks exceed them.
        if (!Frame3d.TryCreateFromStep(new(0, -20, 55), new(0, 1, 0), new(1, 0, 0), out var cutterFrame))
            throw new InvalidOperationException("The cutter frame cannot be constructed.");
        var bore = new CylinderSurface3d(Frame3d.Identity, 2.5);
        var cutter = new CylinderSurface3d(cutterFrame, 50);
        var points = new Point3d[65];
        for (var i = 0; i < points.Length - 1; i++)
        {
            var (sin, cos) = Math.SinCos(Math.PI / 2 + i * Math.Tau / (points.Length - 1));
            var x = 2.5 * cos;
            points[i] = new(x, 2.5 * sin, 55 - Math.Sqrt(2500 - x * x));
        }
        points[^1] = points[0];
        var leader = new Polyline3d(points);
        var trace = new SurfaceIntersectionCurve3d(bore, cutter, leader, 1e-8);
        var body = QueryBody(2.5, [new(trace, new(trace.DomainStart, trace.DomainEnd), null, null)]);
        var extent = body.GetCylinderAxialExtent(new(0), Tolerance);
        await Assert.That(extent.HasValue).IsTrue();
        var result = extent.GetValueOrDefault();
        await Assert.That(result.WithinTolerance).IsTrue();
        await Assert.That(result.Range.Min).IsEqualTo(0d).Within(1e-9);
        await Assert.That(result.Range.Max).IsEqualTo(55 - Math.Sqrt(2500 - 6.25)).Within(Tolerance);
    }

    [Test]
    public async Task Should_keep_capped_boundary_evidence_distinct_from_an_unreadable_edge()
    {
        // Each asymmetric arch requires subdivision to bound its off-midpoint peak.
        const int spans = 4000;
        var knots = new double[2 * spans + 4];
        var points = new Point3d[2 * spans + 1];
        points[0] = new(10, 0, 10);
        for (var i = 1; i < spans; i++)
            knots[2 * i + 1] = knots[2 * i + 2] = i;
        knots.AsSpan(knots.Length - 3).Fill(spans);
        for (var i = 0; i < spans; i++)
        {
            points[2 * i + 1] = new(10, 0, 12);
            points[2 * i + 2] = new(10, 0, i % 2 == 0 ? 10.5 : 10);
        }
        var top = new BSplineCurve(2, points, knots);
        var body = QueryBody(10, [new(top, new(0, spans), null, null)]);
        var extent = body.GetCylinderAxialExtent(new(0), Tolerance);
        await Assert.That(extent.HasValue).IsTrue();
        var result = extent.GetValueOrDefault();
        await Assert.That(result.WithinTolerance).IsFalse();
        await Assert.That(result.Range.Min).IsEqualTo(0d).Within(1e-9);
        await Assert.That(result.Range.Max).IsGreaterThan(11d);

        await Assert.That(QueryBody(10, [default]).GetCylinderAxialExtent(new(0), Tolerance)).IsNull();
        await Assert.That(QueryBody(10, []).GetCylinderAxialExtent(new(0), Tolerance)).IsNull();
        await Assert.That(body.GetCylinderAxialExtent(new(0), 0)).IsNull();
        await Assert.That(body.GetCylinderAxialExtent(new(0), double.NaN)).IsNull();
        await Assert.That(body.GetCylinderAxialExtent(new(1), Tolerance)).IsNull();
        await Assert.That(() => body.GetCylinderAxialExtent(new(0), Tolerance, new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_measure_an_extruded_washer_on_its_axial_chart_through_the_portable_hole_stack_query()
    {
        var ring = Ring(5, 2.25, 2.5);
        var face = CylinderFace(ring, 2.25);
        await Assert.That(ring.GetCylinderAngleInV(face)).IsTrue();
        var result = HoleStackOperations.Find([BrepConverter.ToRecord(ring)], new(.01, .01));
        await Assert.That(result.Unstacked.Length).IsEqualTo(1);
        await Assert.That(result.Unstacked[0].Diameter).IsEqualTo(4.5).Within(Tolerance);
        await Assert.That(result.Unstacked[0].Depth).IsEqualTo(2.5).Within(Tolerance);
    }

    [Test]
    public async Task Should_read_a_bore_with_two_authored_circular_rim_labels()
    {
        // The annular primitive stores circular labels alongside spline carriers.
        var body = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity.Translate(new(3, 4, 7)),
            5, 2.5, 5, 0, 360);
        var face = CylinderFace(body, 2.5);
        await Assert.That(body.GetFaceEdgeIds(face).Count(id => body.GetEdge(id).CurveLabel is Circle3d)).IsEqualTo(2);
        var result = HoleStackOperations.Find([BrepConverter.ToRecord(body)], new(.01, .01));
        await Assert.That(result.Unstacked.Length).IsEqualTo(1);
        await Assert.That(result.Unstacked[0].Diameter).IsEqualTo(5d).Within(Tolerance);
        await Assert.That(result.Unstacked[0].Depth).IsEqualTo(5d).Within(Tolerance);
    }

    private static Brep Ring(double outside, double inside, double height)
    {
        var outer = new PlanarProfileLoop([new ProfileArc(default, outside, 0, Math.Tau)]);
        var inner = new PlanarProfileLoop([new ProfileArc(default, inside, 0, -Math.Tau)]);
        return BrepPrimitives.CreateProfilePrism(new(outer, [inner]), Frame3d.Identity, 0, height);
    }

    private static BrepFaceId CylinderFace(Brep body, double radius) =>
        Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel cylinder && Math.Abs(cylinder.Radius - radius) < Tolerance);

    // As in the native query fixtures, only the face label, boundary and chart are needed.
    private static Brep QueryBody(double radius, BrepEdge[] otherEdges, double domainEnd = 220)
    {
        var support = SurfaceOfRevolution3d.CreateCylinder(Frame3d.Identity, radius, new(0, domainEnd))
            .ToBSplineSurface().SwapUV();
        BrepEdge[] edges = [new(new Circle3d(Frame3d.Identity, radius), new(0, Math.Tau), null, null), .. otherEdges];
        var uses = new BrepEdgeUse[edges.Length];
        for (var i = 0; i < uses.Length; i++)
            uses[i] = new(new(i), false, new LineSegment3d(default, new(1, 0, 0)));
        return new([], edges, [new BrepLoop(uses)],
            [new BrepFace(support, [new(0)], false, surfaceLabel: new CylinderFaceLabel(Frame3d.Identity, radius))], [], []);
    }
}
