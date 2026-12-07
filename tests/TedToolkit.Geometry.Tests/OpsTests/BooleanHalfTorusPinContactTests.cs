// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the first join in solidcore-ops/tests/boolean.rs::two_pins_overlapping_a_hair_past_the_tolerance_join_under_a_half_torus.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class BooleanHalfTorusPinContactTests
{
    private const double PinRadius = .95;
    private const double PinHeight = 1.9;
    private const double NativeOverlap = 1.01e-5;
    private const double MajorRadius = 30;
    private const double TubeRadius = 8;
    private const double Tolerance = 1e-5;

    /// <summary>Retains both spline caps, their winding, and matching circular pcurves after Record exchange.</summary>
    [Test]
    [Arguments(PinRadius, PinRadius, .6131)]
    [Arguments(.08, .035, -.41)]
    public async Task Should_keep_spline_caps_on_a_moved_conic_solid(double bottomRadius, double topRadius, double phase)
    {
        var frame = PinFrame(new(36.4, .95, -PinHeight), phase);
        var conic = bottomRadius == topRadius
            ? BrepPrimitives.CreateCylinder(frame, bottomRadius, PinHeight)
            : BrepPrimitives.CreateCone(frame, bottomRadius, topRadius, PinHeight);
        var record = BrepConverter.ToRecordWithRadialUses(conic);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var copy = BrepConverter.ToKernel(record, validateTopology: true);

        foreach (var bottom in new[] { true, false })
        {
            var index = bottom ? 1 : 2;
            var radius = bottom ? bottomRadius : topRadius;
            var face = copy.GetFace(new(index));
            var plane = copy.TryReadBooleanCylinderCapPlane(new(index), Tolerance);
            var origin = bottom ? frame.Origin : frame.Origin.Along(frame.ZAxis, PinHeight);
            var use = copy.GetLoop(face.Loops[0]).Edges.ToArray().Single();
            var edge = copy.GetEdge(use.Edge);
            var parameter = edge.Interval.Evaluate(.37);
            var uv = use.ParameterCurve.Evaluate(parameter);
            await Assert.That(record.Faces[index].Plane).IsNull();
            await Assert.That(record.Faces[index].Surface).IsNotNull();
            await Assert.That(face.Plane).IsNull();
            await Assert.That(face.Surface.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(-radius, -radius, radius, radius));
            await Assert.That(plane is not null).IsEqualTo(bottomRadius == topRadius);
            if (plane is not null)
            {
                await Assert.That(plane.Origin.OffsetFrom(origin).Length).IsLessThan(1e-12);
                await Assert.That(plane.AxisU.Subtract(bottom ? frame.YAxis : frame.XAxis).Length).IsLessThan(1e-14);
                await Assert.That(plane.AxisV.Subtract(bottom ? frame.XAxis : frame.YAxis).Length).IsLessThan(1e-14);
                await Assert.That(plane.Normal.Dot(frame.ZAxis)).IsEqualTo(bottom ? -1d : 1d).Within(1e-12);
            }
            await Assert.That((use.ParameterCurve.DomainStart, use.ParameterCurve.DomainEnd))
                .IsEqualTo((edge.Interval.Min, edge.Interval.Max));
            await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(edge.Curve.Evaluate(parameter)).Length).IsLessThan(1e-10);
            await Assert.That(copy.GetFaceArea(new(index))).IsEqualTo(Math.PI * radius * radius).Within(1e-9);
        }
    }

    /// <summary>Joins both pins in either order and removes exactly their common lens from the measured material.</summary>
    [Test]
    [Arguments(1.01e-5, -1)]
    [Arguments(1.01e-5, 1)]
    [Arguments(1.2e-5, -1)]
    [Arguments(1.2e-5, 1)]
    [Arguments(1.5e-5, -1)]
    [Arguments(1.5e-5, 1)]
    [Arguments(1.8e-5, -1)]
    [Arguments(1.8e-5, 1)]
    [Arguments(1.99e-5, -1)]
    [Arguments(1.99e-5, 1)]
    public async Task Should_join_both_pins_under_the_half_torus(double overlap, int side)
    {
        var torus = RoundTrip(HalfTorus());
        var pinY = side * (PinRadius - overlap / 2);
        var first = Union(torus, Pin(36.4, pinY));
        await CheckSolid(first);

        var torusVolume = Math.PI * Math.PI * MajorRadius * TubeRadius * TubeRadius;
        var pinVolume = Math.PI * PinRadius * PinRadius * PinHeight;
        await Assert.That(first.GetVolume(relativeTolerance: 1e-10)).IsEqualTo(torusVolume + pinVolume).Within(1e-6);

        var bottom = Enumerable.Range(0, first.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
        {
            var face = first.GetFace(id);
            return (face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0)) is { } plane &&
                Math.Abs(plane.Origin.Z) <= 1e-12;
        });
        await Assert.That(first.GetFace(bottom).Loops.Length).IsEqualTo(3);
        var area = Math.PI * (4 * MajorRadius * TubeRadius - PinRadius * PinRadius);
        await Assert.That(first.GetFaceArea(bottom, relativeTolerance: 1e-10)).IsEqualTo(area).Within(1e-6);

        var both = Union(RoundTrip(first), Pin(36.4, -pinY));
        await CheckSolid(both);
        var half = PinRadius - overlap / 2;
        var chord = Math.Sqrt((PinRadius - half) * (PinRadius + half));
        var lens = 2 * (PinRadius * PinRadius * Math.Atan2(chord, half) - half * chord);
        var expected = torusVolume + 2 * pinVolume - PinHeight * lens;
        // The smallest missing lens would change the result by about 8e-8 cubic millimeters.
        await Assert.That(both.GetVolume(relativeTolerance: 1e-10)).IsEqualTo(expected).Within(5e-8);
    }

    /// <summary>Uses the opposing cap loops to distinguish a contained disk from a disk in the annular opening.</summary>
    [Test]
    [Arguments(36.4, true)]
    [Arguments(1.0, false)]
    public async Task Should_limit_coplanar_pin_contact_to_the_trimmed_annulus(double centerX, bool expected)
    {
        var torus = RoundTrip(HalfTorus());
        var pin = RoundTrip(Pin(centerX, PinRadius - NativeOverlap / 2));
        var intersections = ProtoTopologyManager.IntersectBodyFaces(torus, pin, Tolerance, applyBooleanStripRules: true);
        var graph = intersections.Topology;
        var relations = intersections.CoincidentFaces.Where(id =>
            graph.GetCoincidentFace(id, first: true).Face == new BrepFaceId(1) &&
            graph.GetCoincidentFace(id, first: false).Face == new BrepFaceId(2)).ToArray();
        var sections = relations.SelectMany(id => graph.GetCoincidentEdges(id).ToArray()).Distinct().ToArray();

        await Assert.That(relations.Length > 0).IsEqualTo(expected);
        await Assert.That(sections.Length > 0).IsEqualTo(expected);
        if (expected)
        {
            var length = 0d;
            foreach (var id in sections)
            {
                var edge = graph.GetEdge(id);
                length += edge.Curve.ApproximateLength(64, edge.Interval);
            }
            await Assert.That(length).IsEqualTo(Math.Tau * PinRadius).Within(.003);
        }
    }

    /// <summary>Refuses a conic cap whose stored corner directions lose rank at large world coordinates.</summary>
    [Test]
    public async Task Should_refuse_a_conic_cap_when_rounded_corners_lose_rank()
    {
        var diagonal = 1 / Math.Sqrt(2);
        if (!Frame3d.TryCreateOrthonormal(new(0, Math.ScaleB(1, 60), 0),
                new(diagonal, diagonal, 0), new(diagonal, -diagonal, Math.ScaleB(1, -46)), out var frame))
            throw new InvalidOperationException("The input frame must be orthonormal.");

        Action create = () => BrepPrimitives.CreateCylinder(frame, 1, 2);
        var failure = await Assert.That(create).Throws<ArithmeticException>();
        await Assert.That(failure?.Message).IsEqualTo("The planar primitive collapses at the available coordinate precision.");
    }

    /// <summary>Rejects a genuinely warped cap even with the original cylindrical wall and circular rim.</summary>
    [Test]
    public async Task Should_refuse_the_plane_of_a_warped_cylinder_cap()
    {
        var pin = Pin(36.4, PinRadius);
        var cap = new BrepFaceId(2);
        var faces = pin.Faces.ToArray();
        var legacy = faces[cap.Index];
        var original = legacy.Surface;
        var points = original.ControlPoints.ToArray();
        points[3] = points[3].Along(new(0, 0, 1), 1e-6);
        var twisted = new BSplineSurface(1, 1, points, original.KnotsU, original.KnotsV);
        faces[cap.Index] = new(twisted, legacy.Loops.ToArray(), legacy.FirstSideIsReversed);
        var body = new Brep(pin.Vertices.ToArray(), pin.Edges.ToArray(), pin.Loops.ToArray(), faces,
            pin.Shells.ToArray(), pin.Regions.ToArray(), pin.Tolerance);

        await Assert.That(pin.TryReadBooleanCylinderCapPlane(cap, Tolerance)).IsNotNull();
        await Assert.That(body.TryReadBooleanCylinderCapPlane(cap, Tolerance)).IsNull();
        await Assert.That(body.GetFace(cap).Surface.Evaluate(0, 0).Z).IsEqualTo(2.5e-7).Within(1e-15);
    }

    private static Brep Union(Brep first, Brep second)
    {
        var result = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(first),
            BrepConverter.ToRecordWithRadialUses(second), BrepBooleanOperation.Union);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(result, validateTopology: true);
    }

    private static async Task CheckSolid(Brep body)
    {
        var check = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(check.IsValid).IsTrue().Because(string.Join(", ", check.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
    }

    private static Frame3d PinFrame(Point3d origin, double phase)
    {
        var (sin, cos) = Math.SinCos(phase);
        return Frame3d.TryCreateOrthonormal(origin, new(cos, sin, 0), new(-sin, cos, 0), out var frame)
            ? frame : throw new InvalidOperationException("The pin frame is invalid.");
    }

    private static Brep Pin(double x, double y) =>
        BrepPrimitives.CreateCylinder(PinFrame(new(x, y, -PinHeight), .6131), PinRadius, PinHeight);

    private static Brep HalfTorus()
    {
        if (!Frame3d.TryCreateOrthonormal(new(MajorRadius, 0, 0), new(1, 0, 0), new(0, 0, 1), out var meridian))
            throw new InvalidOperationException("The torus meridian frame is invalid.");
        var arc = new CircularArc3d(new(meridian, TubeRadius), 0, Math.PI).ToBSplineCurve();
        var radial = new LineSegment3d(arc.Evaluate(arc.DomainEnd), arc.Evaluate(arc.DomainStart)).ToBSplineCurve();
        return BrepPrimitives.CreateRotationalSweep([arc, radial], default, new(0, 0, 1), 360);
    }

    private static Brep RoundTrip(Brep body) => BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true);
}
