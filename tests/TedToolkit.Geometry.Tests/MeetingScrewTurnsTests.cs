using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class MeetingScrewTurnsTests
{
    [Test]
    [Arguments(2.0, 1.0)]
    [Arguments(2.25, -1.0)]
    public async Task Should_sew_the_union_of_overlapping_turns_and_exchange_its_partial_caps(double turns, double pitch)
    {
        var portable = BrepOperations.SweepScrew(Rectangle(1.6), default, new(0, 0, 1), pitch, turns, tolerance: .00005);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Regions.Length).IsEqualTo(2);
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(Math.PI * 9 * (1.6 + (turns - 1) * Math.Abs(pitch))).Within(.003);
        await Assert.That(body.Faces.ToArray().Count(face => face.Surface.IsPlanar())).IsEqualTo(2);
        await Assert.That(body.Faces.ToArray().Count(face => face.ScrewSweepDefinition is not null)).IsGreaterThan(0);
    }

    [Test]
    public async Task Should_integrate_the_native_trapezoid_turn_union_with_crossing_flanks()
    {
        const double pitch = 1.6;
        var profile = Polygon([(-1.3, 8), (-.7, 8), (-.15, 6), (-1.85, 6)]);
        var record = BrepOperations.SweepScrew(profile, default, new(0, 0, 1), pitch, 2, tolerance: .0001);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var crossing = (5 - pitch) / .55;
        var independent = Math.Tau * (2 * (Primitive(8, 5) - Primitive(6, 5)) -
            (Primitive(crossing, 5 - pitch) - Primitive(6, 5 - pitch)));

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(independent).Within(.006);

        static double Primitive(double radius, double intercept) =>
            intercept * radius * radius / 2 - .55 * radius * radius * radius / 3;
    }

    [Test]
    public async Task Should_sew_two_overlapping_round_turns_with_rational_section_arcs()
    {
        const double axisRadius = 5;
        const double radius = .7;
        const double pitch = 1;
        var center = Frame3d.FromPlane(new(0, 1, 0), 0).Translate(new(axisRadius, 0, 0));
        var section = CurveConverter.ToRecord(new Circle3d(center, radius));
        var record = BrepOperations.SweepScrew([section], default, new(0, 0, 1), pitch, 2, tolerance: .0001);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var lens = 2 * radius * radius * Math.Acos(pitch / (2 * radius)) -
            .5 * pitch * Math.Sqrt(4 * radius * radius - pitch * pitch);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(Math.Tau * axisRadius * (2 * Math.PI * radius * radius - lens)).Within(.006);
    }

    [Test]
    public async Task Should_refuse_a_radial_law_when_the_original_profile_turns_interfere()
    {
        await Assert.That(() => BrepOperations.SweepScrew(Rectangle(1.6), default, new(0, 0, 1), 1, 2,
            [(0, .1), (2, .2)], tolerance: .00005)).Throws<ArgumentException>();
    }

    private static CurveRecord[] Rectangle(double width) =>
    [
        new SegmentRecord(new(4, 0, 0), new(4, 0, width)),
        new SegmentRecord(new(4, 0, width), new(5, 0, width)),
        new SegmentRecord(new(5, 0, width), new(5, 0, 0)),
        new SegmentRecord(new(5, 0, 0), new(4, 0, 0)),
    ];

    private static CurveRecord[] Polygon((double Z, double Radius)[] points) =>
        [.. Enumerable.Range(0, points.Length).Select(i =>
        {
            var from = points[i];
            var to = points[(i + 1) % points.Length];
            return new SegmentRecord(new(from.Radius, 0, from.Z), new(to.Radius, 0, to.Z));
        })];
}
