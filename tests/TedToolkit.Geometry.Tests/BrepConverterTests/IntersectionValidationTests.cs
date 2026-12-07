using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class IntersectionValidationTests
{
    /// <summary>Ports the rejection of deep intersections through their leader and through a revolution profile.</summary>
    [Test]
    public async Task Should_reject_nested_intersection_shapes_at_the_outer_record()
    {
        var rust = await SolidCoreReference.ReadObservations("curve_geometry", "TEDTOOLKIT_CURVE_GEOMETRY_SOLIDCORE_REFERENCE");
        await Assert.That(rust["nested-rejection"]).IsEquivalentTo(new[] { 1d, 1d });
        var plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        var line = new SegmentRecord(default, new(1, 0, 0));
        ImmutableArray<double> identity = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
        CurveRecord throughLeader = line;
        CurveRecord throughProfile = line;
        for (var depth = 0; depth < 100_000; depth++)
        {
            throughLeader = new SurfaceIntersectionCurveRecord(plane, plane, throughLeader, 1e-6);
            throughProfile = new SurfaceIntersectionCurveRecord(
                new PlacedRevolutionSurfaceRecord(throughProfile, default, new(0, 0, 1), identity, true),
                plane, line, 1e-6);
        }

        Func<Brep> leader = () => BrepConverter.ToKernel(Wire(throughLeader));
        Func<Brep> profile = () => BrepConverter.ToKernel(Wire(throughProfile));
        await Assert.That(leader).Throws<ArgumentException>();
        await Assert.That(profile).Throws<ArgumentException>();
    }

    /// <summary>Preserves the admitted intersection tolerances through portable JSON.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(.01)]
    [Arguments(1_000d)]
    public async Task Should_accept_the_intersection_tolerance_after_json_readback(double tolerance)
    {
        var body = ReadTracedWire(tolerance);
        body.ValidateStructure();
        var trace = (SurfaceIntersectionCurveRecord)body.Edges[0].Curve;
        await Assert.That(trace.Tolerance).IsEqualTo(tolerance);
    }

    /// <summary>Rejects the next representable tolerance above the portable limit.</summary>
    [Test]
    public async Task Should_reject_an_intersection_tolerance_above_1000_after_json_readback()
    {
        var body = ReadTracedWire(Math.BitIncrement(1_000));
        await Assert.That(() => body.ValidateStructure()).Throws<ArgumentException>();
    }

    private static BrepRecord ReadTracedWire(double tolerance)
    {
        var xy = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        var xz = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 0, 1));
        var leader = new SegmentRecord(default, new(1, 0, 0));
        var wire = Wire(new SurfaceIntersectionCurveRecord(xy, xz, leader, tolerance));
        return JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(wire))!;
    }

    private static BrepRecord Wire(CurveRecord curve) =>
        new(BrepRecord.CurrentVersion, [], [new(curve, 0, 1, null, null, false, null)], [], [], [new([], [0])],
            [new(true, false, [new(0, false)])]);
}
