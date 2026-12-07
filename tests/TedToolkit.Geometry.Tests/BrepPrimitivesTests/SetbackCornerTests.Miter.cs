using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_trace_the_curved_setback_remote_miter_and_wall_from_raw_guides(bool moved)
    {
        var (record, observations) = await SolidCoreReference.ReadRecord("setback_curved_boundary",
            "TEDTOOLKIT_SETBACK_CURVED_BOUNDARY_REFERENCE", "d-prism-prepared");
        var tolerance = observations["d-prism-tolerance"][0];
        var (raw, corner) = CreateRawCurvedFixture("d-prism");
        var (vertex, selected) = ReadRawCurvedSelection(raw, corner, "d-prism");
        var movement = moved ? Transform3d.Identity.Rotate(new(2, -1, 1), .61).Translate(new(-23, 35, 8)) : Transform3d.Identity;
        var body = raw.Transform(movement);
        await Assert.That(ExactRoundBuilder.TryPrepareSetback(body, vertex, selected, tolerance,
            out var prepared, useSetbackRule: true)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryReadMixedSetbackMiter(body, vertex, selected, 0, 2, prepared!, tolerance,
            out var miter)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryReadMixedSetbackMiter(body, vertex, selected, 1, 2, prepared!, tolerance,
            out var unrelated)).IsFalse();
        await Assert.That(unrelated).IsNull();
        await Assert.That(miter!.BetweenRounds.Curve.Evaluate(1)).IsEqualTo(miter.AlongWall.Curve.Evaluate(0));

        var curvedFaces = body.GetRadialEdgeUses(selected[2].Edge).ToArray().Select(use => use.Face).ToHashSet();
        var wall = body.GetRadialEdgeUses(selected[0].Edge).ToArray().Single(use => !curvedFaces.Contains(use.Face)).Face;
        var nativeKinds = record.GetProperty("faces").EnumerateArray()
            .Select(face => face.GetProperty("surface").GetProperty("kind").GetString()).ToArray();
        var native = BrepConverter.ToKernel(SolidCoreBrepReference.Read(record), validateTopology: true).Transform(movement);
        var original = prepared!.Rounds[2].Surface;
        await Assert.That(miter.CircularChart.DomainU.End).IsGreaterThan(original.DomainU.End);
        await Assert.That(miter.BetweenRounds.SecondTrim.Evaluate(1).X).IsGreaterThan(original.DomainU.End);
        foreach (var t in new[] { 0, .25, .5, .75, 1 })
            await Assert.That(miter.CircularChart.Evaluate(t, .5).OffsetFrom(original.Evaluate(t, .5)).Length).IsLessThan(2e-10);
        await Check(miter.BetweenRounds, prepared.Rounds[0].Surface, miter.CircularChart, "cone");
        await Check(miter.AlongWall, body.GetFace(wall).Surface, miter.CircularChart, "plane");

        async Task Check(SetbackTrimTrace trace, ISurface3d first, ISurface3d second, string neighbor)
        {
            var id = Enumerable.Range(0, native.Edges.Length).Select(i => new BrepEdgeId(i)).Single(edge =>
                native.GetEdge(edge).Curve is BSplineCurve &&
                native.GetRadialEdgeUses(edge).ToArray().Select(use => nativeKinds[use.Face.Index]).ToHashSet()
                    .SetEquals(["blend", neighbor]));
            var edge = native.GetEdge(id);
            var start = edge.Curve.Evaluate(edge.Interval.Min);
            var end = edge.Curve.Evaluate(edge.Interval.Max);
            if (trace.Curve.Evaluate(0).OffsetFrom(start).Length > trace.Curve.Evaluate(0).OffsetFrom(end).Length)
                (start, end) = (end, start);
            await Assert.That(trace.Curve.Evaluate(0).OffsetFrom(start).Length).IsLessThan(tolerance);
            await Assert.That(trace.Curve.Evaluate(1).OffsetFrom(end).Length).IsLessThan(tolerance);
            for (var i = 0; i <= 64; i++)
            {
                var t = i / 64d;
                var point = trace.Curve.Evaluate(t);
                var a = trace.FirstTrim.Evaluate(t);
                var b = trace.SecondTrim.Evaluate(t);
                await Assert.That(first.Evaluate(a.X, a.Y).OffsetFrom(point).Length).IsLessThan(tolerance / 2);
                await Assert.That(second.Evaluate(b.X, b.Y).OffsetFrom(point).Length).IsLessThan(tolerance / 2);
                if (i % 8 == 0)
                    await Assert.That(native.ClosestPointOnEdge(id, point, tolerance / 8)?.Distance ?? double.PositiveInfinity)
                        .IsLessThan(tolerance).Because($"native {neighbor} seam at {t:R}");
            }
        }
    }
}
