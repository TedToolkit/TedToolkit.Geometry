using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SectionCutGeometryTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    public async Task Should_measure_projected_box_reach_and_ordered_cut_depths_like_native()
    {
        var native = await ReadNative();
        await Assert.That(Frame3d.TryCreate(new(7, 3, 1), new(.6, .8, 0), Z, out var tilted)).IsTrue();
        var half = new Vector3d(1, 2, 3);
        var center = new Point3d(9, -2, 4);
        var depths = SectionCutGeometry.GetBoxDepths(tilted, center, half);
        await SplineSpaceTests.Match([
            SectionCutGeometry.GetBoxReach(half, new(.6, -.8, 0)),
            SectionCutGeometry.GetLowestBoxHeight(tilted, center, half), depths.Min, depths.Max,
        ], native["box"], "projected box");
        await Assert.That(Frame3d.TryCreate(new(1, 2, 1e-8), X, new(0, -1, 0), out var opposite)).IsTrue();
        await Assert.That(SectionCutGeometry.TryGetEdgeDepths(default, new(new(0, 3, 0), new(5, 1, 0)), 1e-7,
            out var measured)).IsTrue();
        await SplineSpaceTests.Match([
            Flag(SectionCutGeometry.FacesOutOf(default, opposite, 1e-7)),
            Flag(SectionCutGeometry.FacesOutOf(default, opposite, 1e-9)),
            Flag(SectionCutGeometry.FacesOutOf(default, default, 1e-7)),
            Flag(SectionCutGeometry.IsPastJogMidpoint(default, new(6, 0, 0), new(3, 4, 5))),
            Flag(SectionCutGeometry.IsPastJogMidpoint(default, new(6, 0, 0), new(3.1, 4, 5))),
            Flag(!SectionCutGeometry.TryGetEdgeDepths(default, new(default, new(1, 0, 0)), 1e-7, out _)),
            measured.Start, measured.End,
        ], native["planes"], "cutting planes and depth order");
        var shift = Frame3d.Identity.Translate(new(7, 3, 1));
        await SplineSpaceTests.Match(Depths(SectionCutGeometry.RebaseDepths(default, shift, [new(5, 6), new(10, 12)])),
            native["shifted-depths"], "depth origin shift");
    }

    [Test]
    public async Task Should_measure_native_jog_contacts_from_portable_outer_and_inner_loops()
    {
        var native = await ReadNative();
        await Assert.That(Frame3d.TryCreate(new(0, 10, 0), X, Y, out var face)).IsTrue();
        var sides = SectionCutGeometry.GetJogMaterialSpans(face,
            [(new(2, 5), new(2, 1)), (new(2, 1), new(3, 1)), (new(2 + 1e-9, 6), new(2, 8))], new(2, 0, 0), default, 1e-6);
        await SplineSpaceTests.Match(Depths(sides), native["jog-sides"], "face sides");
        var primary = new FrameRecord(default, new(1, 0, 0), new(0, 1, 0));
        var material = new PlanarProfileRegionRecord(
            new([new ProfileLineRecord(new(2, 5), new(2, 1)), new ProfileArcRecord(new(2, 3), 2, 0, 1)]),
            [new([new ProfileLineRecord(new(2 + 1e-9, 6), new(2, 8))])]);
        var portable = SectionCutOperations.GetJogMaterialSpans(primary with { Origin = new(0, 10, 0) }, [material],
            new(2, 0, 0), primary, 1e-6);
        await SplineSpaceTests.Match(Depths(portable), native["portable-jog"], "portable material boundaries");
    }

    [Test]
    [Arguments("hatch-wide")]
    [Arguments("hatch-wrap")]
    [Arguments("hatch-equal")]
    [Arguments("hatch-missing")]
    public async Task Should_match_native_periodic_hatch_phase(string name)
    {
        var native = await ReadNative();
        (Vector2d Normal, Point2d[] Vertices) data = name switch
        {
            "hatch-wide" => (new(0, 1), [new(3, 1), new(-4, 12), new(0, 9)]),
            "hatch-wrap" => (new(1, 0), [new(1, 7), new(2, 7)]),
            "hatch-equal" => (new(1, 0), [default, new(-5, 0)]),
            _ => (new(0, 1), [new(double.NaN, 0)]),
        };
        var anchor = SectionCutGeometry.GetHatchAnchor(data.Normal, data.Vertices, 10);
        await SplineSpaceTests.Match([anchor.X, anchor.Y], native[name], name);
    }

    [Test]
    public async Task Should_match_native_coverage_unions_and_jog_clipping()
    {
        var native = await ReadNative();
        var union = SectionCutGeometry.UniteDepths([new(3, 4), new(1.05, 2), new(0, 1)], .1);
        await SplineSpaceTests.Match(Depths(union), native["united"], "united depths");
        await SplineSpaceTests.Match(Depths(SectionCutGeometry.SharedDepths(union, [new(1, 3.5)])), native["shared"], "shared depths");
        await SplineSpaceTests.Match(Depths(SectionCutGeometry.UncoveredDepths(new(0, 10), [new(2, 3), new(3.05, 5)], .1)),
            native["uncovered"], "uncovered depths");
        ParameterInterval[] contacts = [new(5, 6), new(2.05, 3), new(1, 2)];
        await SplineSpaceTests.Match(Depths(SectionCutGeometry.GetLegMaterial(new(4, 0), .1, contacts)),
            native["material"], "trimmed leg material");
        await Assert.That(SectionCutGeometry.GetLegMaterial(new(4, 0), .1).AsSpan().SequenceEqual([new(0, 4)])).IsTrue();
        var coverage = SectionCutGeometry.GetTwoSidedMaterial([(false, new(0, 4)), (true, new(1, 2)), (true, new(2.05, 6))], .1);
        var singleSide = SectionCutGeometry.GetTwoSidedMaterial([(true, new(0, 4))], .1);
        await SplineSpaceTests.Match([.. Depths(coverage), Flag(singleSide.Length == 0)], native["both"], "two-sided coverage");
        var whole = SectionCutGeometry.ClipJogEdge(new(6, 5), coverage, .1);
        var omitted = SectionCutGeometry.ClipJogEdge(new(3.95, 1.05), coverage, .1);
        var clipped = SectionCutGeometry.ClipJogEdge(new(0, 6), coverage, .1);
        await SplineSpaceTests.Match([(int)whole.Kind, (int)omitted.Kind, (int)clipped.Kind, .. Depths(clipped.KeptDepths.ToArray())],
            native["clipped"], "whole, omitted, and clipped edges");
    }

    [Test]
    public async Task Should_match_native_cut_path_shifts_short_steps_and_accumulated_steps()
    {
        var native = await ReadNative();
        Point2d[] path = [default, new(5, 0), new(5, .001), new(7, .001), new(7, 4), new(9, 4)];
        var closed = SectionCutGeometry.CloseShortSteps(path, .001);
        await SplineSpaceTests.Match(closed.SelectMany(point => new[] { point.X, point.Y }).ToArray(), native["closed-jog"], "closed jog");
        await SplineSpaceTests.Match([SectionCutGeometry.GetShortestClosingStep(path, .001)!.Value,
            Flag(SectionCutGeometry.GetShortestClosingStep(path, .0005) is null)], native["step-size"], "measured short step");
        await Assert.That(closed[^1]).IsEqualTo(path[^1]);
        await Assert.That(closed[^2]).IsEqualTo(path[^2]);
        await Assert.That(SectionCutGeometry.CloseShortSteps(path, .0005).AsSpan().SequenceEqual(path)).IsTrue();
        Point2d[] stairs = [default, new(5, 0), new(5, .75), new(9, .75), new(9, 1.5), new(12, 1.5)];
        await SplineSpaceTests.Match([SectionCutGeometry.GetAccumulatedStep(stairs, 1)!.Value], native["accumulated"], "accumulated steps");
    }

    private static double[] Depths(ParameterInterval[] spans) => spans.SelectMany(span => new[] { span.Min, span.Max }).ToArray();

    private static double Flag(bool value) => value ? 1 : 0;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("section_reach", "TEDTOOLKIT_SECTION_REACH_REFERENCE");
}
