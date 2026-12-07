namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class OffsetRuledSurfaceTests
{
    /// <summary>Compares placed rails, both joints of a two-link loop, a rational corner, and a conical apex.</summary>
    [Test]
    [Arguments("segment")]
    [Arguments("corner-low")]
    [Arguments("corner-high")]
    [Arguments("rational-corner")]
    [Arguments("arc-apex")]
    public async Task Should_match_the_native_ruled_wall(string key)
    {
        Frame3d.TryCreate(new(0, 0, 4), new(1, 0, 0), new(0, 1, 0), out var placement);
        var source = Line(default, new(8, 0, 0));
        var following = Line(new(8, 0, 0), default);
        var kind = CurveOffsetPieceKind.Chamfer;
        BSplineCurve rail;
        switch (key)
        {
            case "segment":
                Frame3d.TryCreate(new(2, 3, 4), new(0, 1, 0), new(-1, 0, 0), out placement);
                rail = Line(new(0, 2, 0), new(8, 2, 0)).ElevateDegree(3);
                kind = CurveOffsetPieceKind.Segment;
                break;
            case "corner-low":
                rail = Line(new(-.5, 0, 0), new(0, .5, 0));
                break;
            case "corner-high":
                rail = Line(new(8, .5, 0), new(8.5, 0, 0));
                break;
            default:
                source = QuarterArc(new(2, 0, 0), new(2, 2, 0), new(0, 2, 0));
                following = Line(new(0, 2, 0), new(-3, 2, 0));
                if (key == "arc-apex")
                {
                    rail = QuarterArc(new(0, 1, 0), new(1, 1, 0), new(1, 0, 0));
                    kind = CurveOffsetPieceKind.Segment;
                }
                else
                {
                    rail = QuarterArc(new(1, 2, 0), new(1, 3, 0), new(0, 3, 0));
                    kind = CurveOffsetPieceKind.Fillet;
                }
                break;
        }

        var wall = BrepPrimitives.CreateOffsetRuledSurface(rail, Provenance(kind), [source, following], 1,
            placement, tolerance: 1e-5);
        var row = (await Reference())[key];
        await Assert.That(wall.DegreeU).IsEqualTo((int)row[0]);
        await Assert.That(wall.DegreeV).IsEqualTo((int)row[1]);
        var bounds = wall.ActiveSurfaceBounds;
        var index = 2;
        foreach (var u in new[] { 0d, .25, .73, 1 })
            foreach (var v in new[] { 0d, .17, .6, 1 })
            {
                var point = wall.Evaluate(bounds.U.Evaluate(u), bounds.V.Evaluate(v));
                var native = new Point3d(row[index], row[index + 1], row[index + 2]);
                await Assert.That(point.OffsetFrom(native).Length).IsLessThan(1e-9);
                index += 3;
            }
    }

    /// <summary>Checks sliver rejection, invalid indices, and missing corner source information.</summary>
    [Test]
    public async Task Should_refuse_incomplete_or_degenerate_rails()
    {
        var tiny = Line(default, new(1e-6, 0, 0));
        var regular = Line(default, new(1, 0, 0));
        var refusal = (await Reference())["refusals"];
        await Assert.That(refusal.All(value => value == 1)).IsTrue();
        await Assert.That(() => BrepPrimitives.CreateOffsetRuledSurface(tiny, Provenance(CurveOffsetPieceKind.Segment),
            [tiny, tiny], 1, tolerance: 1e-5)).Throws<ArgumentException>();
        await Assert.That(() => BrepPrimitives.CreateOffsetRuledSurface(regular, Provenance(CurveOffsetPieceKind.Segment, 9),
            [regular], 1)).Throws<ArgumentException>();
        var noFollowing = Provenance(CurveOffsetPieceKind.Fillet) with { Following = null };
        await Assert.That(() => BrepPrimitives.CreateOffsetRuledSurface(regular, noFollowing, [regular], 1)).Throws<ArgumentException>();
    }

    private static CurveOffsetProvenance Provenance(CurveOffsetPieceKind kind, int index = 0) =>
        new(0, CurveOffsetSide.Left, kind, new(index, new(0, 1), false),
            kind == CurveOffsetPieceKind.Segment ? null : new(1, new(0, 1), false));

    private static BSplineCurve Line(Point3d a, Point3d b) => new(1, [a, b], [0, 0, 1, 1]);

    private static BSplineCurve QuarterArc(Point3d start, Point3d corner, Point3d end) =>
        new(2, [start, corner, end], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() => SolidCoreReference.ReadObservations(
        "offset_ruled_and_blend_definitions", "TEDTOOLKIT_OFFSET_RULED_AND_BLEND_DEFINITIONS_REFERENCE");
}
