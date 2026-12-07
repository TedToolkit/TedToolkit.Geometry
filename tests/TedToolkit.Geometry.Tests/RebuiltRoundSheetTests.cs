using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class RebuiltRoundSheetTests
{
    private const double Tolerance = 2e-6;

    [Test]
    [Arguments("straight-skin", false, false)]
    [Arguments("bowed-skin", false, false)]
    [Arguments("tip-start", true, false)]
    [Arguments("tip-end", false, true)]
    public async Task Should_match_native_circular_sections_and_keep_exact_rails(string name, bool startTip, bool endTip)
    {
        var rails = MakeRails(name);
        var created = ExactRoundBuilder.TryCreateRebuiltRoundSheet(rails, Tolerance, out var sheet);
        await Assert.That(created).IsTrue();
        var form = await CheckTopology(sheet!, startTip, endTip);

        var native = await SolidCoreReference.ReadObservations("rebuilt_round_sheets", "TEDTOOLKIT_REBUILT_ROUND_SHEETS_REFERENCE");
        var expected = native[name];
        await Assert.That(expected.Length).IsEqualTo(125);
        for (var i = 0; i < expected.Length; i += 5)
        {
            var point = new Point3d(expected[i + 2], expected[i + 3], expected[i + 4]);
            // The supplied cross sections are in planes of constant X. Compare geometry in each plane.
            var u = Math.Clamp(.5 * point.X, 0, 1);
            if ((startTip && u <= 1e-12) || (endTip && u >= 1 - 1e-12))
            {
                await Assert.That(form.Evaluate(u, .5).OffsetFrom(point).Length).IsLessThan(Tolerance);
                continue;
            }
            var section = form.CreateIsoCurveAtU(u);
            var drop = section.DropPoint(point).Solution;
            await Assert.That(drop.HasValue).IsTrue();
            await Assert.That(drop!.Value.Distance).IsLessThan(Tolerance);
        }

        for (var i = 0; i <= 24; i++)
        {
            var t = i / 24d;
            await Assert.That(form.Evaluate(t, 0).OffsetFrom(rails.FirstRail.Evaluate(t)).Length).IsLessThan(1e-12);
            await Assert.That(form.Evaluate(t, 1).OffsetFrom(rails.SecondRail.Evaluate(t)).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_join_nearby_tips_at_their_midpoints_in_both_directions()
    {
        var original = MakeRails("double-tip");
        var moved = original.SecondRail.ControlPoints.ToArray();
        moved[0] = new(0, 0, 4e-8);
        moved[^1] = new(2, 0, 6e-8);
        var rails = original with { SecondRail = new(2, moved, original.SecondRail.Knots) };
        var created = ExactRoundBuilder.TryCreateRebuiltRoundSheet(rails, Tolerance, out var sheet);
        await Assert.That(created).IsTrue();
        var form = await CheckTopology(sheet!, startTip: true, endTip: true);
        await Assert.That(form.Evaluate(0, .4).OffsetFrom(new(0, 0, 2e-8)).Length).IsLessThan(1e-12);
        await Assert.That(form.Evaluate(1, .8).OffsetFrom(new(2, 0, 3e-8)).Length).IsLessThan(1e-12);
        await Assert.That(rails.SecondRail.Evaluate(1).Z).IsEqualTo(6e-8);
    }

    [Test]
    public async Task Should_share_one_meridian_when_the_rebuilt_rails_make_a_full_turn()
    {
        if (!Frame3d.TryCreate(new(0, 0, .4), new(1, 0, 0), new(0, 1, 0), out var upper) ||
            !Frame3d.TryCreate(default, new(1, 0, 0), new(0, 1, 0), out var lower))
            throw new InvalidOperationException("The test round needs two parallel frames.");
        var rails = MakeRailSet(new Circle3d(upper, 2.6).ToBSplineCurve(), new Circle3d(upper, 3).ToBSplineCurve(),
            new Circle3d(lower, 2.6).ToBSplineCurve());
        var created = ExactRoundBuilder.TryCreateRebuiltRoundSheet(rails, 1e-5, out var sheet, closeSeam: true);
        await Assert.That(created).IsTrue();
        var form = await CheckTopology(sheet!, startTip: false, endTip: false, closed: true);
        for (var i = 0; i <= 12; i++)
        {
            var v = i / 12d;
            await Assert.That(form.Evaluate(0, v).OffsetFrom(form.Evaluate(1, v)).Length).IsLessThan(1e-12);
        }
        await Assert.That(ExactRoundBuilder.TryCreateRebuiltRoundSheet(MakeRails("straight-skin"), Tolerance,
            out _, closeSeam: true)).IsFalse();
    }

    private static async Task<BSplineSurface> CheckTopology(Brep sheet, bool startTip, bool endTip, bool closed = false)
    {
        var record = BrepConverter.ToRecordWithRadialUses(sheet);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.Faces.Length).IsEqualTo(1);
        var face = restored.GetFace(new(0));
        var form = face.NurbsForm;
        var loop = restored.GetLoop(face.Loops[0]);
        await Assert.That(loop.TrimCount).IsEqualTo(4);
        await Assert.That(restored.Edges.Length).IsEqualTo(4 - (startTip ? 1 : 0) - (endTip ? 1 : 0) - (closed ? 1 : 0));
        await Assert.That(loop.GetTrim(3).SingularVertex.HasValue).IsEqualTo(startTip);
        await Assert.That(loop.GetTrim(1).SingularVertex.HasValue).IsEqualTo(endTip);
        if (closed)
        {
            var seam = loop.GetTrim(1).Edge!.Value;
            await Assert.That(loop.GetTrim(3).Edge).IsEqualTo(seam);
            await Assert.That(restored.GetRadialEdgeUses(seam).Length).IsEqualTo(2);
        }

        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            var uvCurve = trim.ParameterCurve;
            foreach (var f in new[] { 0d, .3, .7, 1d })
            {
                var uv = uvCurve.Evaluate(double.Lerp(uvCurve.DomainStart, uvCurve.DomainEnd, f));
                var lifted = form.Evaluate(uv.X, uv.Y);
                if (trim.Edge is { } edgeId)
                {
                    var edge = restored.GetEdge(edgeId);
                    await Assert.That(edge.Curve.Evaluate(edge.Interval.Evaluate(f)).OffsetFrom(lifted).Length).IsLessThan(1e-10);
                }
                else
                    await Assert.That(restored.GetVertex(trim.SingularVertex!.Value).Point.OffsetFrom(lifted).Length).IsLessThan(1e-12);
            }
        }
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.03));
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
        return form;
    }

    private static RebuiltRoundRails MakeRails(string name)
    {
        Point3d[] center = [default, new(1, 0, 0), new(2, name == "bowed-skin" ? 1 : 0, 0)];
        var radius = name switch
        {
            "tip-start" => new[] { 0, .2, .4 },
            "tip-end" => [.4, .2, 0],
            "double-tip" => [0, .4, 0],
            _ => [.4, .4, .4],
        };
        return MakeRailSet(Build(default), Build(new(0, 1, 0)), Build(new(0, 0, 1)));

        BSplineCurve Build(Vector3d direction) => new(2, center.Select((p, i) => p.Along(direction, radius[i])).ToArray(), [0, 0, 0, 1, 1, 1]);
    }

    private static RebuiltRoundRails MakeRailSet(BSplineCurve center, BSplineCurve first, BSplineCurve second)
    {
        // The surface generator consumes the spatial rails. Retain UV curves on the same interval for exchange.
        var parameters = new BSplineCurve2d(1, [default, new(1, 0)], [center.DomainStart, center.DomainStart, center.DomainEnd, center.DomainEnd]);
        return new(center, first, second, parameters, parameters);
    }
}
