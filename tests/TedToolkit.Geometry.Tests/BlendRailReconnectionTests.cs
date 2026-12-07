using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class BlendRailReconnectionTests
{
    private const double MaximumGap = .001;
    private static readonly double[] Samples = [0, .001, .015, .5, .985, .999, 1];

    [Test]
    [Arguments("start-line", true, "line", .0004)]
    [Arguments("end-line", false, "line", .0004)]
    [Arguments("start-rational", true, "rational", .0004)]
    [Arguments("end-rational", false, "rational", .0004)]
    [Arguments("no-snap", true, "line", .02)]
    [Arguments("end-polyline", false, "polyline", .0004)]
    [Arguments("end-corner", false, "corner", .0004)]
    public async Task Should_reconnect_the_neighbor_section_after_snapping_to_a_rail_knot(string name, bool fromStart,
        string form, double distance)
    {
        var observations = await SolidCoreReference.ReadObservations("blend_rail_reconnect", "TEDTOOLKIT_BLEND_RAIL_RECONNECT_REFERENCE");
        var expected = observations[name];
        var fixture = MakeFixture(fromStart, form, distance);
        var source = fixture.Source;
        var rail = fixture.Rail;
        var blend = fixture.Blend;
        var section = fixture.Section;
        var old = source.GetEdge(rail);
        var trimmed = ReadTrimmedRail(fixture, fromStart);
        await Assert.That(trimmed.Curve.DomainStart).IsEqualTo(expected[0]).Within(1e-13);
        await Assert.That(trimmed.Curve.DomainEnd).IsEqualTo(expected[1]).Within(1e-13);
        await Assert.That(source.TryReconnectTrimmedBlendRail(rail, blend, trimmed, out var connected)).IsTrue();

        var edited = connected!;
        await Assert.That(edited.CheckTopology()).IsEmpty();
        await Assert.That(edited.IsManifoldSolid).IsTrue();
        await Assert.That(edited.GetEdge(section)).IsEqualTo(source.GetEdge(section));
        await Assert.That(edited.GetEdge(rail).Interval).IsEqualTo(new ParameterInterval(expected[0], expected[1]));
        var join = (fromStart ? old.StartVertex : old.EndVertex)!.Value;
        var vertex = edited.GetVertex(join);
        await Assert.That(vertex.Point.X).IsEqualTo(expected[2]);
        var sample = trimmed.Curve.Evaluate(fromStart ? trimmed.Curve.DomainStart : trimmed.Curve.DomainEnd);
        await Assert.That(sample.OffsetFrom(vertex.Point).Length).IsLessThanOrEqualTo(vertex.Tolerance);
        await Assert.That(vertex.Tolerance).IsLessThanOrEqualTo(MaximumGap);
        await Assert.That(source.GetEdge(rail)).IsEqualTo(old);

        var (record, _) = BrepConverter.ToRecordWithOrder(edited, splitTouchingSolids: false);
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var roundTrip = BrepConverter.ToKernel(portable, validateTopology: true);
        var before = ReadTrim(source, blend, section);
        var after = ReadTrim(roundTrip, blend, section);
        for (var i = 0; i < Samples.Length; i++)
        {
            var t = Samples[i];
            var offset = 3 + 4 * i;
            await AssertNear(before.ParameterCurve.Evaluate(t), new(expected[offset], expected[offset + 1], 0));
            await AssertNear(after.ParameterCurve.Evaluate(t), new(expected[offset + 2], expected[offset + 3], 0));
        }
        if (form != "line")
        {
            var originalForm = (BSplineCurve)before.ParameterCurve;
            var editedForm = BrepCurveGeometry.ReadExactAffineSpline(after.ParameterCurve, new(0, 1))!;
            await Assert.That(editedForm.Weights.SequenceEqual(originalForm.Weights)).IsTrue();
            await Assert.That(editedForm.Knots.SequenceEqual(originalForm.Knots)).IsTrue();
            var i = fromStart ? 3 : 1;
            await Assert.That(editedForm.ControlPoints[i].OffsetFrom(originalForm.ControlPoints[i]).Length).IsGreaterThan(0);
            if (form == "corner")
            {
                await Assert.That(editedForm.ControlPoints[2].X).IsLessThan(originalForm.ControlPoints[2].X);
                await Assert.That(editedForm.ControlPoints[3]).IsEqualTo(originalForm.ControlPoints[3]);
            }
            if (form == "polyline")
            {
                await Assert.That(editedForm.ControlPoints[3].X).IsLessThan(originalForm.ControlPoints[3].X);
                await Assert.That(editedForm.ControlPoints[4]).IsEqualTo(originalForm.ControlPoints[4]);
            }
        }
        foreach (var use in roundTrip.GetRadialEdgeUses(rail).ToArray())
        {
            var surface = roundTrip.GetFace(use.Face).Surface;
            var current = roundTrip.GetEdge(rail);
            var actual = ReadTrim(roundTrip, use.Face, rail).ParameterCurve;
            var point = actual.Evaluate(fromStart ? actual.DomainStart : actual.DomainEnd);
            var t = fromStart ? current.Interval.Min : current.Interval.Max;
            await AssertNear(surface.Evaluate(point.X, point.Y), current.Curve.Evaluate(t));
            await VerifyLoopAt(roundTrip, use, rail, fromStart);
        }
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(portable, new BrepTessellationOptions(.01)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
    }

    [Test]
    public async Task Should_refuse_a_gap_or_a_wrong_support_trim_without_editing_the_body()
    {
        var fixture = MakeFixture(fromStart: true, form: "line", distance: .0004);
        var (source, rail, blend, _, _) = fixture;
        var trimmed = ReadTrimmedRail(fixture, fromStart: true);
        await Assert.That(source.TryReconnectTrimmedBlendRail(rail, blend, trimmed, out var tooFar, maximumGap: .0002)).IsFalse();
        await Assert.That(tooFar).IsNull();

        var uv = trimmed.SupportParameters!;
        var a = uv.ControlPoints[0];
        var b = uv.ControlPoints[^1];
        var interval = new ParameterInterval(uv.DomainStart, uv.DomainEnd);
        BSplineCurve bowed = new(2, [a, a.Midpoint(b).Along(new(0, -1, 0), .05), b],
            [interval.Min, interval.Min, interval.Min, interval.Max, interval.Max, interval.Max]);
        await Assert.That(source.TryReconnectTrimmedBlendRail(rail, blend, trimmed with { SupportParameters = bowed }, out var failed))
            .IsFalse();
        await Assert.That(failed).IsNull();
        await Assert.That(source.CheckTopology()).IsEmpty();
    }

    private static TrimmedBlendRail ReadTrimmedRail(Fixture fixture, bool fromStart)
    {
        var curve = (BSplineCurve)fixture.Source.GetEdge(fixture.Rail).Curve;
        var support = (BSplineCurve)ReadTrim(fixture.Source, fixture.Support, fixture.Rail).ParameterCurve;
        var face = fixture.Source.GetFace(fixture.Blend).Surface;
        Point3d? start = fromStart ? new(0, 0, 1) : null;
        Point3d? end = fromStart ? null : new(2, 0, 1);
        if (!ExactRoundBuilder.TryTrimBlendRail(face, curve, support, start, end, MaximumGap, MaximumGap, out var trimmed))
            throw new InvalidOperationException("The prepared rail must trim to its section.");
        return trimmed;
    }

    private static Fixture MakeFixture(bool fromStart, string form, double distance)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 1, 1).WithTolerance(MaximumGap);
        var edges = box.Edges.ToArray();
        var loops = box.Loops.ToArray();
        var rail = Find(new(0, 0, 1), new(2, 0, 1));
        var x = fromStart ? 0 : 2;
        var section = fromStart ? Find(new(x, 1, 1), new(x, 0, 1)) : Find(new(x, 0, 1), new(x, 1, 1));
        var radial = box.GetRadialEdgeUses(rail).ToArray();
        var blend = radial.Single(use => box.GetRadialEdgeUses(section).ToArray().Any(side => side.Face == use.Face)).Face;
        var support = radial.Single(use => use.Face != blend).Face;
        var u = fromStart ? distance : 2 - distance;
        Replace(rail, new(1, [new(0, 0, 1), new(u, 0, 1), new(2, 0, 1)], [0, 0, u, 2, 2]));
        BSplineCurve? sectionCurve = form switch
        {
            "rational" => new(2, [new(x, 0, 1), new(x, .001, 1), new(x, .003, 1), new(x, .03, 1), new(x, 1, 1)],
                [0, 0, 0, .002, .02, 1, 1, 1], [1, .75, .9, .85, 1]),
            "polyline" => new(1, [new(x, 0, 1), new(x, .001, 1), new(x, .015, 1), new(x, .1, 1), new(x, 1, 1)],
                [0, 0, .02, .35, .5, 1, 1]),
            "corner" => new(2, [new(x, 0, 1), new(x, .001, 1), new(x, .012, 1), new(x, .033, 1), new(x, .1, 1), new(x, 1, 1)],
                [0, 0, 0, .2, .2, .5, 1, 1, 1]),
            _ => null,
        };
        if (sectionCurve is not null)
            Replace(section, fromStart ? sectionCurve.Reverse() : sectionCurve);
        return new(new(box.Vertices.ToArray(), edges, loops, box.Faces.ToArray(), box.Shells.ToArray(), box.Regions.ToArray(),
            tolerance: MaximumGap), rail, blend, support, section);

        void Replace(BrepEdgeId id, BSplineCurve curve)
        {
            var edge = edges[id.Index];
            edges[id.Index] = edge with { Curve = curve, Interval = new(curve.DomainStart, curve.DomainEnd) };
            foreach (var use in box.GetRadialEdgeUses(id))
            {
                var face = box.GetFace(use.Face);
                var plane = SurfaceParameterCurves.TryReadAffinePatch(face.NurbsForm, relativeTolerance: 0)!;
                var projector = new SurfaceProjector(plane);
                var uv = curve.ControlPoints.ToArray().Select(p =>
                {
                    if (!projector.TryProject(p, out var result))
                        throw new InvalidOperationException("Each prepared control lies on its affine support.");
                    return new Point3d(result.Parameters.X, result.Parameters.Y, 0);
                }).ToArray();
                var loopId = face.Loops[use.LoopIndex];
                var loop = loops[loopId.Index];
                var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                trims[use.TrimIndex] = trims[use.TrimIndex] with { ParameterCurve = new BSplineCurve(curve.Degree, uv, curve.Knots, curve.Weights) };
                loops[loopId.Index] = new(trims);
            }
        }

        BrepEdgeId Find(Point3d start, Point3d end) => new(Enumerable.Range(0, edges.Length).Single(i =>
            box.GetVertex(edges[i].StartVertex!.Value).Point == start && box.GetVertex(edges[i].EndVertex!.Value).Point == end));
    }

    private static async Task VerifyLoopAt(Brep body, BrepEdgeUseReference side, BrepEdgeId rail, bool fromStart)
    {
        var loop = body.GetLoop(body.GetFace(side.Face).Loops[side.LoopIndex]);
        var use = loop.GetTrim(side.TrimIndex);
        await Assert.That(use.Edge).IsEqualTo(rail);
        var previous = fromStart != use.IsReversed;
        var neighbor = loop.GetTrim((side.TrimIndex + loop.TrimCount + (previous ? -1 : 1)) % loop.TrimCount);
        var neighborCurve = neighbor.ParameterCurve;
        var atNeighborStart = previous == neighbor.IsReversed;
        var expected = use.ParameterCurve.Evaluate(fromStart ? use.ParameterCurve.DomainStart : use.ParameterCurve.DomainEnd);
        await AssertNear(neighborCurve.Evaluate(atNeighborStart ? neighborCurve.DomainStart : neighborCurve.DomainEnd), expected);
    }

    private static BrepTrim ReadTrim(Brep body, BrepFaceId face, BrepEdgeId edge)
    {
        var use = body.GetRadialEdgeUses(edge).ToArray().Single(use => use.Face == face);
        return body.GetLoop(body.GetFace(face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
    }

    private static async Task AssertNear(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(2e-12).Because($"{actual} vs {expected}");

    private sealed record Fixture(Brep Source, BrepEdgeId Rail, BrepFaceId Blend, BrepFaceId Support, BrepEdgeId Section);
}
