// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SelectedCurveAndPipeSweepTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_sweep_a_box_face_with_the_pinned_cap_semantics(bool cap)
    {
        var solid = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var options = cap ? new CurveSweepOptions(CapEnds: true) : null;
        var result = BrepPrimitives.CreateCurveSweepFromFaces(solid, [TopFace(solid)], Path(), options);
        await CompareSweep(cap ? "box-capped" : "box-default", result);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_sweep_faces_or_edges_with_distinct_owners_and_equal_local_ids(bool useEdges)
    {
        var first = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var second = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(6, 0, 0)), 2, 3, 4);
        var a = TopFace(first);
        var b = TopFace(second);
        await Assert.That(a).IsEqualTo(b);
        var firstEdges = first.Edges.ToArray();
        var secondEdges = second.Edges.ToArray();
        var options = new CurveSweepOptions(CapEnds: true) { ProfileAtPathStart = true };
        CurveSweepResult result;
        if (useEdges)
        {
            var left = Edges(first, a);
            var right = Edges(second, b);
            await Assert.That(left.SequenceEqual(right)).IsTrue();
            var selection = left.Zip(right).SelectMany(pair =>
                new (Brep Body, BrepEdgeId Edge)[] { (first, pair.First), (second, pair.Second) }).ToArray();
            result = BrepPrimitives.CreateCurveSweepFromEdges(selection, Path(), options);
        }
        else
            result = BrepPrimitives.CreateCurveSweepFromFaces([(first, a), (second, b)], Path(), options);

        await CompareSweep(useEdges ? "two-edge-owners" : "two-faces", result);
        await Assert.That(result.Body.GetMaterialCensus().SolidCount).IsEqualTo(2);
        await Assert.That(first.Edges.ToArray().SequenceEqual(firstEdges)).IsTrue();
        await Assert.That(second.Edges.ToArray().SequenceEqual(secondEdges)).IsTrue();
    }

    [Test]
    public async Task Should_sweep_only_the_bounded_portion_of_each_selected_wire()
    {
        var a = SweepBrepReference.Line(new(-5, 0, 4), new(5, 0, 4));
        var b = SweepBrepReference.Line(new(2, -3, 4), new(2, 7, 4));
        var first = BrepTestTopology.CreateWire(a, new(.5, .7));
        var second = BrepTestTopology.CreateWire(b, new(.3, .6));
        var options = new CurveSweepOptions { ProfileAtPathStart = true };
        var swept = BrepPrimitives.CreateCurveSweepFromEdges([(first, new(0)), (second, new(0))], Path(), options);
        await CompareSweep("trimmed-wires", swept);
        await Assert.That(first.GetEdge(new(0)).Interval).IsEqualTo(new ParameterInterval(.5, .7));
        await Assert.That(second.GetEdge(new(0)).Interval).IsEqualTo(new ParameterInterval(.3, .6));
        await Assert.That(ReferenceEquals(first.GetEdge(new(0)).Curve, a)).IsTrue();
        await Assert.That(ReferenceEquals(second.GetEdge(new(0)).Curve, b)).IsTrue();
    }

    [Test]
    public async Task Should_validate_each_owner_and_id_before_building()
    {
        var native = await Observations();
        var path = Path();
        await Assert.That(native["empty"].SequenceEqual([1, 1])).IsTrue();
        await Assert.That(() => BrepPrimitives.CreateCurveSweepFromFaces([], path)).Throws<ArgumentException>();
        await Assert.That(() => BrepPrimitives.CreateCurveSweepFromEdges([], path)).Throws<ArgumentException>();
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        await Assert.That(() => BrepPrimitives.CreateCurveSweepFromFaces([(box, TopFace(box)), (box, new(100))], path))
            .Throws<ArgumentException>();
        await Assert.That(() => BrepPrimitives.CreateCurveSweepFromEdges([(box, new(0)), (null!, new(0))], path))
            .Throws<ArgumentNullException>();
    }

    [Test]
    [Arguments("pipe-ellipse-0", true, .99)]
    [Arguments("pipe-ellipse-1", true, 1.01)]
    [Arguments("pipe-ellipse-2", true, 1.5)]
    [Arguments("pipe-ellipse-3", true, 3d)]
    [Arguments("pipe-ellipse-4", true, 5d)]
    [Arguments("pipe-circle-0", false, 1.98)]
    [Arguments("pipe-circle-1", false, 2.02)]
    public async Task Should_match_pinned_pipe_construction_inside_or_beyond_a_bend(string key, bool ellipse, double radius)
    {
        var source = ellipse
            ? new Ellipse3d(Frame3d.Identity, 2, 4).ToBSplineCurve()
            : new Circle3d(Frame3d.Identity, 2).ToBSplineCurve();
        var expected = (await Observations())[key];
        if (expected[0] == 0)
            await AssertBendRefused(source, radius);
        else
        {
            var result = BrepPrimitives.CreatePipeSweep(source, radius);
            await Assert.That(result.IsManifoldSolid).IsEqualTo(expected[1] == 1);
            await Assert.That(result.Faces.Length).IsEqualTo((int)expected[2]);
            if (!ellipse)
                await Assert.That(Math.Abs(result.GetVolume() - 4 * Math.PI * Math.PI * radius * radius)).IsLessThan(1e-5);
        }
    }

    [Test]
    public async Task Should_check_the_incoming_curvature_at_a_knot_with_a_straight_outgoing_span()
    {
        var source = new BSplineCurve(2,
            [new(-2, 1, 0), new(-1, 0, 0), default, new(1, 0, 0), new(2, 0, 0)],
            [0, 0, 0, .5, .5, 1, 1, 1]);
        var native = await Observations();
        await Assert.That(native["pipe-knot-left"][0]).IsEqualTo(0);
        await AssertBendRefused(source, 2.002);
        var translated = BrepPrimitives.CreatePipeSweep(source, 2.002, capEnds: false, translateProfile: true);
        await Assert.That(translated.Faces.Length).IsGreaterThan(0);
    }

    private static async Task AssertBendRefused(BSplineCurve source, double radius)
    {
        var exception = await Assert.That(() => BrepPrimitives.CreatePipeSweep(source, radius)).Throws<ArgumentException>();
        await Assert.That(exception?.ParamName).IsEqualTo("radius");
    }

    private static BSplineCurve Path() => SweepBrepReference.Line(new(0, 0, 4), new(0, 0, 9));

    private static BrepFaceId TopFace(Brep body) =>
        Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(face => Edges(body, face).All(edge => body.GetVertex(body.GetEdge(edge).StartVertex!.Value).Point.Z == 4 &&
                body.GetVertex(body.GetEdge(edge).EndVertex!.Value).Point.Z == 4));

    private static BrepEdgeId[] Edges(Brep body, BrepFaceId face) =>
        body.GetFace(face).Loops.ToArray().SelectMany(loop => body.GetLoop(loop).Edges.ToArray()).Select(use => use.Edge).Distinct().ToArray();

    private static Task<IReadOnlyDictionary<string, double[]>> Observations() =>
        SolidCoreReference.ReadObservations("selected_curve_and_pipe_sweeps", "TEDTOOLKIT_SELECTED_CURVE_AND_PIPE_SWEEPS_REFERENCE");

    private static async Task CompareSweep(string key, CurveSweepResult actual)
    {
        var expected = (await Observations())[key];
        await Assert.That(actual.StartFaces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(actual.SideFaces.Length).IsEqualTo((int)expected[1]);
        await Assert.That(actual.EndFaces.Length).IsEqualTo((int)expected[2]);
        await Assert.That(actual.Body.Faces.Length).IsEqualTo((int)expected[3]);
        await Assert.That(actual.Body.Edges.Length).IsEqualTo((int)expected[4]);
        await Assert.That(actual.Body.Vertices.Length).IsEqualTo((int)expected[5]);
        await Assert.That(actual.Body.IsManifoldSolid).IsEqualTo(expected[6] == 1);
        await Assert.That(Math.Abs(actual.Body.GetVolume() - expected[7])).IsLessThan(1e-9);
        var remaining = actual.Body.Vertices.ToArray().Select(vertex => vertex.Point).ToList();
        for (var i = 8; i < expected.Length; i += 3)
        {
            var point = new Point3d(expected[i], expected[i + 1], expected[i + 2]);
            var found = remaining.FindIndex(candidate => candidate.OffsetFrom(point).Length < 1e-9);
            await Assert.That(found).IsGreaterThanOrEqualTo(0).Because($"{key} vertex {point}");
            remaining.RemoveAt(found);
        }
        await Assert.That(remaining.Count).IsEqualTo(0);
    }
}
