using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    [Test]
    [Arguments("acute-prism")]
    [Arguments("obtuse-prism")]
    [Arguments("tilted-prism")]
    [Arguments("concave-prism")]
    public async Task Should_insert_the_rebuilt_rails_and_match_the_native_solid(string name)
    {
        const double tolerance = 2e-6;
        var (body, edge) = CreateRebuiltInsertionPrism(name);
        var original = body.GetEdge(edge);
        var rails = MakeInsertionRails(body, edge, extension: .5, tolerance);
        if (name == "obtuse-prism")
            rails = new(rails.Centerline.Reverse(), rails.SecondRail.Reverse(), rails.FirstRail.Reverse(),
                ReverseUv(rails.SecondParameters), ReverseUv(rails.FirstParameters));

        var inserted = ExactRoundBuilder.TryInsertRebuiltOpenRound(body, edge, rails, tolerance, out var rounded, out var id);
        await Assert.That(inserted).IsTrue();
        await Assert.That(rounded!.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetEdge(edge)).IsEqualTo(original);
        await Assert.That(rounded.Vertices.Length).IsEqualTo(body.Vertices.Length + 2);
        await Assert.That(rounded.Edges.Length).IsEqualTo(body.Edges.Length + 3);

        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var expected = (await SolidCoreReference.ReadObservations("open_edge_rounds", "TEDTOOLKIT_OPEN_EDGE_ROUNDS_REFERENCE"))[name];
        var measured = BrepOperations.Measure(record, 1e-8);
        await Assert.That(restored.Faces.Length - body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(measured.SurfaceArea - body.GetSurfaceArea(1e-8)).IsEqualTo(expected[1]).Within(3e-6);
        await Assert.That(measured.Volume - body.GetVolume(1e-8)).IsEqualTo(expected[2]).Within(3e-6);
        await Assert.That(restored.GetFaceArea(id, 1e-8)).IsEqualTo(expected[3]).Within(3e-6);

        var round = restored.GetFace(id);
        var loop = restored.GetLoop(round.Loops[0]);
        await Assert.That(loop.TrimCount).IsEqualTo(4);
        var capCuts = new List<double>();
        foreach (var use in loop.Edges.ToArray())
        {
            var spatial = restored.GetEdge(use.Edge);
            var adjacent = restored.GetRadialEdgeUses(use.Edge).ToArray().Single(item => item.Face != id);
            var face = restored.GetFace(adjacent.Face);
            var mate = restored.GetLoop(face.Loops[adjacent.LoopIndex]).GetTrim(adjacent.TrimIndex);
            var first = AtFraction(use.ParameterCurve, 0);
            var last = AtFraction(use.ParameterCurve, 1);
            if (first.Y != last.Y)
                capCuts.Add(Math.Abs(last.X - first.X));
            foreach (var t in new[] { 0d, .2, .5, .8, 1d })
            {
                var point = spatial.Curve.Evaluate(spatial.Interval.Evaluate(t));
                var uv = AtFraction(use.ParameterCurve, t);
                var other = AtFraction(mate.ParameterCurve, t);
                await Assert.That(round.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(tolerance);
                await Assert.That(face.Surface.Evaluate(other.X, other.Y).OffsetFrom(point).Length).IsLessThan(tolerance);
            }
        }
        await Assert.That(capCuts.Count).IsEqualTo(2);
        if (name == "tilted-prism")
            await Assert.That(capCuts.All(delta => delta > 1e-3)).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
    }

    [Test]
    public async Task Should_refuse_prepared_rails_which_leave_one_host_cap_unreached()
    {
        var (body, edge) = CreateRebuiltInsertionPrism("acute-prism");
        var rails = MakeInsertionRails(body, edge, extension: -.25, tolerance: 2e-6);
        var inserted = ExactRoundBuilder.TryInsertRebuiltOpenRound(body, edge, rails, 2e-6, out var result, out _);
        await Assert.That(inserted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(body.IsManifoldSolid).IsTrue();
    }

    private static (Brep Body, BrepEdgeId Edge) CreateRebuiltInsertionPrism(string name)
    {
        if (name == "concave-prism")
            return CreateRoundPrism([default, new(8, 0, 0), new(8, 2, 0), new(2, 2, 0), new(2, 8, 0), new(0, 8, 0)],
                new(0, 0, 1), new(2, 2, 0));
        var angle = name == "obtuse-prism" ? 2 * Math.PI / 3 : Math.PI / 3;
        var direction = name == "tilted-prism" ? new Vector3d(.25, .2, 1) : new(0, 0, 1);
        if (!direction.TryNormalizeDirection(out var axis))
            throw new InvalidOperationException("The test prism needs an extrusion direction.");
        return CreateRoundPrism(angle, axis, 8);
    }

    private static RebuiltRoundRails MakeInsertionRails(Brep body, BrepEdgeId id, double extension, double tolerance)
    {
        var edge = body.GetEdge(id);
        var a = body.GetVertex(edge.StartVertex!.Value).Point;
        var b = body.GetVertex(edge.EndVertex!.Value).Point;
        var direction = b.OffsetFrom(a);
        if (!direction.TryGetLengthAndDirection(out var length, out var axis) ||
            !body.TryTraceRollingBallSpine(id, Radius, out var spine, 1e-9) ||
            !spine.TryEvaluate(edge.Interval.Midpoint, out var sample))
            throw new InvalidOperationException("The original edge must have a regular rolling-ball section.");

        var first = ReadPlane(spine.FirstFace, sample.FirstContact, out var firstChart, out var firstMap);
        var second = ReadPlane(spine.SecondFace, sample.SecondContact, out var secondChart, out var secondMap);
        double[] positions = [-extension, length * .5, length + extension];
        var projection = new RoundRailEnd[positions.Length];
        var witnesses = new RoundSectionWitness[positions.Length];
        var origin = edge.Curve.Evaluate(edge.Interval.Midpoint);
        for (var i = 0; i < positions.Length; i++)
        {
            var guide = a.Along(axis, positions[i]);
            var move = guide.OffsetFrom(origin);
            projection[i] = new(guide, i == 0, i != 1);
            witnesses[i] = new(new(sample.Center.Along(move, 1), firstMap.ParametersOf(sample.FirstContact.Along(move, 1)),
                secondMap.ParametersOf(sample.SecondContact.Along(move, 1))), axis);
        }
        if (!ExactRoundBuilder.TryPlanRoundRailStations(edge.Curve, edge.Interval, false, projection, out var plan) ||
            !ExactRoundBuilder.TryRebuildRoundRails(plan, witnesses, first, firstChart, second, secondChart, tolerance / 4, out var rails))
            throw new InvalidOperationException("The test prism must yield prepared round rails.");
        return rails;

        RoundStationSupport ReadPlane(BrepFaceId face, Point3d contact, out RoundSectionChart chart, out AffineSurfaceChart map)
        {
            if (!AffineSurfaceChart.TryCreate(body.GetFace(face).NurbsForm, out map))
                throw new InvalidOperationException("The test support must have an affine chart.");
            var du = map.Frame.XAxis.Scale(map.AlongU / map.U.Length);
            var dv = map.Frame.XAxis.Scale(map.AcrossV / map.V.Length).Add(map.Frame.YAxis.Scale(map.AlongV / map.V.Length));
            var plane = new PlanarSurface3d(map.Frame.Origin.Along(du, -map.U.Min).Along(dv, -map.V.Min), du, dv);
            chart = new(new(map.U, map.V), SurfaceSeamDirections.None);
            return new(new(plane, sample.Center.OffsetFrom(contact).Dot(map.Frame.ZAxis)), map.ParametersOf(contact));
        }
    }

    private static BSplineCurve2d ReverseUv(BSplineCurve2d curve)
    {
        var controls = curve.ControlPoints.ToArray();
        Array.Reverse(controls);
        var knots = curve.Knots.ToArray();
        Array.Reverse(knots);
        for (var i = 0; i < knots.Length; i++)
            knots[i] = curve.DomainStart + (curve.DomainEnd - knots[i]);
        return new(curve.Degree, controls, knots);
    }
}
