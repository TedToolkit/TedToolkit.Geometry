using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class TryMoveCylindricalBandSeamTests
{
    private const double Tolerance = 1e-6;

    /// <summary>Moves a cylinder seam across a divided planar rim and restores its original ruling.</summary>
    [Test]
    [Arguments("chain-cylinder-run-on", 0d, false)]
    [Arguments("chain-cylinder-shifted-gap", .2, false)]
    [Arguments("chain-cylinder-shifted-gap", .2, true)]
    public async Task Should_rebuild_split_rims_and_restore_the_original_chart(string key, double phase, bool swapAxes)
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4);
        var wall = Enumerable.Range(0, cylinder.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => cylinder.GetFace(id).SurfaceLabel is CylinderFaceLabel);
        var top = Enumerable.Range(0, cylinder.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => cylinder.GetFace(id).NurbsForm.ControlPoints.ToArray().All(point => point.Z == 4));
        var (sin, cos) = Math.SinCos(phase);
        var y = Math.Sqrt(3);
        var chord = new LineSegment3d(new(cos + y * sin, sin - y * cos, 4), new(cos - y * sin, sin + y * cos, 4));
        var source = (cylinder.SplitFaceByCurves(top, [chord]) ??
            throw new InvalidOperationException("The cylinder cap needs two regions.")).Body;
        if (swapAxes)
            source = BrepStitcher.FlipFaces(source, [wall]);
        var first = FindEdges(source, OnRim(.3)).Single();
        var second = FindEdges(source, OnRim(-.3)).Single();
        await Assert.That(first == second).IsFalse();
        var native = (await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];
        var turn = source.PlanRoundChainSeamTurns([new(first, .5)]).Single();

        var moved = source.TryMoveCylindricalBandSeam(wall, turn.Surface.Frame.XAxis, out var working);

        await Assert.That(moved).IsTrue();
        await CompareBody(working, native, 7);
        var guide = FindEdges(working, OnRim(.3)).Single();
        await Assert.That(FindEdges(working, OnRim(-.3)).Single()).IsEqualTo(guide);
        var ends = new[] { working.GetEdge(guide).StartVertex!.Value, working.GetEdge(guide).EndVertex!.Value }
            .Select(id => working.GetVertex(id).Point).OrderBy(point => point.Y).ToArray();
        await Assert.That(ends[0].OffsetFrom(new(native[3], native[4], 4)).Length).IsLessThan(Tolerance);
        await Assert.That(ends[1].OffsetFrom(new(native[5], native[6], 4)).Length).IsLessThan(Tolerance);
        var newSeam = new Point3d(2 * native[1], 2 * native[2], 2);
        var oldSeam = new Point3d(2, 0, 2);
        await Assert.That(HasSeam(working, wall, newSeam)).IsEqualTo(native[13] == 1);
        await Assert.That(FindEdges(working, chord.Evaluate(.5)).Length).IsEqualTo((int)native[14]);
        await Assert.That(HasSeam(working, wall, oldSeam)).IsFalse();
        var label = (CylinderFaceLabel)working.GetFace(wall).SurfaceLabel!;
        await Assert.That(label.Frame.XAxis.Subtract(turn.Surface.Frame.XAxis).Length).IsLessThan(Tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(working);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var exchanged = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(HasSeam(exchanged, wall, newSeam)).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.05)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);

        var restored = exchanged.TryMoveCylindricalBandSeam(wall, Frame3d.Identity.XAxis, out var originalChart);

        await Assert.That(restored).IsTrue();
        await CompareBody(originalChart, native, 15);
        await Assert.That(HasSeam(originalChart, wall, oldSeam)).IsEqualTo(native[21] == 1);
        await Assert.That(HasSeam(originalChart, wall, newSeam)).IsFalse();
        await Assert.That(HasSeam(source, wall, oldSeam)).IsTrue();
        await Assert.That(FindEdges(source, OnRim(.3)).Single()).IsEqualTo(first);
        await Assert.That(FindEdges(source, OnRim(-.3)).Single()).IsEqualTo(second);
    }

    /// <summary>Preserves an authored cap division ending at the old seam and reuses that vertex on return.</summary>
    [Test]
    public async Task Should_keep_the_old_seam_vertex_when_it_also_bounds_a_cap_division()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4);
        var wall = Enumerable.Range(0, cylinder.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => cylinder.GetFace(id).SurfaceLabel is CylinderFaceLabel);
        var top = Enumerable.Range(0, cylinder.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => cylinder.GetFace(id).NurbsForm.ControlPoints.ToArray().All(point => point.Z == 4));
        var corner = new Point3d(2, 0, 4);
        var cut = new LineSegment3d(corner, new(0, 2, 4));
        var source = (cylinder.SplitFaceByCurves(top, [cut]) ??
            throw new InvalidOperationException("The cylinder cap needs a division at the seam.")).Body;
        var native = (await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))["chain-cylinder-retained-joint"];

        var moved = source.TryMoveCylindricalBandSeam(wall, new(-1, 0, 0), out var turned);

        await Assert.That(moved).IsTrue();
        await CompareBody(turned, native, 0);
        await Assert.That(turned.Vertices.ToArray().Count(vertex => vertex.Point.OffsetFrom(corner).Length < Tolerance)).IsEqualTo(1);
        await Assert.That(FindEdges(turned, cut.Evaluate(.5)).Length).IsEqualTo((int)native[6]);
        await Assert.That(HasSeam(turned, wall, new(2, 0, 2))).IsFalse();
        await Assert.That(HasSeam(turned, wall, new(-2, 0, 2))).IsTrue();

        var restored = turned.TryMoveCylindricalBandSeam(wall, new(1, 0, 0), out var originalChart);

        await Assert.That(restored).IsTrue();
        await CompareBody(originalChart, native, 7);
        await Assert.That(originalChart.Vertices.ToArray().Count(vertex => vertex.Point.OffsetFrom(corner).Length < Tolerance)).IsEqualTo(1);
        await Assert.That(HasSeam(originalChart, wall, new(2, 0, 2))).IsTrue();
    }

    /// <summary>Moves the wall seam independently of the toroidal round and restores the shared rim topology.</summary>
    [Test]
    [Arguments("chain-cylinder-seam-after-round", -1.1, false)]
    [Arguments("chain-cylinder-turn-round-restore", .37, true)]
    public async Task Should_preserve_the_round_and_its_own_chart_during_wall_seam_edits(string key, double phase, bool moveBeforeRound)
    {
        var source = BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4);
        var wall = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => source.GetFace(id).SurfaceLabel is CylinderFaceLabel);
        var (sin, cos) = Math.SinCos(phase);
        var direction = new Vector3d(cos, sin, 0);
        if (moveBeforeRound)
        {
            await Assert.That(source.TryMoveCylindricalBandSeam(wall, direction, out var shifted)).IsTrue();
            source = shifted;
        }
        var guide = FindEdges(source, new(0, 3, 4)).Single();
        await Assert.That(ExactRoundBuilder.TryInsertCircularRound(source, guide, .5, out var rounded, out var round)).IsTrue();
        var roundGeometry = rounded!.GetFace(round).NurbsForm;
        var wallBefore = rounded.GetFace(wall);
        var modelHeight = wallBefore.Surface.ActiveSurfaceBounds.V;
        var supportHeight = wallBefore.NurbsForm.ActiveSurfaceBounds.V;
        await Assert.That(modelHeight.Length).IsLessThan(supportHeight.Length);
        var body = rounded;
        if (!moveBeforeRound)
        {
            await Assert.That(body.TryMoveCylindricalBandSeam(wall, direction, out var shifted)).IsTrue();
            body = shifted;
        }
        var native = (await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];
        var tangency = .5 / Math.Sqrt(2);
        var seamOnTorus = (moveBeforeRound ? direction : new Vector3d(1, 0, 0)).Scale(2.5 + tangency);
        var roundWitness = new Point3d(seamOnTorus.X, seamOnTorus.Y, 3.5 + tangency);
        var movedWitness = new Point3d(3 * cos, 3 * sin, 2);
        var oldWitness = new Point3d(3, 0, 2);
        await CompareBody(body, native, 0);
        await Assert.That(HasSeam(body, wall, movedWitness)).IsEqualTo(native[6] == 1);
        await Assert.That(HasSeam(body, round, roundWitness)).IsEqualTo(native[7] == 1);
        await Assert.That(HasSeam(body, wall, oldWitness)).IsFalse();
        await Assert.That(ReferenceEquals(body.GetFace(round).NurbsForm, roundGeometry)).IsTrue();

        var restored = body.TryMoveCylindricalBandSeam(wall, new(1, 0, 0), out var result);

        await Assert.That(restored).IsTrue();
        await CompareBody(result, native, 8);
        await Assert.That(HasSeam(result, wall, oldWitness)).IsEqualTo(native[14] == 1);
        await Assert.That(HasSeam(result, round, roundWitness)).IsEqualTo(native[15] == 1);
        await Assert.That(HasSeam(result, wall, movedWitness)).IsFalse();
        await Assert.That(ReferenceEquals(result.GetFace(round).NurbsForm, roundGeometry)).IsTrue();
        await Assert.That(result.GetFace(wall).Surface.ActiveSurfaceBounds.V).IsEqualTo(modelHeight);
        await Assert.That(result.GetFace(wall).NurbsForm.ActiveSurfaceBounds.V).IsEqualTo(supportHeight);
        await CheckExchange(body);
        await CheckExchange(result);
    }

    /// <summary>Keeps a blind pocket's shared spatial trims when moving the wall seam away from the opening.</summary>
    [Test]
    [Arguments("chain-cylinder-pocket-wrap", 1.5 * Math.PI, false)]
    [Arguments("chain-cylinder-pocket-wrap", 1.5 * Math.PI, true)]
    [Arguments("chain-cylinder-pocket-stay", .25, false)]
    public async Task Should_carry_the_pocket_loop_in_one_copy_of_the_restarted_chart(string key, double phase, bool swapped)
    {
        var (source, wall) = CreateCylinderWithSectorFeature();
        if (swapped)
            source = BrepStitcher.FlipFaces(source, [wall]);
        var native = (await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];
        var hole = new Point3d(0, 3, 2);
        var oldRuling = new Point3d(3, 0, 2);
        var (sin, cos) = Math.SinCos(phase);
        var target = new Point3d(3 * cos, 3 * sin, 2);
        var boundary = source.GetEdge(FindEdges(source, hole).Single()).Curve;
        await CompareBody(source, native, 8);

        var moved = source.TryMoveCylindricalBandSeam(wall, new(cos, sin, 0), out var shifted);

        await Assert.That(moved).IsTrue();
        await CompareBody(shifted, native, 0);
        await Assert.That(HasSeam(shifted, wall, target)).IsEqualTo(native[6] == 1);
        await Assert.That(HasSeam(shifted, wall, oldRuling)).IsFalse();
        await Assert.That(FindEdges(shifted, hole).Length).IsEqualTo((int)native[7]);
        await Assert.That(ReferenceEquals(shifted.GetEdge(FindEdges(shifted, hole).Single()).Curve, boundary)).IsTrue();
        await CheckPocketTrims(shifted, wall);
        await CheckExchange(shifted);

        var restored = shifted.TryMoveCylindricalBandSeam(wall, new(1, 0, 0), out var result);

        await Assert.That(restored).IsTrue();
        await CompareBody(result, native, 8);
        await Assert.That(HasSeam(result, wall, oldRuling)).IsEqualTo(native[14] == 1);
        await Assert.That(HasSeam(result, wall, target)).IsFalse();
        await Assert.That(FindEdges(result, hole).Length).IsEqualTo((int)native[15]);
        await CheckPocketTrims(result, wall);
        await Assert.That(HasSeam(source, wall, oldRuling)).IsTrue();
    }

    /// <summary>Reuses a pocket side and its two vertices where the new meridian follows the opening.</summary>
    [Test]
    [Arguments("chain-cylinder-pocket-first-side", true, false)]
    [Arguments("chain-cylinder-pocket-first-side", true, true)]
    [Arguments("chain-cylinder-pocket-last-side", false, false)]
    [Arguments("chain-cylinder-pocket-last-side", false, true)]
    public async Task Should_keep_the_original_pocket_edge_when_it_coincides_with_the_ruling(string key, bool first, bool swapped)
    {
        var (source, wall) = CreateCylinderWithSectorFeature();
        if (swapped)
            source = BrepStitcher.FlipFaces(source, [wall]);
        var direction = first ? new Vector3d(0, 1, 0) : new(-1, 0, 0);
        Point3d OnRuling(double z) => new(3 * direction.X, 3 * direction.Y, z);
        var original = source.GetEdge(FindEdges(source, OnRuling(2)).Single());
        var native = (await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];

        var moved = source.TryMoveCylindricalBandSeam(wall, direction, out var shifted);

        await Assert.That(moved).IsTrue();
        await CompareBody(shifted, native, 0);
        var shared = FindEdges(shifted, OnRuling(2)).Single();
        await Assert.That(ReferenceEquals(shifted.GetEdge(shared).Curve, original.Curve)).IsTrue();
        var uses = shifted.GetRadialEdgeUses(shared).ToArray();
        await Assert.That(uses.Select(use => use.Face).Distinct().Count()).IsEqualTo((int)native[20]);
        var wallUse = uses.Single(use => use.Face == wall);
        var wallFace = shifted.GetFace(wall);
        var uv = shifted.GetLoop(wallFace.Loops[wallUse.LoopIndex]).GetTrim(wallUse.TrimIndex).ParameterCurve;
        var at = uv.Evaluate(double.Lerp(uv.DomainStart, uv.DomainEnd, .5));
        var bounds = swapped ? wallFace.Surface.ActiveSurfaceBounds.V : wallFace.Surface.ActiveSurfaceBounds.U;
        await Assert.That(swapped ? at.Y : at.X).IsEqualTo(first ? bounds.Max : bounds.Min).Within(Tolerance);
        await Assert.That(HasSeam(shifted, wall, OnRuling(.25))).IsEqualTo(native[6] == 1);
        await Assert.That(HasSeam(shifted, wall, OnRuling(3.5))).IsEqualTo(native[17] == 1);
        await Assert.That(HasSeam(shifted, wall, OnRuling(2))).IsFalse();
        await CheckExchange(shifted);
        var record = BrepConverter.ToRecordWithRadialUses(shifted);
        var copy = BrepConverter.ToKernel(record, validateTopology: true);

        var restored = copy.TryMoveCylindricalBandSeam(wall, new(1, 0, 0), out var body);

        await Assert.That(restored).IsTrue();
        await CompareBody(body, native, 8);
        await Assert.That(HasSeam(body, wall, new(3, 0, 2))).IsEqualTo(native[14] == 1);
        await Assert.That(HasSeam(source, wall, new(3, 0, 2))).IsTrue();
        await CheckPocketTrims(body, wall);
        await CheckExchange(body);
    }

    /// <summary>Installs the seam above and below an opening with the same trim incidence as SolidCore.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_interrupt_and_restore_the_seam_across_transverse_pockets(bool swapped, bool twoPockets)
    {
        var (source, wall) = CreateCylinderWithSectorFeature(twoPockets: twoPockets);
        if (swapped)
            source = BrepStitcher.FlipFaces(source, [wall]);
        var key = twoPockets ? "chain-cylinder-pockets-crossing" : "chain-cylinder-pocket-crossing";
        var native = (await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];
        var offset = 3 / Math.Sqrt(2);

        var moved = source.TryMoveCylindricalBandSeam(wall, new(-1, 1, 0), out var shifted);

        await Assert.That(moved).IsTrue();
        await CompareBody(shifted, native, 0);
        await Assert.That(shifted.GetFace(wall).Loops.Length).IsEqualTo(1);
        await Assert.That(HasSeam(shifted, wall, new(-offset, offset, .5))).IsEqualTo(native[6] == 1);
        await Assert.That(HasSeam(shifted, wall, new(-offset, offset, 2))).IsEqualTo(native[16] == 1);
        await Assert.That(HasSeam(shifted, wall, new(-offset, offset, 3.5))).IsEqualTo(native[17] == 1);
        if (twoPockets)
        {
            await Assert.That(HasSeam(shifted, wall, new(-offset, offset, .875))).IsEqualTo(native[18] == 1);
            await Assert.That(HasSeam(shifted, wall, new(-offset, offset, 2.875))).IsEqualTo(native[19] == 1);
        }
        await Assert.That(HasSeam(source, wall, new(3, 0, 2))).IsTrue();
        await CheckExchange(shifted);

        var record = BrepConverter.ToRecordWithRadialUses(shifted);
        var working = swapped ? BrepConverter.ToKernel(record, validateTopology: true) : shifted;
        var restored = working.TryMoveCylindricalBandSeam(wall, new(1, 0, 0), out var body);

        await Assert.That(restored).IsTrue();
        await CompareBody(body, native, 8);
        await Assert.That(HasSeam(body, wall, new(3, 0, 2))).IsEqualTo(native[14] == 1);
        await Assert.That(HasSeam(body, wall, new(-offset, offset, .5))).IsFalse();
        await CheckPocketTrims(body, wall, twoPockets ? 2 : 1);
        await CheckExchange(body);
    }

    internal static (Brep Body, BrepFaceId Wall) CreateCylinderWithSectorFeature(bool twoPockets = false, bool outward = false)
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4);
        var wall = FindWall(cylinder);
        var surface = cylinder.GetFace(wall).Surface;
        var bounds = surface.ActiveSurfaceBounds;
        var u = new ParameterInterval(bounds.U.Evaluate(.25), bounds.U.Evaluate(.5));
        ParameterInterval[] stations = twoPockets ? [new(.5, 1.25), new(2.5, 3.25)] : [new(1, 3)];
        var pockets = new List<Brep>();
        var exterior = cylinder;
        foreach (var v in stations)
        {
            BSplineCurve[] borders =
            [
                surface.CreateIsoCurveAtV(v.Min).Extract(u),
                surface.CreateIsoCurveAtU(u.Max).Extract(v),
                surface.CreateIsoCurveAtV(v.Max).Extract(u),
                surface.CreateIsoCurveAtU(u.Min).Extract(v),
            ];
            var cut = exterior.SplitFaceByCurves(FindWall(exterior), borders) ??
                throw new InvalidOperationException("The cylindrical wall needs an interior cutout.");
            var opening = cut.Regions.Single(region => cut.Body.GetFace(region.Face).Loops.Length == 1).Face;
            exterior = BrepStitcher.KeepFaces(cut.Body, Enumerable.Range(0, cut.Body.Faces.Length)
                .Select(i => i != opening.Index).ToArray());
            var wedge = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity.Translate(new(0, 0, v.Min)), v.Length,
                outward ? 3 : 2, outward ? 5 : 3, 90, 180);
            var mouth = Enumerable.Range(0, wedge.Faces.Length).Select(i => new BrepFaceId(i))
                .Single(id => wedge.GetFaceEdgeIds(id).All(edge =>
                    AtRadius(wedge, wedge.GetEdge(edge).StartVertex!.Value) && AtRadius(wedge, wedge.GetEdge(edge).EndVertex!.Value)));
            var pocket = BrepStitcher.KeepFaces(wedge, Enumerable.Range(0, wedge.Faces.Length)
                .Select(i => i != mouth.Index).ToArray());
            pockets.Add(outward ? pocket :
                BrepStitcher.FlipFaces(pocket, Enumerable.Range(0, pocket.Faces.Length).Select(i => new BrepFaceId(i)).ToArray(),
                    preserveSpatialSides: false));
        }
        var sewn = BrepStitcher.StitchAndOrient([exterior, .. pockets], Tolerance);
        var sides = sewn.Faces.ToArray().Select((face, i) => new BrepFaceUse(new(i), face.FirstSideIsReversed)).ToArray();
        var boundary = new Brep(sewn.Vertices.ToArray(), sewn.Edges.ToArray(), sewn.Loops.ToArray(), sewn.Faces.ToArray(),
            [new(new(0), sides)], [new(true, [new(0)])], tolerance: sewn.Tolerance);
        var body = BrepStitcher.AssembleSelectedBoundary(boundary, default).MatchSewnTrimIntervals(0, default, makePortable: true);
        return (body, FindWall(body));

        static bool AtRadius(Brep wedge, BrepVertexId id)
        {
            var point = wedge.GetVertex(id).Point;
            return Math.Abs(double.Hypot(point.X, point.Y) - 3) < Tolerance;
        }

        static BrepFaceId FindWall(Brep body) => Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: 3 });
    }

    private static async Task CheckPocketTrims(Brep body, BrepFaceId wall, int count = 1)
    {
        var face = body.GetFace(wall);
        await Assert.That(face.Loops.Length).IsEqualTo(count + 1);
        foreach (var id in face.Loops[1..].ToArray())
        {
            var loop = body.GetLoop(id);
            await Assert.That(loop.TrimCount).IsEqualTo(4);
            foreach (var use in loop.Edges.ToArray())
            {
                var edge = body.GetEdge(use.Edge);
                foreach (var fraction in new[] { 0d, .39, 1d })
                {
                    var t = double.Lerp(use.ParameterCurve.DomainStart, use.ParameterCurve.DomainEnd, fraction);
                    var uv = use.ParameterCurve.Evaluate(t);
                    var lift = face.Surface.Evaluate(uv.X, uv.Y);
                    await Assert.That(lift.OffsetFrom(edge.Curve.Evaluate(edge.Interval.Evaluate(fraction))).Length).IsLessThan(Tolerance);
                }
            }
        }
    }

    private static async Task CheckExchange(Brep body)
    {
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var copy = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(copy.IsManifoldSolid).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.05)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
    }

    private static async Task CompareBody(Brep body, double[] expected, int from)
    {
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[from]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[from + 1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[from + 2]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(expected[from + 3]).Within(5 * Tolerance);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected[from + 4]).Within(5 * Tolerance);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(expected[from + 5] == 1);
    }

    private static bool HasSeam(Brep body, BrepFaceId face, Point3d point) => FindEdges(body, point).Any(id =>
    {
        var uses = body.GetRadialEdgeUses(id);
        return uses.Length == 2 && uses[0].Face == face && uses[1].Face == face;
    });

    private static Point3d OnRim(double angle) => new(2 * Math.Cos(angle), 2 * Math.Sin(angle), 4);

    private static BrepEdgeId[] FindEdges(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Where(id => body.ClosestPointOnEdge(id, point, Tolerance) is { Distance: <= Tolerance }).ToArray();
}
