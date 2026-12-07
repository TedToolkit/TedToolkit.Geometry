using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class RoundedBottomSphericalShellTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(true, true)]
    public async Task Should_continue_the_dome_and_bridge_the_rounded_bottom_by_a_cylinder(bool reverse, bool placed)
    {
        var (source, dome, bottom, flank, round) = CreateCapsule();
        source = source.WithFaceMassAttribute(dome, new(1, .1))
            .WithFaceMassAttribute(flank, new(2, .2))
            .WithFaceMassAttribute(round, new(3, .3));
        var frame = Frame3d.Identity;
        if (placed)
        {
            await Assert.That(Frame3d.TryCreate(new(7, -6, 9), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
            source = source.Transform(Transform3d.FromFrame(frame));
        }
        var input = BrepConverter.ToRecordWithRadialUses(source);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(source.IsManifoldSolid).IsTrue();
        if (!placed)
            await Assert.That(source.GetVolume(1e-8)).IsEqualTo(920d / 3 * Math.PI + 6 * Math.PI * Math.PI).Within(1e-5);

        BrepFaceId[] openings = reverse ? [bottom, dome] : [dome, bottom];
        var record = BrepOperations.Shell(input, -1, openings);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var shell = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(shell.IsManifoldSolid).IsTrue();
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((shell.Faces.Length, shell.Edges.Length, shell.Vertices.Length)).IsEqualTo((6, 12, 6));
        // The native test subtracts the cavity's cylinder, quarter round and spherical cap
        // from the original capsule with its bottom fillet.
        await Assert.That(shell.GetVolume(1e-8)).IsEqualTo(284d / 3 * Math.PI + 4.5 * Math.PI * Math.PI).Within(2e-5);
        // The measured skin consists of three cylinders, two quarter tori and one sphere zone.
        await Assert.That(shell.GetSurfaceArea(1e-8)).IsEqualTo(214 * Math.PI + 9 * Math.PI * Math.PI).Within(2e-5);

        var faces = shell.Faces.ToArray();
        var bridge = new BrepFaceId(Array.FindIndex(faces, face => face.SurfaceLabel is CylinderFaceLabel { Radius: > 2.99 and < 3.01 }));
        await Assert.That(bridge.Index).IsGreaterThanOrEqualTo(0);
        await Assert.That(shell.GetFace(bridge).MassAttribute.HasValue).IsFalse();
        await Assert.That(faces.Count(face => face.MassAttribute == new BrepFaceMassAttribute(1, .1))).IsEqualTo(1);
        await Assert.That(faces.Count(face => face.MassAttribute == new BrepFaceMassAttribute(2, .2))).IsEqualTo(2);
        await Assert.That(faces.Count(face => face.MassAttribute == new BrepFaceMassAttribute(3, .3))).IsEqualTo(2);
        await Assert.That(faces.Count(face => face.SurfaceLabel is TorusFaceLabel)).IsEqualTo(2);
        await Assert.That(faces.Count(face => face.SurfaceLabel is SphereFaceLabel)).IsEqualTo(1);
        await Assert.That(faces.Count(face => face.SurfaceLabel is CylinderFaceLabel)).IsEqualTo(3);
        var bridgeRims = shell.GetFaceEdgeIds(bridge).Select(shell.GetEdge).Where(edge => edge.StartVertex == edge.EndVertex)
            .Select(edge => frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Evaluate(.34)))).OrderBy(point => point.Z).ToArray();
        await Assert.That(bridgeRims.Length).IsEqualTo(2);
        await Assert.That(bridgeRims[0].Z).IsEqualTo(0d).Within(1e-8);
        await Assert.That(bridgeRims[1].Z).IsEqualTo(1d).Within(1e-8);
        await Assert.That(bridgeRims.All(point => Math.Abs(double.Hypot(point.X, point.Y) - 3) < 1e-8)).IsTrue();
        await Assert.That(shell.GetFaceArea(bridge, 1e-8)).IsEqualTo(6 * Math.PI).Within(1e-6);

        var zone = new BrepFaceId(Array.FindIndex(faces, face => face.SurfaceLabel is SphereFaceLabel));
        var upperRims = shell.GetFaceEdgeIds(zone).Select(shell.GetEdge).Where(edge => edge.StartVertex == edge.EndVertex)
            .Select(edge => frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Evaluate(.34)))).OrderBy(point => point.Z).ToArray();
        await Assert.That(upperRims.Length).IsEqualTo(2);
        await Assert.That(upperRims[0].Z).IsEqualTo(10d).Within(1e-8);
        await Assert.That(upperRims[1].Z).IsEqualTo(13d).Within(1e-8);
        await Assert.That(double.Hypot(upperRims[1].X, upperRims[1].Y)).IsEqualTo(4d).Within(1e-8);

        double[] fractions = [.23, .68];
        foreach (var face in faces)
        {
            var uses = shell.GetLoop(face.Loops[0]).Edges.ToArray();
            await Assert.That(uses.Length).IsEqualTo(4);
            await Assert.That(uses[1].Edge).IsEqualTo(uses[3].Edge);
            await Assert.That(uses[1].IsReversed).IsEqualTo(!uses[3].IsReversed);
            foreach (var use in uses)
            {
                var edge = shell.GetEdge(use.Edge);
                foreach (var fraction in fractions)
                {
                    var parameter = edge.Interval.Evaluate(fraction);
                    var uv = use.ParameterCurve.Evaluate(parameter);
                    var gap = face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(edge.Curve.Evaluate(parameter)).Length;
                    await Assert.That(gap).IsLessThan(1e-8);
                }
            }
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_the_cylindrical_bridge_and_trace_both_sets_of_rims_and_seams(bool reversed)
    {
        var (source, dome, bottom, flank, round) = CreateCapsule();
        var frame = Frame3d.Identity;
        if (reversed)
        {
            await Assert.That(Frame3d.TryCreate(new(7, -6, 9), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
            source = source.Transform(Transform3d.FromFrame(frame));
        }
        var bottomRim = SharedEdge(source, bottom, round);
        var shoulder = SharedEdge(source, round, flank);
        var equator = SharedEdge(source, flank, dome);
        var roundSeam = Seam(source, round);
        var flankSeam = Seam(source, flank);
        var domeSeam = Seam(source, dome);
        BrepFaceId[] openings = reversed ? [bottom, dome] : [dome, bottom];
        var input = BrepConverter.ToRecordWithRadialUses(source);
        var result = BrepOperations.ShellWithHistory(input, -1, openings);
        result.History.ValidateCounts(new(result.Body.Faces.Length, result.Body.Edges.Length),
            [new(input.Faces.Length, input.Edges.Length)]);
        await Assert.That(JsonSerializer.Serialize(result.Body))
            .IsEqualTo(JsonSerializer.Serialize(BrepOperations.Shell(input, -1, openings)));

        var shell = BrepConverter.ToKernel(result.Body);
        var outerRound = FindFace(label => label is TorusFaceLabel torus && Math.Abs(torus.MinorRadius - 2) < 1e-8);
        var innerRound = FindFace(label => label is TorusFaceLabel torus && Math.Abs(torus.MinorRadius - 1) < 1e-8);
        var outerWall = FindFace(label => label is CylinderFaceLabel cylinder && Math.Abs(cylinder.Radius - 5) < 1e-8);
        var innerWall = FindFace(label => label is CylinderFaceLabel cylinder && Math.Abs(cylinder.Radius - 4) < 1e-8);
        var bridge = FindFace(label => label is CylinderFaceLabel cylinder && Math.Abs(cylinder.Radius - 3) < 1e-8);
        var zone = FindFace(label => label is SphereFaceLabel);
        (BrepFaceId Face, BrepHistoryFaceOrigin Origin, BrepHistoryChange Change)[] expectedFaces =
        [
            (outerRound, BrepHistoryFaceOrigin.Face(0, round.Index), BrepHistoryChange.Kept),
            (outerWall, BrepHistoryFaceOrigin.Face(0, flank.Index), BrepHistoryChange.Kept),
            (zone, BrepHistoryFaceOrigin.Face(0, dome.Index), BrepHistoryChange.Kept),
            (innerWall, BrepHistoryFaceOrigin.Offset(0, flank.Index), BrepHistoryChange.Generated),
            (innerRound, BrepHistoryFaceOrigin.Offset(0, round.Index), BrepHistoryChange.Generated),
            (bridge, BrepHistoryFaceOrigin.Edge(0, bottomRim.Index), BrepHistoryChange.Generated),
        ];
        foreach (var (face, origin, change) in expectedFaces)
        {
            var history = result.History.Faces[face.Index];
            await Assert.That(history.Origins.Single()).IsEqualTo(origin);
            await Assert.That(history.Change).IsEqualTo(change);
        }

        (BrepFaceId First, BrepFaceId Second, BrepEdgeId Origin)[] expectedRims =
        [
            (bridge, outerRound, bottomRim), (outerRound, outerWall, shoulder), (outerWall, zone, equator),
            (zone, innerWall, equator), (innerWall, innerRound, shoulder), (innerRound, bridge, bottomRim),
        ];
        foreach (var (first, second, origin) in expectedRims)
        {
            var edge = SharedEdge(shell, first, second);
            await Assert.That(result.History.Edges[edge.Index].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, origin.Index));
        }
        (BrepFaceId Face, BrepEdgeId Origin)[] expectedSeams =
        [
            (outerRound, roundSeam), (outerWall, flankSeam), (zone, domeSeam), (innerWall, flankSeam), (innerRound, roundSeam),
        ];
        foreach (var (face, origin) in expectedSeams)
        {
            var edge = Seam(shell, face);
            await Assert.That(result.History.Edges[edge.Index].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, origin.Index));
        }
        await Assert.That(result.History.Edges[Seam(shell, bridge).Index].Origins.IsEmpty).IsTrue();
        await Assert.That(result.History.Edges.Count(edge => edge.Origins.IsEmpty)).IsEqualTo(1);

        // The dome seam has the same edge origin, but its upper end is the crossing at z=13.
        // The operand seam ends at the pole at z=15.
        await Assert.That(UpperEnd(source, domeSeam)).IsEqualTo(15d).Within(1e-8);
        await Assert.That(UpperEnd(shell, Seam(shell, zone))).IsEqualTo(13d).Within(1e-8);

        BrepFaceId FindFace(Func<IBrepFaceLabel?, bool> predicate) => new(Enumerable.Range(0, shell.Faces.Length)
            .Single(index => predicate(shell.GetFace(new(index)).SurfaceLabel)));

        double UpperEnd(Brep body, BrepEdgeId id)
        {
            var edge = body.GetEdge(id);
            var first = frame.ToLocal(body.GetVertex(edge.StartVertex!.Value).Point).Z;
            var last = frame.ToLocal(body.GetVertex(edge.EndVertex!.Value).Point).Z;
            return Math.Max(first, last);
        }

        static BrepEdgeId SharedEdge(Brep body, BrepFaceId first, BrepFaceId second) =>
            body.GetFaceEdgeIds(first).Single(edge => body.GetRadialEdgeUses(edge).ToArray().Any(use => use.Face == second));

        static BrepEdgeId Seam(Brep body, BrepFaceId face) =>
            body.GetFaceEdgeIds(face).Single(edge => body.GetRadialEdgeUses(edge).ToArray().All(use => use.Face == face));
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_require_both_openings(bool domeOnly)
    {
        var (source, dome, bottom, _, _) = CreateCapsule();
        var input = BrepConverter.ToRecordWithRadialUses(source);
        await Assert.That(() => BrepOperations.Shell(input, -1, [domeOnly ? dome : bottom])).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_refuse_when_the_inner_bottom_round_collapses()
    {
        var (source, dome, bottom, _, _) = CreateCapsule();
        var input = BrepConverter.ToRecordWithRadialUses(source);
        await Assert.That(() => BrepOperations.Shell(input, -2, [dome, bottom])).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_refuse_mass_attributed_bottom_disk_without_a_face_copy()
    {
        var (source, dome, bottom, _, _) = CreateCapsule();
        var input = BrepConverter.ToRecordWithRadialUses(source.WithFaceMassAttribute(bottom, new(1, .1)));
        await Assert.That(() => BrepOperations.Shell(input, -1, [dome, bottom])).Throws<NotSupportedException>();
    }

    private static (Brep Body, BrepFaceId Dome, BrepFaceId Bottom, BrepFaceId Flank, BrepFaceId Round) CreateCapsule()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 10);
        var rim = cylinder.GetFaceEdgeIds(new(1)).Single();
        if (!ExactRoundBuilder.TryInsertCircularRound(cylinder, rim, 2, out var rounded, out _))
            throw new InvalidOperationException("The test cylinder could not be rounded at its bottom rim.");

        var hemisphericalCap = BrepPrimitives.CreateSphericalCapCell(Frame3d.Identity.Translate(new(0, 0, 10)), 5, 0, Brep.DefaultTolerance);
        var keep = Enumerable.Repeat(true, rounded.Faces.Length).ToArray();
        keep[2] = false;
        var stock = BrepStitcher.KeepFaces(rounded, keep);
        var dome = BrepStitcher.KeepFaces(hemisphericalCap,
            hemisphericalCap.Faces.ToArray().Select(face => face.SurfaceLabel is SphereFaceLabel).ToArray());
        var (joined, _) = BrepStitcher.StitchAtTolerance(BrepStitcher.Gather([stock, dome]), Brep.DefaultTolerance);

        var center = new Point3d(0, 0, 5);
        var faceIds = Enumerable.Range(0, joined.Faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        var outside = Array.ConvertAll(faceIds, id =>
        {
            if (!joined.TryGetFaceInteriorPoint(id, out var sample) ||
                !joined.GetFace(id).Surface.TryEvaluateNormal(sample.SurfaceParameters.X, sample.SurfaceParameters.Y, out var normal))
                throw new InvalidOperationException("The capsule test fixture has no regular face sample.");
            return new BrepFaceUse(id, normal.Dot(sample.Point.OffsetFrom(center)) < 0);
        });
        var inside = Array.ConvertAll(outside, use => use with { IsReversed = !use.IsReversed });
        var body = new Brep(joined.Vertices.ToArray(), joined.Edges.ToArray(), joined.Loops.ToArray(), joined.Faces.ToArray(),
            [new(new(0), outside), new(new(1), inside)], [new(true, [new(0)]), new(false, [new(1)])])
            .MatchSewnTrimIntervals(0, CancellationToken.None, makePortable: true);
        return (body, faceIds.Single(id => body.GetFace(id).SurfaceLabel is SphereFaceLabel),
            faceIds.Single(id => body.GetFace(id).SurfaceLabel is null),
            faceIds.Single(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel),
            faceIds.Single(id => body.GetFace(id).SurfaceLabel is TorusFaceLabel));
    }
}
