using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class CircularOpeningRoundTests
{
    private const double Tolerance = 1e-6;

    /// <summary>Rounds the inside arc of a shelf joined to a cylinder and fits both radial end faces.</summary>
    [Test]
    [Arguments("cylinder-opening-round", .35, false, false)]
    [Arguments("cylinder-opening-round-large", .6, false, false)]
    [Arguments("cylinder-opening-round", .35, true, true)]
    public async Task Should_install_a_toroidal_round_on_the_inner_loop(string key, double radius, bool moveSeam, bool swapped)
    {
        var (body, wall) = TryMoveCylindricalBandSeamTests.CreateCylinderWithSectorFeature(outward: true);
        if (swapped)
            body = BrepStitcher.FlipFaces(body, [wall]);
        if (moveSeam)
        {
            await Assert.That(body.TryMoveCylindricalBandSeam(wall, new(0, -1, 0), out var shifted)).IsTrue();
            body = shifted;
        }
        var native = (await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];
        var guideLocation = AtMiddle(3, 3);
        var guide = FindEdges(body, guideLocation).Single();
        await Assert.That(body.GetFace(wall).Loops.Length).IsEqualTo(2);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native[8]).Within(Tolerance);
        await Assert.That(body.GetRadialEdgeUses(guide).ToArray().Single(use => use.Face == wall).LoopIndex).IsEqualTo(1);

        var built = ExactRoundBuilder.TryInsertOpenRound(body, guide, radius, out var result, out var round);

        await Assert.That(built).IsTrue();
        var rounded = result!;
        await Assert.That(rounded.GetFace(round).SurfaceLabel).IsTypeOf<TorusFaceLabel>();
        await Assert.That(rounded.CheckTopology()).IsEmpty();
        await Assert.That(rounded.IsManifoldSolid).IsEqualTo(native[5] == 1);
        await Assert.That(rounded.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(rounded.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(rounded.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(rounded.GetSurfaceArea(1e-8)).IsEqualTo(native[3]).Within(10 * Tolerance);
        await Assert.That(rounded.GetVolume(1e-8)).IsEqualTo(native[4]).Within(10 * Tolerance);
        await Assert.That(rounded.GetFace(wall).Loops.Length).IsEqualTo(2);
        await Assert.That(FindEdges(rounded, guideLocation)).IsEmpty();
        await Assert.That(FindEdges(body, guideLocation).Single()).IsEqualTo(guide);
        await CheckRail(AtMiddle(3, 3 + radius), (int)native[6]);
        await CheckRail(AtMiddle(3 + radius, 3), (int)native[7]);
        var section = 3 + radius - radius / Math.Sqrt(2);
        foreach (var point in new Point3d[] { new(0, section, section), new(-section, 0, section) })
        {
            var rib = FindEdges(rounded, point).Single();
            var cap = rounded.GetRadialEdgeUses(rib).ToArray().Single(use => use.Face != round).Face;
            var capDelta = rounded.GetFaceArea(cap, 1e-8) - body.GetFaceArea(cap, 1e-8);
            await Assert.That(capDelta).IsEqualTo(radius * radius * (1 - Math.PI / 4)).Within(Tolerance);
        }
        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.025)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);

        async Task CheckRail(Point3d point, int incidence)
        {
            var edge = FindEdges(rounded, point).Single();
            var radial = rounded.GetRadialEdgeUses(edge).ToArray();
            await Assert.That(radial.Length).IsEqualTo(incidence);
            await Assert.That(radial.Any(use => use.Face == round)).IsTrue();
            await Assert.That(rounded.GetEdgeSeamNormalAngle(edge) ?? double.PositiveInfinity).IsLessThan(1e-5);
        }
    }

    /// <summary>Continues a circular guide across the cylinder seam and restores the original round joint.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_retry_the_round_and_keep_the_native_joint_at_the_original_seam(bool selectBoth, bool swapped)
    {
        const double radius = .35;
        var (source, wall) = TryMoveCylindricalBandSeamTests.CreateCylinderWithSectorFeature(outward: true);
        var ruling = new Vector3d(-1, 1, 0);
        await Assert.That(source.TryMoveCylindricalBandSeam(wall, ruling, out var body)).IsTrue();
        if (swapped)
            body = BrepStitcher.FlipFaces(body, [wall]);
        var a = FindEdges(body, AtAngle(3, 110, 3)).Single();
        var b = FindEdges(body, AtAngle(3, 160, 3)).Single();
        await Assert.That(a == b).IsFalse();
        await Assert.That(body.PlanRoundChainSeamTurns([new(a, radius)])).IsEmpty();
        BrepEdgeId[] picks = selectBoth ? [b, a] : [a];
        var key = selectBoth ? "cylinder-opening-round-across-seam-both" : "cylinder-opening-round-across-seam";
        var native = (await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];

        Brep? rounded;
        IReadOnlyList<BrepFaceId> reports;
        bool built;
        if (selectBoth)
            built = ExactRoundBuilder.TryInsertOpenRounds(body, picks, radius, out rounded, out reports);
        else
        {
            built = ExactRoundBuilder.TryInsertOpenRound(body, a, radius, out rounded, out var face);
            reports = [face];
        }

        await Assert.That(built).IsTrue();
        var result = rounded!;
        await Assert.That(result.CheckTopology()).IsEmpty();
        await Assert.That(result.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(native[3]).Within(10 * Tolerance);
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(native[4]).Within(10 * Tolerance);
        await Assert.That(result.IsManifoldSolid).IsEqualTo(native[5] == 1);
        await Assert.That(reports.Count).IsEqualTo(picks.Length);
        var aRound = await CheckRail(AtAngle(3, 110, 3 + radius), (int)native[7]);
        var bRound = await CheckRail(AtAngle(3, 160, 3 + radius), (int)native[8]);
        await Assert.That(aRound == bRound).IsFalse();
        await Assert.That(reports[^1]).IsEqualTo(aRound);
        if (selectBoth)
            await Assert.That(reports[0]).IsEqualTo(bRound);
        await Assert.That(await CheckRail(AtAngle(3 + radius, 110, 3), (int)native[9])).IsEqualTo(aRound);
        await Assert.That(await CheckRail(AtAngle(3 + radius, 160, 3), (int)native[10])).IsEqualTo(bRound);
        var radialPosition = 3 + radius - radius / Math.Sqrt(2);
        var divider = FindEdges(result, AtAngle(radialPosition, 135, radialPosition)).Single();
        var adjoining = result.GetRadialEdgeUses(divider).ToArray();
        await Assert.That(adjoining.Any(use => use.Face == aRound)).IsTrue();
        await Assert.That(adjoining.Any(use => use.Face == bRound)).IsTrue();
        await Assert.That(HasWallSeam(.5)).IsEqualTo(native[11] == 1);
        await Assert.That(HasWallSeam(2)).IsEqualTo(native[12] == 1);
        await Assert.That(HasWallSeam(3.8)).IsEqualTo(native[13] == 1);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native[6]).Within(Tolerance);
        await Assert.That(FindEdges(body, AtAngle(3, 110, 3)).Single()).IsEqualTo(a);
        await Assert.That(FindEdges(body, AtAngle(3, 160, 3)).Single()).IsEqualTo(b);
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.025)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);

        async Task<BrepFaceId> CheckRail(Point3d point, int incidence)
        {
            var edge = FindEdges(result, point).Single();
            var uses = result.GetRadialEdgeUses(edge).ToArray();
            await Assert.That(uses.Length).IsEqualTo(incidence);
            var spatial = result.GetEdge(edge);
            foreach (var use in uses)
            {
                var face = result.GetFace(use.Face);
                var trim = result.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                foreach (var fraction in new[] { 0d, .27, .5, .83, 1d })
                {
                    var uv = trim.Evaluate(double.Lerp(trim.DomainStart, trim.DomainEnd, fraction));
                    var lifted = face.Surface.Evaluate(uv.X, uv.Y);
                    var pointOnEdge = spatial.Curve.Evaluate(spatial.Interval.Evaluate(fraction));
                    await Assert.That(lifted.OffsetFrom(pointOnEdge).Length).IsLessThan(Tolerance);
                }
            }
            await Assert.That(result.GetEdgeSeamNormalAngle(edge) ?? double.PositiveInfinity).IsLessThan(1e-5);
            return uses.Single(use => result.GetFace(use.Face).SurfaceLabel is TorusFaceLabel).Face;
        }

        bool HasWallSeam(double height) => FindEdges(result, AtAngle(3, 135, height)).Any(id =>
        {
            var uses = result.GetRadialEdgeUses(id);
            return uses.Length == 2 && uses[0].Face == wall && uses[1].Face == wall;
        });
    }

    private static Point3d AtMiddle(double radius, double height)
    {
        var coordinate = radius / Math.Sqrt(2);
        return new(-coordinate, coordinate, height);
    }

    private static Point3d AtAngle(double radius, double degrees, double height)
    {
        var (sin, cos) = Math.SinCos(degrees * Math.PI / 180);
        return new(radius * cos, radius * sin, height);
    }

    private static BrepEdgeId[] FindEdges(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Where(id => body.ClosestPointOnEdge(id, point, Tolerance) is { Distance: <= Tolerance }).ToArray();
}
