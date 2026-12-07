using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class TryInsertOpenRoundsTests
{
    /// <summary>Verifies the native output of a straight round across one or two authored coplanar seams.</summary>
    [Test]
    [Arguments("chain-support-seam", 1.2, false, false)]
    [Arguments("chain-opposed-support-chart", 1.2, false, true)]
    [Arguments("chain-both-support-seams", 1.2, true, false)]
    [Arguments("chain-skew-support-seam", 2d, false, false)]
    public async Task Should_join_the_round_across_coplanar_support_divisions(string key, double endX, bool splitWall, bool swapTop)
    {
        const double startX = 1.2;
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var top = CliffRolloverRailTests.FindTopUse(box, 0).Face;
        var upperCut = new LineSegment3d(new(startX, 0, 1), new(endX, 2, 1));
        var split = box.SplitFaceByCurves(top, [upperCut]) ?? throw new InvalidOperationException("The top needs two coplanar faces.");
        var source = split.Body;
        if (swapTop)
        {
            var opposite = split.Regions.Single(region => region.Face != top).Face;
            source = BrepStitcher.FlipFaces(source, [opposite]);
        }
        if (splitWall)
        {
            var wall = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
                .Single(id => source.GetFace(id).Surface.ControlPoints.ToArray().All(p => p.Y == 0));
            var lowerCut = new LineSegment3d(new(startX, 0, 0), new(startX, 0, 1));
            source = (source.SplitFaceByCurves(wall, [lowerCut]) ??
                throw new InvalidOperationException("The wall needs two coplanar faces.")).Body;
        }
        var a = FindEdge(source, new(.6, 0, 1));
        var b = FindEdge(source, new(2.1, 0, 1));
        BrepEdgeId[] picked = swapTop ? [b, a] : [a, b];
        var native = await ReadReference(key);
        var upperProbe = upperCut.Evaluate((2 + Radius) / 4);
        var lowerProbe = new Point3d(startX, 0, (1 - Radius) / 2);
        await Assert.That(HasBoundary(source, upperProbe)).IsTrue();
        if (splitWall)
            await Assert.That(HasBoundary(source, lowerProbe)).IsTrue();
        var oldA = source.GetEdge(a);
        var oldB = source.GetEdge(b);

        var built = ExactRoundBuilder.TryInsertOpenRounds(source, picked, Radius, out var result, out var faces);

        await Assert.That(built).IsEqualTo(native[0] == 1);
        var body = result!;
        await Assert.That(faces.Count).IsEqualTo(2);
        await Assert.That(faces[0]).IsEqualTo(faces[1]);
        var rail = FindEdge(body, new(1.5, Radius, 1));
        await Assert.That(body.GetRadialEdgeUses(rail).ToArray().Any(use => use.Face == faces[0])).IsTrue();
        var diagonal = Radius / Math.Sqrt(2);
        var rib = new Point3d(startX, Radius - diagonal, 1 - Radius + diagonal);
        await Assert.That(HasBoundary(body, rib)).IsEqualTo(native[7] == 1);
        await Assert.That(HasBoundary(body, upperProbe)).IsEqualTo(native[9] == 1);
        if (splitWall)
            await Assert.That(HasBoundary(body, lowerProbe)).IsEqualTo(native[10] == 1);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[6] == 1);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[4]).Within(5 * Tolerance);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native[5]).Within(5 * Tolerance);
        await Assert.That(source.GetEdge(a)).IsEqualTo(oldA);
        await Assert.That(source.GetEdge(b)).IsEqualTo(oldB);
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(6d).Within(Tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);

        static bool HasBoundary(Brep model, Point3d witness) =>
            Enumerable.Range(0, model.Edges.Length).Any(i => model.ClosestPointOnEdge(new(i), witness, Tolerance) is { Distance: <= Tolerance });
    }
}
