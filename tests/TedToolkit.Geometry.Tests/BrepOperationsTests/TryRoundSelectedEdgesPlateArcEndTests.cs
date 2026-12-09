// Adapts the plate rows of solidcore-ops/tests/issue_3045_round_at_plate_arc_end.rs.
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesPlateArcEndTests
{
    private const double Radius = 10;
    private const double WallRadius = 16.25;
    private const double Height = 8;
    private const double CapTolerance = 2e-5;
    private const double ReducedBodyTolerance = 5e-6;
    private static readonly Point3d WallCenter = new(93.75, 15, 0);

    /// <summary>Rounds the complete axial plate corner with the same material and contacts on both held carrier representations.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public Task Should_round_the_convex_plate_arc_end(bool labelWall) =>
        CheckConvexRound(1, Radius, labelWall, checkZones: true);

    /// <summary>Matches the analytic round at each native radius on the unlabelled and named cylinder carriers.</summary>
    [Test]
    [Arguments(1d, 3d, false)]
    [Arguments(1d, 3d, true)]
    [Arguments(1d, 6d, false)]
    [Arguments(1d, 6d, true)]
    [Arguments(1d, 6.25d, false)]
    [Arguments(1d, 6.25d, true)]
    [Arguments(1d, 6.3d, false)]
    [Arguments(1d, 6.3d, true)]
    [Arguments(1d, 6.5d, false)]
    [Arguments(1d, 6.5d, true)]
    [Arguments(1d, 7d, false)]
    [Arguments(1d, 7d, true)]
    // Scale-one R10 is covered by the two tolerance cases above.
    [Arguments(1d, 11.8d, false)]
    [Arguments(1d, 11.8d, true)]
    [Arguments(1d, 11.9d, false)]
    [Arguments(1d, 11.9d, true)]
    [Arguments(1d, 12d, false)]
    [Arguments(1d, 12d, true)]
    [Arguments(2d, 6d, false)]
    [Arguments(2d, 6d, true)]
    [Arguments(2d, 12.5d, false)]
    [Arguments(2d, 12.5d, true)]
    [Arguments(2d, 13d, false)]
    [Arguments(2d, 13d, true)]
    [Arguments(2d, 20d, false)]
    [Arguments(2d, 20d, true)]
    public Task Should_match_the_native_plate_arc_end_radius_family(double scale, double radius, bool labelWall) =>
        CheckConvexRound(scale, radius, labelWall);

    private static async Task CheckConvexRound(double scale, double radius, bool labelWall, bool checkZones = false)
    {
        var (record, guide) = CreatePlate(labelWall, authorCapTolerance: checkZones && labelWall, scale: scale);
        if (checkZones && !labelWall)
            record = record with { Tolerance = ReducedBodyTolerance };
        var source = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var snapshot = JsonSerializer.Serialize(record);

        var accepted = BrepOperations.TryRoundSelectedEdges(record, [new(guide, radius)], out var rounded, out var made);
        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(1);
        var portable = rounded ?? throw new InvalidOperationException("The selected round did not return a body.");
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(ExpectedVolume(scale, radius)).Within(1e-6);
        await Assert.That(FindCornerGuides(result, scale).Length).IsEqualTo(0);

        var label = (CylinderFaceLabel)result.GetFace(made[0]).SurfaceLabel!;
        await Assert.That(label.Radius).IsEqualTo(radius).Within(1e-9);
        await Assert.That(label.Frame.Origin.X).IsEqualTo(RoundCenterX(scale, radius)).Within(1e-9);
        await Assert.That(label.Frame.Origin.Y).IsEqualTo(radius).Within(1e-9);
        await Assert.That(Math.Abs(label.Frame.ZAxis.Z)).IsEqualTo(1).Within(1e-12);
        await Assert.That(IsCylinder(result.GetFace(made[0]), radius)).IsTrue();
        var retained = result.Faces.ToArray().Single(face => IsCylinder(face, WallRadius * scale));
        await Assert.That(retained.SurfaceLabel is CylinderFaceLabel).IsEqualTo(labelWall);
        if (checkZones && labelWall)
        {
            var originalCap = FindBottomCap(source);
            var movedCap = FindBottomCap(result);
            await Assert.That(source.GetFace(originalCap).Tolerance).IsEqualTo(CapTolerance);
            await Assert.That(result.GetFace(movedCap).Tolerance).IsEqualTo(CapTolerance);
            var sharedRibs = result.GetFaceEdgeIds(movedCap).Intersect(result.GetFaceEdgeIds(made[0])).Count();
            await Assert.That(sharedRibs).IsEqualTo(1);
        }
        else if (checkZones)
        {
            await Assert.That(source.Tolerance).IsEqualTo(ReducedBodyTolerance);
            await Assert.That(portable.Tolerance.GetValueOrDefault()).IsEqualTo(ReducedBodyTolerance);
            await Assert.That(result.Tolerance).IsEqualTo(ReducedBodyTolerance);
        }
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(snapshot);
    }

    /// <summary>Refuses a radius with no real internal plane/cylinder contact and returns no partial edit.</summary>
    [Test]
    public async Task Should_refuse_a_radius_with_no_internal_contact()
    {
        var (record, guide) = CreatePlate(labelWall: true);
        var snapshot = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var accepted = BrepOperations.TryRoundSelectedEdges(record, [new(guide, 16)], out var rounded, out var made);
        await Assert.That(accepted).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(made.Length).IsEqualTo(0);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(snapshot);
    }

    /// <summary>Rejects the same axial plane and cylinder arrangement when both material-side crossings describe a concave corner.</summary>
    [Test]
    public async Task Should_decline_the_concave_ruling_in_the_convex_insert_route()
    {
        var (record, guide) = CreatePlate(labelWall: true, concave: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        var region = body.Regions.ToArray().Single(region => !region.IsVoid && !region.IsExterior);
        var sides = region.Shells.ToArray().SelectMany(id => body.GetShell(id).Faces.ToArray()).ToDictionary(side => side.Face);
        var uses = body.GetRadialEdgeUses(guide).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        var at = body.GetEdge(guide).Interval.Midpoint;
        var readA = body.TryGetEdgeUseBinormal(uses[0], at, Outward(uses[0]), out var a);
        var readB = body.TryGetEdgeUseBinormal(uses[1], at, Outward(uses[1]), out var b);
        await Assert.That(readA && readB).IsTrue();
        await Assert.That(a.Binormal.Dot(b.FaceNormal)).IsEqualTo(5d / 13).Within(1e-8);
        await Assert.That(b.Binormal.Dot(a.FaceNormal)).IsEqualTo(5d / 13).Within(1e-8);

        var accepted = body.TryRoundSelectedCylinderRulingEdge(new(guide, Radius), 1e-8, default, out var rounded, out _);
        await Assert.That(accepted).IsFalse();
        await Assert.That(rounded).IsNull();

        BrepFaceUse Outward(BrepEdgeUseReference use)
        {
            var side = sides[use.Face];
            return side with { IsReversed = !side.IsReversed };
        }
    }

    private static (BrepRecord Record, BrepEdgeId Guide) CreatePlate(bool labelWall, bool authorCapTolerance = false,
        bool concave = false, double scale = 1)
    {
        var centerX = (concave ? 106.25 : WallCenter.X) * scale;
        var wallRadius = WallRadius * scale;
        var end = 100 * scale;
        var width = 30 * scale;
        var frame = Frame3d.Identity.Translate(new(centerX, WallCenter.Y * scale, WallCenter.Z));
        var circle = new Circle3d(frame, wallRadius);
        var half = concave ? Math.Acos((end - centerX) / wallRadius) : Math.Asin(WallCenter.Y / WallRadius);
        var stock = BrepPrimitives.CreateLinearSweep(
            [
                new LineSegment3d(default, new(end, 0, 0)).ToBSplineCurve(),
                new CircularArc3d(circle, -half, half).ToBSplineCurve(),
                new LineSegment3d(new(end, width, 0), new(0, width, 0)).ToBSplineCurve(),
                new LineSegment3d(new(0, width, 0), default).ToBSplineCurve()
            ], new(0, 0, 1), Height * scale);
        var guide = FindCornerGuides(stock, scale).Single();
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        if (authorCapTolerance)
        {
            var cap = FindBottomCap(stock).Index;
            record = record with { Faces = record.Faces.SetItem(cap, record.Faces[cap] with { Tolerance = CapTolerance }) };
        }
        if (!labelWall)
            return (record, guide);
        var wall = Enumerable.Range(0, stock.Faces.Length).Single(i => IsCylinder(stock.GetFace(new(i)), wallRadius));
        var labelled = record.Faces[wall] with { SurfaceLabel = SurfaceConverter.ToRecord(new CylinderSurface3d(frame, wallRadius)) };
        return (record with { Faces = record.Faces.SetItem(wall, labelled) }, guide);
    }

    private static bool IsCylinder(BrepFace face, double radius) =>
        face.Surface.TryRecognizeAnalyticSupport(0, out var evidence) &&
        evidence is { IsCertified: true, Support: CylinderSurface3d cylinder } && Math.Abs(cylinder.Radius - radius) < 1e-8;

    private static BrepFaceId FindBottomCap(Brep body) => new(Enumerable.Range(0, body.Faces.Length)
        .Single(i => body.GetFace(new(i)).Surface.ControlPoints.ToArray().All(point => Math.Abs(point.Z) < 1e-9)));

    private static BrepEdgeId[] FindCornerGuides(Brep body, double scale) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Where(id =>
        {
            var edge = body.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max);
            var end = 100 * scale;
            return double.Hypot(a.X - end, a.Y) < 1e-9 && double.Hypot(b.X - end, b.Y) < 1e-9 &&
                Math.Abs(Math.Min(a.Z, b.Z)) < 1e-9 && Math.Abs(Math.Max(a.Z, b.Z) - Height * scale) < 1e-9;
        }).ToArray();

    private static double RoundCenterX(double scale, double radius) => WallCenter.X * scale +
        Math.Sqrt(Math.Pow(WallRadius * scale - radius, 2) - Math.Pow(WallCenter.Y * scale - radius, 2));

    private static double ExpectedVolume(double scale, double radius)
    {
        var centerX = WallCenter.X * scale;
        var centerY = WallCenter.Y * scale;
        var wallRadius = WallRadius * scale;
        var roundX = RoundCenterX(scale, radius);
        var turn = 2 * Math.Asin(WallCenter.Y / WallRadius);
        var contact = Math.Atan2(radius - centerY, roundX - centerX);
        var corner = Math.Atan2(-centerY, 100 * scale - centerX);
        var removed = Math.Abs(ArcArea(roundX, radius, radius, -Math.PI / 2, contact) +
            ArcArea(centerX, centerY, wallRadius, contact, corner));
        return Height * scale * (3000 * scale * scale + wallRadius * wallRadius / 2 * (turn - Math.Sin(turn)) - removed);

        static double ArcArea(double x, double y, double r, double a, double b) =>
            .5 * (r * r * (b - a) + x * r * (Math.Sin(b) - Math.Sin(a)) + y * r * (Math.Cos(a) - Math.Cos(b)));
    }
}
