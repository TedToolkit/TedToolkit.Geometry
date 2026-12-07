using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class RingFilletRemovalTests
{
    private const double Tolerance = 4e-6;

    [Test]
    [Arguments("boss", false)]
    [Arguments("boss-copy", true)]
    [Arguments("sphere", false)]
    [Arguments("torus", false)]
    public async Task Should_remove_a_ring_and_restore_its_shared_circular_edge(string fixture, bool rotated)
    {
        var observations = await SolidCoreReference.ReadObservations("ring_removal", "TEDTOOLKIT_RING_REMOVAL_SOLIDCORE_REFERENCE");
        var model = fixture == "boss-copy" ? "boss" : fixture;
        var sourcePath = Path.Combine(AppContext.BaseDirectory, "Reference", $"wr605-{model}-source.stp");
        var input = ReadSolid(await File.ReadAllTextAsync(sourcePath));
        var frame = Frame3d.Identity;
        if (rotated)
            await Assert.That(Frame3d.TryCreate(new(5, -2, 7), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var body = BrepConverter.ToKernel(input, validateTopology: true).Transform(Transform3d.FromFrame(frame));
        if (fixture == "boss-copy")
            body = body.Copy();
        await CheckAgainst(body, observations[$"{fixture}-source"], observations[$"{fixture}-source-vertices"], frame, .003);
        var face = new BrepFaceId(model == "sphere" ? 1 : 0);
        await Assert.That(ExactRoundBuilder.TryRemoveRound(body, face, out var restored, out var sharp, Tolerance)).IsTrue();
        var result = restored!;
        var record = await CheckAgainst(result, observations[fixture], observations[$"{fixture}-vertices"], frame, 2e-7);
        var center = model switch
        {
            "boss" => new Point3d(30, 20, 10),
            "sphere" => new Point3d(0, 0, 6),
            _ => default,
        };
        var radius = model == "boss" ? 10d : model == "sphere" ? 4d : 8d;
        await CheckRim(result, sharp, frame, center, radius, radius);
        var (area, volume, euler) = model switch
        {
            "boss" => (6800 + 200 * Math.PI, 24000 + 1000 * Math.PI, 2),
            "sphere" => (84 * Math.PI, 340 * Math.PI / 3, 2),
            _ => (24 * Math.PI * Math.PI + 48 * Math.PI, 24 * Math.PI * Math.PI, 0),
        };
        await CheckMeasuresMeshAndExchange(record, observations[$"{fixture}-mesh"], area, volume, euler);
        await Assert.That(body.Faces.Length).IsEqualTo((int)observations[$"{fixture}-source"][2]);
    }

    [Test]
    [Arguments("elliptic-boss", false)]
    [Arguments("elliptic-boss", true)]
    [Arguments("inclined-elliptic-boss", false)]
    [Arguments("spline-boss", false)]
    public async Task Should_remove_a_round_between_a_plane_and_a_spline_extrusion(string fixture, bool clipped)
    {
        var inclined = fixture == "inclined-elliptic-boss";
        var polynomial = fixture == "spline-boss";
        var observations = await SolidCoreReference.ReadObservations("ring_removal", "TEDTOOLKIT_RING_REMOVAL_SOLIDCORE_REFERENCE");
        var sourcePath = Path.Combine(AppContext.BaseDirectory, "Reference", $"wr605-{fixture}-source.stp");
        var body = BrepConverter.ToKernel(ReadSolid(await File.ReadAllTextAsync(sourcePath)), validateTopology: true);
        var frame = Frame3d.Identity;
        if (clipped)
        {
            body = CropWallToItsExistingRim(body);
            await Assert.That(Frame3d.TryCreate(new(-3, 7, 4), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
            body = body.Transform(Transform3d.FromFrame(frame));
        }
        await CheckAgainst(body, observations[$"{fixture}-source"], observations[$"{fixture}-source-vertices"], frame, .003);
        var face = new BrepFaceId(inclined ? 0 : 2);
        await Assert.That(ExactRoundBuilder.TryRemoveRound(body, face, out var restored, out var sharp, 8e-5)).IsTrue();
        var result = restored!;
        var record = await CheckAgainst(result, observations[fixture], observations[$"{fixture}-vertices"], frame,
            inclined ? 2e-5 : 2e-7);
        var slope = inclined ? .2 : 0;
        await CheckRim(result, sharp, frame, new(10, 8, 4), 4, 2, slope, polynomial);
        var plateScale = double.Hypot(1, slope);
        var (perimeter, profileArea) = polynomial ? MeasureSplineProfile() : (EllipsePerimeter(), 8 * Math.PI);
        var area = 640 * plateScale + 288 + 5 * perimeter + profileArea * (1 - plateScale);
        await CheckMeasuresMeshAndExchange(record, observations[$"{fixture}-mesh"], area, 1280 + 5 * profileArea, 2);
        await Assert.That(body.Faces.Length).IsEqualTo((int)observations[$"{fixture}-source"][2]);
    }

    [Test]
    public async Task Should_preserve_a_cylinder_when_its_wall_is_selected()
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 20);
        var wall = new BrepFaceId(Array.FindIndex(body.Faces.ToArray(), face => face.SurfaceLabel is CylinderFaceLabel));
        await Assert.That(wall.Index).IsGreaterThanOrEqualTo(0);
        await Assert.That(ExactRoundBuilder.TryRemoveRound(body, wall, out var result, out _)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(body.IsManifoldSolid).IsTrue();
    }

    internal static BrepRecord ReadSolid(string text)
    {
        var part = StepPart21.Parse(text);
        var representation = part.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
        var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
        var solid = part.Entities.Values.Single(entity => entity.Name == "MANIFOLD_SOLID_BREP").Id;
        var record = new StepGeometryReader(part, context).ReadSolid(solid);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    private static async Task<BrepRecord> CheckAgainst(Brep body, double[] expected, double[] coordinates, Frame3d frame,
        double measureTolerance)
    {
        await Assert.That(body.IsManifoldSolid).IsTrue();
        double[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(counts.SequenceEqual(expected[..4])).IsTrue();
        var vertices = body.Vertices.ToArray();
        foreach (var xyz in coordinates.Chunk(3))
        {
            var point = frame.ToWorld(new Point3d(xyz[0], xyz[1], xyz[2]));
            await Close(vertices.Min(vertex => vertex.Point.OffsetFrom(point).Length), 0, Tolerance);
        }
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var measures = BrepOperations.Measure(record, 1e-10);
        await Close(measures.SurfaceArea, expected[4], measureTolerance);
        await Close(measures.Volume, expected[5], measureTolerance);
        return record;
    }

    private static Brep CropWallToItsExistingRim(Brep body)
    {
        var faces = body.Faces.ToArray();
        var wall = faces[0];
        var rim = body.GetLoop(wall.Loops[0]).Edges[0].ParameterCurve;
        var cutoff = Math.Min(rim.Evaluate(rim.DomainStart).Y, rim.Evaluate(rim.DomainEnd).Y) - 1e-10;
        var original = wall.Surface.ActiveSurfaceBounds;
        var domain = new Bounds2d(original.U, new(cutoff, original.V.Max));
        faces[0] = new(wall.NurbsForm, wall.Loops.ToArray(), wall.FirstSideIsReversed, wall.MassAttribute, domain, wall.SurfaceLabel);
        return new(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), faces,
            body.Shells.ToArray(), body.Regions.ToArray());
    }

    private static double EllipsePerimeter()
    {
        var length = 0d;
        foreach (var node in GaussLegendreRule.GetNodes(32))
        {
            var sample = node.MapTo(0, Math.PI / 2);
            var (sin, cos) = Math.SinCos(sample.Location);
            length += sample.Weight * double.Hypot(4 * sin, 2 * cos);
        }
        return 4 * length;
    }

    private static (double Perimeter, double Area) MeasureSplineProfile()
    {
        var length = 0d;
        var flux = 0d;
        foreach (var node in GaussLegendreRule.GetNodes(32))
        {
            var sample = node.MapTo(0, 1);
            var t = sample.Location;
            var q = 1 - t;
            var (x, y) = SplineQuadrant(t);
            var dx = -9.6 * q * t - 7.2 * t * t;
            var dy = 3.6 * q * q + 4.8 * q * t;
            flux += sample.Weight * (x * dy - y * dx);
            length += sample.Weight * double.Hypot(dx, dy);
        }
        return (4 * length, 2 * flux);
    }

    private static (double X, double Y) SplineQuadrant(double t)
    {
        var q = 1 - t;
        return (4 * q * q * q + 12 * q * q * t + 7.2 * q * t * t,
            3.6 * q * q * t + 6 * q * t * t + 2 * t * t * t);
    }

    private static double SplineOrdinate(double x)
    {
        if (x >= 4 - 1e-14)
            return 0;
        var lo = 0d;
        var hi = 1d;
        for (var i = 0; i < 52; i++)
        {
            var mid = (lo + hi) / 2;
            if (SplineQuadrant(mid).X > x)
                lo = mid;
            else
                hi = mid;
        }
        return SplineQuadrant((lo + hi) / 2).Y;
    }

    private static async Task CheckMeasuresMeshAndExchange(BrepRecord record, double[] expected, double area, double volume, int euler)
    {
        var measures = BrepOperations.Measure(record, 1e-10);
        await Close(measures.SurfaceArea, area, 2e-7);
        await Close(measures.Volume, volume, 2e-7);
        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.01) { RefineSurfaceInterior = true });
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measured.OpenEdges, measured.InvalidEdges, measured.Euler)).IsEqualTo((0, 0, euler));
        await Assert.That(expected[2..5].SequenceEqual([0d, 0d, euler])).IsTrue();
        await Close(measured.Area, expected[5], 1.6);
        await Close(measured.Volume, expected[6], 1.6);
        var exported = StepPartWriter.Write([new(record, DistanceUncertaintyMillimeters: Tolerance)]);
        var reread = ReadSolid(exported.Text);
        await Assert.That(BrepConverter.ToKernel(reread, validateTopology: true).IsManifoldSolid).IsTrue();
        await Close(BrepOperations.Measure(reread, 1e-10).Volume, volume, 2e-7);
    }

    private static async Task CheckRim(Brep body, BrepEdgeId id, Frame3d frame, Point3d center, double radiusX, double radiusY,
        double slope = 0, bool polynomial = false)
    {
        var edge = body.GetEdge(id);
        await Assert.That(edge.StartVertex.HasValue && edge.StartVertex == edge.EndVertex).IsTrue();
        var sides = body.Faces.ToArray().SelectMany(face => face.Loops.ToArray().SelectMany(loop =>
            body.GetLoop(loop).Edges.ToArray().Where(use => use.Edge == id).Select(use => (face, use)))).ToArray();
        await Assert.That(sides.Length).IsEqualTo(2);
        foreach (var fraction in new[] { 0d, .13, .27, .41, .53, .69, .87, 1d })
        {
            var point = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
            var local = frame.ToLocal(point).OffsetFrom(center);
            await Close(local.Z, slope * local.X, 2e-8);
            if (polynomial)
                await Close(Math.Abs(local.Y), SplineOrdinate(Math.Abs(local.X)), 2e-8);
            else
                await Close(double.Hypot(local.X / radiusX, local.Y / radiusY), 1, 2e-9);
            foreach (var (face, use) in sides)
            {
                var parameter = new ParameterInterval(use.ParameterCurve.DomainStart, use.ParameterCurve.DomainEnd);
                var uv = use.ParameterCurve.Evaluate(parameter.Evaluate(fraction));
                await Close(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length, 0, Tolerance);
            }
        }
    }

    private static async Task Close(double value, double expected, double tolerance) =>
        await Assert.That(Math.Abs(value - expected)).IsLessThanOrEqualTo(tolerance);
}
