using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class RationalRoundSectionTests
{
    private const string Fixture = "rational_round_sections";
    private const string Reference = "TEDTOOLKIT_RATIONAL_ROUND_SECTIONS_REFERENCE";
    private const double PositionTolerance = 2e-8;

    [Test]
    [Arguments("sphere-cylinder")]
    [Arguments("sphere-cone")]
    [Arguments("cylinder-cone")]
    [Arguments("cone-cone")]
    public Task Should_construct_and_recertify_the_native_mixed_support_rounds(string name) =>
        CheckCases(name, 16, ExactRoundClass.NodalQuartic, closed: false);

    [Test]
    [Arguments("hyperbola", false)]
    [Arguments("parabola", false)]
    [Arguments("full-ellipse", true)]
    public Task Should_construct_and_recertify_the_native_conic_sections(string name, bool closed) =>
        CheckCases(name, 2, ExactRoundClass.Conic, closed);

    private static async Task CheckCases(string name, int count, ExactRoundClass kind, bool closed)
    {
        var native = await SolidCoreReference.ReadObservations(Fixture, Reference);
        for (var index = 0; index < count; index++)
        {
            var key = $"{name}-{index}";
            var row = native[key];
            var radius = row[3];
            var tolerance = row[4];
            var first = ReadSupport(row.AsSpan(5, 11));
            var second = ReadSupport(row.AsSpan(16, 11));
            var sections = row[27..].Chunk(12).Select(section => new NativeSection(Point(section), Point(section.AsSpan(3)),
                Point(section.AsSpan(6)), Point(section.AsSpan(9)))).ToArray();
            await Assert.That(sections.Length).IsEqualTo(5);

            foreach (var reverse in new[] { false, true })
            {
                var startPoint = reverse ? sections[^1].Center : sections[0].Center;
                var nextPoint = reverse ? sections[^2].Center : sections[1].Center;
                var start = Sample(startPoint) with { Derivative = nextPoint.OffsetFrom(startPoint) };
                var end = Sample(reverse ? sections[0].Center : sections[^1].Center);
                var built = ExactRoundBuilder.TryBuildExactRationalRound(first, second, start, Sample(sections[2].Center), end,
                    closed, radius, tolerance, allowNodal: true, out var patch);
                var observation = $"{key}, reversed spine {reverse}";
                await Assert.That(built).IsTrue().Because(observation);
                await Assert.That(patch!.Definition.Class).IsEqualTo(kind).Because(observation);
                await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(patch.Definition, patch.Surface)).IsTrue().Because(observation);
                var leader = (BSplineCurve)patch.Definition.Leader!;
                await Assert.That(leader.Degree).IsEqualTo(kind == ExactRoundClass.NodalQuartic ? 4 : 2);
                await Assert.That(leader.Evaluate(leader.DomainStart).OffsetFrom(start.Center).Length).IsLessThan(PositionTolerance);
                await Assert.That(leader.Evaluate(leader.DomainEnd).OffsetFrom(end.Center).Length).IsLessThan(PositionTolerance);

                var surface = patch.Surface;
                if (!reverse)
                {
                    var record = BrepConverter.ToRecordWithRadialUses(patch.ToBrep());
                    var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
                    var sheet = BrepConverter.ToKernel(reopened, validateTopology: true);
                    await Assert.That(sheet.Edges.Length).IsEqualTo(closed ? 3 : 4).Because(observation);
                    if (closed)
                        await Assert.That(Enumerable.Range(0, sheet.Edges.Length).Count(i => sheet.GetRadialEdgeUses(new(i)).Length == 2))
                            .IsEqualTo(1).Because(observation);
                    var face = sheet.GetFace(new(0));
                    await Assert.That(((ExactRoundFaceLabel)face.SurfaceLabel!).Class).IsEqualTo(kind);
                    surface = face.Surface;
                }

                foreach (var station in sections)
                {
                    var projected = leader.DropPoint(station.Center).Solution;
                    await Assert.That(projected?.Distance ?? double.PositiveInfinity).IsLessThan(PositionTolerance).Because(observation);
                    var u = projected!.Value.Parameters.Min;
                    var (v0, v1) = surface.DomainV;
                    await Assert.That(surface.Evaluate(u, v0).OffsetFrom(station.First).Length).IsLessThan(PositionTolerance).Because(observation);
                    await Assert.That(surface.Evaluate(u, v1).OffsetFrom(station.Second).Length).IsLessThan(PositionTolerance).Because(observation);
                    var across = surface.CreateIsoCurveAtU(u);
                    await Assert.That(across.DropPoint(station.ArcMiddle).Solution?.Distance ?? double.PositiveInfinity)
                        .IsLessThan(PositionTolerance).Because(observation);
                    await Assert.That(surface.Evaluate(u, v0 + (v1 - v0) * .37).OffsetFrom(station.Center).Length)
                        .IsEqualTo(radius).Within(PositionTolerance);
                }
            }
        }
    }

    private static ExactRoundContact ReadSupport(ReadOnlySpan<double> row)
    {
        var kind = (int)row[0] switch
        {
            0 => BlendSupportKind.Plane,
            1 => BlendSupportKind.Cylinder,
            2 => BlendSupportKind.Cone,
            3 => BlendSupportKind.Sphere,
            _ => throw new InvalidDataException("The native support kind is not recognized."),
        };
        var origin = Point(row[1..]);
        var axis = kind == BlendSupportKind.Sphere ? new Vector3d(0, 0, 1) : new(row[4], row[5], row[6]);
        var seed = Math.Abs(axis.X) < .9 ? new Vector3d(1, 0, 0) : new(0, 1, 0);
        var anchor = kind == BlendSupportKind.Cone ? origin.Along(axis, 1) : origin;
        if (!Frame3d.TryCreateFromStep(anchor, axis, seed, out var frame))
            throw new InvalidDataException("The native support has no frame.");
        if (kind == BlendSupportKind.Plane)
        {
            var plane = new PlanarSurface3d(anchor, frame.XAxis, frame.YAxis);
            return new(kind, plane.CreatePatch(new(-10, -10, 10, 10)), default, row[10]);
        }
        var inclination = row[8];
        IBrepFaceLabel label = kind switch
        {
            BlendSupportKind.Cylinder => new CylinderFaceLabel(frame, row[7]),
            BlendSupportKind.Cone => new ConeFaceLabel(frame, Math.Tan(inclination), inclination),
            _ => new SphereFaceLabel(frame, row[7]),
        };
        var v = kind switch
        {
            BlendSupportKind.Cylinder => new ParameterInterval(-3, 7),
            BlendSupportKind.Cone => new(0, 6),
            _ => new(-Math.PI / 3, Math.PI / 3),
        };
        var form = SurfaceSplineForm.Create(label, new Bounds2d(new(0, Math.Tau), v)).Spline;
        if (row[9] < 0)
            form = form.ReverseU();
        return new(kind, form, new(Math.PI, v.Evaluate(.5)), row[10]);
    }

    private static Point3d Point(ReadOnlySpan<double> row) => new(row[0], row[1], row[2]);

    private static RollingBallSpineSample Sample(Point3d point) => new(point, default, default, default, default, default);

    private readonly record struct NativeSection(Point3d Center, Point3d First, Point3d Second, Point3d ArcMiddle);
}
