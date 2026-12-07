using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class AxialSectionTests
{
    private const double Tolerance = 1e-8;
    private static readonly Vector3d Normal = new(0, 1, 0);

    [Test]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("sphere")]
    [Arguments("torus")]
    [Arguments("ring-torus")]
    [Arguments("miss")]
    public async Task Should_trim_exact_axial_meridians_like_solidcore(string name)
    {
        var native = await SolidCoreReference.ReadObservations("axial_section", "TEDTOOLKIT_AXIAL_SECTION_REFERENCE");
        var (surface, origin, cuts, contains) = ReadFixture(name);
        var plane = new Plane3d(origin, Normal);
        var record = SurfaceConverter.ToRecord(surface);
        await Assert.That(SurfaceOperations.IsAxialSectionPlane(record, plane, cuts, Tolerance)).IsTrue();
        await Assert.That(SurfaceOperations.TryGetAxialSection(record, plane, cuts, cuts, contains, out var portable, Tolerance)).IsTrue();
        await Assert.That(SurfaceIntersections.TryGetAxialSection(surface, plane, cuts, cuts, contains, out var actual, Tolerance)).IsTrue();
        var rows = native[name == "ring-torus" ? "torus" : name].Chunk(11).ToArray();
        await Assert.That(actual!.Length).IsEqualTo(rows.Length);
        await Assert.That(portable!.Length).IsEqualTo(rows.Length);
        for (var i = 0; i < rows.Length; i++)
        {
            var row = rows[i];
            var curve = actual[i];
            var output = portable[i];
            await Assert.That(output.GetType()).IsEqualTo(curve.GetType());
            await Assert.That(output.Evaluate(output.DomainStart).OffsetFrom(curve.Evaluate(curve.DomainStart)).Length).IsLessThan(1e-12);
            await Assert.That(output.Evaluate(output.DomainEnd).OffsetFrom(curve.Evaluate(curve.DomainEnd)).Length).IsLessThan(1e-12);
            var middle = double.Lerp(output.DomainStart, output.DomainEnd, .5);
            var otherMiddle = double.Lerp(curve.DomainStart, curve.DomainEnd, .5);
            await Assert.That(output.Evaluate(middle).OffsetFrom(curve.Evaluate(otherMiddle)).Length).IsLessThan(1e-12);
            if (row[0] == 2)
            {
                await Assert.That(curve is Circle3d).IsTrue();
                var circle = (Circle3d)curve;
                await CheckPoint(circle.Center, row, 7);
                await Assert.That(circle.Radius).IsEqualTo(row[10]).Within(1e-12);
                continue;
            }
            await CheckPoint(curve.Evaluate(curve.DomainStart), row, 1);
            await CheckPoint(curve.Evaluate(curve.DomainEnd), row, 4);
            if (row[0] == 0)
                await Assert.That(curve is LineSegment3d).IsTrue();
            else
            {
                await Assert.That(curve is CircularArc3d).IsTrue();
                var arc = (CircularArc3d)curve;
                await CheckPoint(arc.Circle.Center, row, 7);
                await Assert.That(arc.Circle.Radius).IsEqualTo(row[10]).Within(1e-12);
                await Assert.That(arc.Circle.Frame.ZAxis.Dot(Normal)).IsGreaterThan(1 - 1e-14);
                await Assert.That(arc.EndAngleRadians - arc.StartAngleRadians).IsEqualTo(Math.PI).Within(1e-12);
                await Assert.That(curve.Evaluate((curve.DomainStart + curve.DomainEnd) / 2).Z).IsGreaterThan(.99);
            }
        }
    }

    [Test]
    public async Task Should_use_the_entire_axial_extent_when_checking_a_plane()
    {
        var native = await SolidCoreReference.ReadObservations("axial_section", "TEDTOOLKIT_AXIAL_SECTION_REFERENCE");
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 2);
        var record = SurfaceConverter.ToRecord(cylinder);
        var plane = new Plane3d(default, new(0, 1, 1e-5));
        await Assert.That(SurfaceIntersections.IsAxialSectionPlane(cylinder, plane, [], Tolerance))
            .IsEqualTo(native["tilted-axis"][0] == 1);
        Point3d[] extent = [new(0, 0, -1000), new(0, 0, 1000)];
        await Assert.That(SurfaceIntersections.IsAxialSectionPlane(cylinder, plane, extent, Tolerance))
            .IsEqualTo(native["tilted-axis"][1] == 1);
        await Assert.That(SurfaceOperations.IsAxialSectionPlane(record, plane, [], Tolerance))
            .IsEqualTo(native["tilted-axis"][0] == 1);
        await Assert.That(SurfaceOperations.IsAxialSectionPlane(record, plane, extent, Tolerance))
            .IsEqualTo(native["tilted-axis"][1] == 1);
        await Assert.That(SurfaceIntersections.TryGetAxialSection(cylinder, default, [], [], _ => true, out var invalid, Tolerance))
            .IsFalse();
        await Assert.That(invalid).IsNull();
    }

    private static (ISurface3d Surface, Point3d Origin, Point3d[] Cuts, Func<Point3d, bool> Contains) ReadFixture(string name) => name switch
    {
        "cylinder" => (new CylinderSurface3d(Frame3d.Identity, 2), default,
            [P(2, -2), P(-2, 2), P(2, 0), P(2, 1e-10), P(-2, -2), P(2, 2), P(2, 1)],
            point => point.X < 0 || point.Z < .25 || point.Z > 1.25),
        "cone" => (new ConeSurface3d(Frame3d.Identity.Translate(new(0, 0, 5)), 4, Math.PI / 4),
            default, [P(-2, 3), P(2, 3)], point => point.X >= 0),
        "sphere" => (new SphereSurface3d(Frame3d.Identity, 2), new(0, Tolerance / 4, 0), [], _ => true),
        "torus" => (new ToroidalSurface3d(Frame3d.Identity, 3, 1), default, [P(3, 1), P(4, 0), P(3, -1), P(2, 0)],
            point => point.X < 0 || point.Z > 0),
        "ring-torus" => (new TorusSurface3d(Frame3d.Identity, 3, 1, Math.PI / 4), default, [P(3, 1), P(4, 0), P(3, -1), P(2, 0)],
            point => point.X < 0 || point.Z > 0),
        "miss" => (new CylinderSurface3d(Frame3d.Identity, 2), default, [P(2, -1), P(2, 1)], _ => false),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static Point3d P(double x, double z) => new(x, 0, z);

    private static async Task CheckPoint(Point3d point, double[] row, int index) =>
        await Assert.That(point.OffsetFrom(new(row[index], row[index + 1], row[index + 2])).Length).IsLessThan(1e-11);
}
