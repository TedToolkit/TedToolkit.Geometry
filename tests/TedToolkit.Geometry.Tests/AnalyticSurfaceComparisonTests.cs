namespace TedToolkit.Geometry.Tests;

internal sealed class AnalyticSurfaceComparisonTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Bounds3d CommonBox = new(-4, -4, -9, 4, 4, 9);
    private const double CommonTolerance = 1e-5;

    [Test]
    [Arguments("cylinder-reversed")]
    [Arguments("cylinder-radius")]
    [Arguments("cylinder-sliver")]
    [Arguments("cylinder-wider-box")]
    [Arguments("cylinder-tilted-axis")]
    [Arguments("cone-reversed")]
    [Arguments("cone-double-nappe")]
    [Arguments("cone-slope")]
    [Arguments("sphere-cap")]
    [Arguments("sphere-full-box")]
    [Arguments("sphere-torus-zero")]
    [Arguments("sphere-ring")]
    [Arguments("torus-reversed")]
    [Arguments("torus-axial-shift")]
    [Arguments("torus-degenerate-mix")]
    [Arguments("mixed-families")]
    public async Task Should_match_the_native_support_comparison_in_both_orders(string name)
    {
        var (first, second, region, tolerance) = Fixture(name);
        var row = (await CurvatureSampleReference.Read())[$"analytic-support-{name}"];

        var forward = AnalyticSurfaceComparison.TryAreCoincident(first, second, region, tolerance, out var same);
        var backward = AnalyticSurfaceComparison.TryAreCoincident(second, first, region, tolerance, out var reversed);
        await Assert.That(Encode(forward, same)).IsEqualTo((int)row[0]);
        await Assert.That(Encode(backward, reversed)).IsEqualTo((int)row[1]);
    }

    [Test]
    [Arguments("same", 3d)]
    [Arguments("inner", 1.5)]
    [Arguments("outer", 6d)]
    public async Task Should_distinguish_tangent_cylindrical_seams_across_brep_snapshots(string name, double radius)
    {
        var (body, sector, sectorSide) = Cylinder(3);
        var (candidate, use, side) = Cylinder(radius);
        var row = (await CurvatureSampleReference.Read())[$"radial-analytic-cylinder-{name}"];

        await Assert.That(body.TryClassifyFaceInRadialSector(sector, sectorSide, .5, use, side, out var result, candidate)).IsTrue();
        await Assert.That((int)result).IsEqualTo((int)row[0]);
    }

    [Test]
    public async Task Should_validate_the_comparison_region_and_honor_cancellation()
    {
        var sphere = new SphereFaceLabel(Frame3d.Identity, 2);
        await Assert.That(() => AnalyticSurfaceComparison.TryAreCoincident(sphere, sphere, CommonBox, -1, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => AnalyticSurfaceComparison.TryAreCoincident(sphere, sphere, Bounds3d.Empty, CommonTolerance, out _))
            .Throws<ArgumentOutOfRangeException>();
        var invalidCone = new ConeFaceLabel(Frame3d.Identity, 2, double.NaN);
        await Assert.That(() => AnalyticSurfaceComparison.TryAreCoincident(sphere, invalidCone, CommonBox, CommonTolerance, out _))
            .Throws<ArgumentException>();
        await Assert.That(() => AnalyticSurfaceComparison.TryAreCoincident(sphere, sphere, CommonBox, CommonTolerance, out _, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static int Encode(bool comparable, bool same) => comparable ? same ? 1 : 0 : -1;

    private static (IBrepFaceLabel First, IBrepFaceLabel Second, Bounds3d Region, double Tolerance) Fixture(string name)
    {
        var normal = Frame3d.Identity;
        var reversed = Placement(new(0, 0, 4), X, Y.Scale(-1));
        var cylinder = new CylinderFaceLabel(normal, 3);
        var sphere = new SphereFaceLabel(normal, 2);
        var tangentBall = new SphereFaceLabel(normal.Translate(new(0, 0, .1)), 1.9);
        var ring = new TorusFaceLabel(normal, 5, 2, 0);
        var collapsed = new TorusFaceLabel(normal, 0, 2, 0);
        var large = new CylinderFaceLabel(normal, 10);
        var moved = new CylinderFaceLabel(normal.Translate(new(.001, 0, 0)), 9.999);
        return name switch
        {
            "cylinder-reversed" => (cylinder, new CylinderFaceLabel(reversed, 3), CommonBox, CommonTolerance),
            "cylinder-radius" => (cylinder, cylinder with { Radius = 3.00004 }, CommonBox, CommonTolerance),
            "cylinder-sliver" => (large, moved, new(9.997, -.012, -15, 10.003, .012, 15), 1e-6),
            "cylinder-wider-box" => (large, moved, new(9, -.5, -15, 11, .5, 15), 1e-6),
            "cylinder-tilted-axis" => (large, new CylinderFaceLabel(Placement(new(0, .1, 1000), X, new(0, 1, -.0001)), 10),
                new(9.99999, -1e-4, -1e-4, 10.00001, 1e-4, 1e-4), 1e-6),
            "cone-reversed" => (Cone(normal, 4, .25), Cone(reversed, 5, -.25), CommonBox, CommonTolerance),
            "cone-double-nappe" => (Cone(normal, 2, .5), Cone(normal.Translate(new(0, 0, -8)), 2, -.5), CommonBox, CommonTolerance),
            "cone-slope" => (Cone(normal, 3, .25), Cone(normal, 3, .251), CommonBox, CommonTolerance),
            "sphere-cap" => (sphere, tangentBall, new(-2e-6, -2e-6, 1.999999, 2e-6, 2e-6, 2.000001), 1e-6),
            "sphere-full-box" => (sphere, tangentBall, CommonBox, 1e-6),
            "sphere-torus-zero" => (sphere, collapsed, CommonBox, CommonTolerance),
            "sphere-ring" => (sphere, ring, CommonBox, CommonTolerance),
            "torus-reversed" => (ring, ring with { Frame = Placement(default, Y, X), TubeStartRadians = .7 }, CommonBox, CommonTolerance),
            "torus-axial-shift" => (ring, ring with { Frame = normal.Translate(new(0, 0, 2e-5)) }, CommonBox, CommonTolerance),
            "torus-degenerate-mix" => (ring, collapsed, CommonBox, CommonTolerance),
            "mixed-families" => (cylinder, sphere, CommonBox, CommonTolerance),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static ConeFaceLabel Cone(Frame3d frame, double radius, double slope) => new(frame, radius, Math.Atan(slope));

    private static Frame3d Placement(Point3d origin, Vector3d x, Vector3d y) => Frame3d.TryCreate(origin, x, y, out var frame)
        ? frame : throw new InvalidOperationException("Invalid fixture frame.");

    private static (Brep Body, BrepEdgeUseReference Use, BrepFaceUse Side) Cylinder(double radius)
    {
        var point = new Point3d(3, 0, 3.5);
        var source = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(3 - radius, 0, 0)), radius, 7);
        var id = source.ClosestEdgeTo(point)!.Value.Edge!.Value;
        var edges = source.Edges.ToArray();
        edges[id.Index] = edges[id.Index] with { Tolerance = 1e-4 };
        var body = new Brep(source.Vertices.ToArray(), edges, source.Loops.ToArray(), source.Faces.ToArray(),
            source.Shells.ToArray(), source.Regions.ToArray());
        var materialSides = body.Regions.ToArray().Where(region => !region.IsVoid).SelectMany(region => region.Shells.ToArray())
            .SelectMany(shell => body.GetShell(shell).Faces.ToArray()).ToArray();
        foreach (var use in body.GetRadialEdgeUses(id))
        {
            var side = materialSides.Single(item => item.Face == use.Face);
            if (body.TryGetEdgeUseBinormal(use, edges[id.Index].Interval.Midpoint, side, out var frame) && frame.Binormal.Y > .9)
                return (body, use, side);
        }
        throw new InvalidOperationException("Cannot locate the cylindrical seam's required inward direction.");
    }
}
