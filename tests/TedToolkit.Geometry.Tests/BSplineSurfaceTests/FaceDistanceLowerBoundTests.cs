namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class FaceDistanceLowerBoundTests
{
    /// <summary>Replays the point normal to the box face and the point beyond its edge.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_distance_to_a_planar_face(bool beyondEdge)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var face = FindFace(box, point => point.X == 10);
        var exact = beyondEdge ? Math.Sqrt(250) : 5;
        var point = new Point3d(15, beyondEdge ? 25 : 5, 5);
        var row = (await ReadNative())[beyondEdge ? "box-outside-edge" : "box-normal"];
        var lower = box.GetFaceDistanceLowerBound(face, point, row[1]);
        await Assert.That(lower).IsGreaterThanOrEqualTo(row[1]).And.IsLessThanOrEqualTo(exact);
        await Assert.That(row[0]).IsGreaterThanOrEqualTo(row[1]).And.IsLessThanOrEqualTo(exact);
    }

    /// <summary>Checks the spherical face across the seam and in an oblique direction.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_distance_to_a_spherical_face(bool oblique)
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 5);
        var point = oblique ? new Point3d(2, 3, 6) : new Point3d(7, 0, 0);
        var row = (await ReadNative())[oblique ? "sphere-oblique" : "sphere-axis"];
        var lower = sphere.GetFaceDistanceLowerBound(new(0), point, row[1]);
        await Assert.That(lower).IsGreaterThanOrEqualTo(row[1]).And.IsLessThanOrEqualTo(2 + 1e-14);
        await Assert.That(row[0]).IsGreaterThanOrEqualTo(row[1]).And.IsLessThanOrEqualTo(2);
    }

    /// <summary>Verifies that trimming excludes the bore without excluding the modeled annular face.</summary>
    [Test]
    public async Task Should_refine_an_annular_cap_around_the_hole()
    {
        var ring = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 1, 1, 2, 0, 360);
        var cap = FindFace(ring, point => point.Z == 1);
        var aboveHole = new Point3d(0, 0, 1.25);
        var aboveMaterial = new Point3d(1.5, 0, 1.25);
        var native = await ReadNative();
        var lower = ring.GetFaceDistanceLowerBound(cap, aboveHole, 1);
        var offMaterial = ring.GetFaceDistanceLowerBound(cap, aboveMaterial, 1);
        await Assert.That(lower).IsGreaterThanOrEqualTo(1).And.IsLessThanOrEqualTo(Math.Sqrt(1.0625) + 1e-14);
        await Assert.That(offMaterial).IsGreaterThan(.2499).And.IsLessThanOrEqualTo(.25);
        await Assert.That(Math.Abs(native["annular-cap-hole"][0] - .25)).IsLessThanOrEqualTo(1e-10);
        await Assert.That(Math.Abs(native["annular-cap-material"][0] - offMaterial)).IsLessThanOrEqualTo(1e-10);
    }

    /// <summary>Encloses the analytic disk while excluding the portion of its support beyond the rim.</summary>
    [Test]
    public async Task Should_bound_a_face_with_an_analytic_trim()
    {
        var sheet = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 1);
        var lower = sheet.GetFaceDistanceLowerBound(new(0), new(.5, 0, 3), 2.99);
        await Assert.That(lower).IsGreaterThanOrEqualTo(2.99).And.IsLessThanOrEqualTo(3);
        var offDisk = sheet.GetFaceDistanceLowerBound(new(0), new(1.25, 0, 0), .2499);
        await Assert.That(offDisk).IsGreaterThanOrEqualTo(.2499).And.IsLessThanOrEqualTo(.25);
    }

    private static BrepFaceId FindFace(Brep body, Func<Point3d, bool> onFace) =>
        new(Enumerable.Range(0, body.Faces.Length).Single(index => body.GetFace(new(index)).Surface.ControlPoints.ToArray().All(onFace)));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("surface_distance_bounds", "TEDTOOLKIT_SURFACE_DISTANCE_BOUNDS_SOLIDCORE_REFERENCE");
}
