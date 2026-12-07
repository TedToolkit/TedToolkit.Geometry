using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class DomeBodyTests
{
    [Test]
    public async Task Should_sew_the_elliptical_cap_from_the_box_rim_and_keep_a_closed_portable_solid()
    {
        var body = BrepPrimitives.CreateBox(default, 4, 3, 1);
        var top = TopFace(body);
        var built = BrepOperations.TryCreateDome(BrepConverter.ToRecord(body), top, 1, DomeShape.Elliptical,
            out var result, out var refusal);
        await Assert.That(built).IsTrue().Because(refusal.ToString());
        await Assert.That(refusal).IsEqualTo(DomeRefusal.None);
        var domed = BrepConverter.ToKernel(result!, validateTopology: true);
        await Assert.That(domed.IsManifoldSolid).IsTrue();
        await Assert.That(domed.Faces.Length).IsEqualTo(9);
        await Assert.That(domed.TryGetMassProperties(1, default, out var mass)).IsTrue();
        await Assert.That(mass.Volume).IsEqualTo(20).Within(2e-6);
        await Assert.That(domed.GetBounds(BrepBoundsMode.Tight).Max.Z).IsEqualTo(2).Within(1e-5);
    }

    [Test]
    public async Task Should_sew_a_spherical_cap_to_a_complete_cylindrical_rim()
    {
        const double radius = 2;
        const double height = .4;
        var body = BrepPrimitives.CreateCylinder(default, radius, 1);
        var built = body.TryCreateDome(TopFace(body), height, DomeShape.Spherical, out var domed, out var refusal);
        await Assert.That(built).IsTrue().Because(refusal.ToString());
        await Assert.That(domed!.IsManifoldSolid).IsTrue();
        await Assert.That(domed.TryGetMassProperties(1, default, out var mass)).IsTrue();
        var expected = Math.PI * radius * radius + Math.PI * height * (3 * radius * radius + height * height) / 6;
        await Assert.That(mass.Volume).IsEqualTo(expected).Within(2e-6);
    }

    [Test]
    public async Task Should_keep_a_smooth_multi_edge_rim_as_one_cap_face_with_distinct_boundary_edges()
    {
        var circle = new Circle3d(default, 2);
        var body = BrepPrimitives.CreateExtrusion([new CircularArc3d(circle, 0, Math.PI),
            new CircularArc3d(circle, Math.PI, Math.Tau)], new(0, 0, 1), 1);
        var face = TopFace(body);
        var rim = body.GetFaceBoundaryCurves(new(face, false), BrepFaceBoundaryCurveMode.Spatial).Single().Curves.ToArray();
        await Assert.That(rim.Length).IsEqualTo(2);
        var built = body.TryCreateDome(face, .5, DomeShape.Elliptical, out var domed, out var refusal);
        await Assert.That(built).IsTrue().Because(refusal.ToString());
        await Assert.That(domed!.IsManifoldSolid).IsTrue();
        await Assert.That(domed.Faces.Length).IsEqualTo(body.Faces.Length);
        var cap = domed.Faces.ToArray().Single(f => f.Surface.ControlPoints.ToArray().Any(p => Math.Abs(p.Z - 1.5) < 1e-12));
        var edges = domed.GetLoop(cap.Loops[0]).Edges.ToArray();
        await Assert.That(edges.Count(use =>
        {
            var edge = domed.GetEdge(use.Edge);
            return Math.Abs(edge.Curve.Evaluate(edge.Interval.Midpoint).Z - 1) < 1e-12;
        })).IsEqualTo(2);
    }

    [Test]
    public async Task Should_refuse_a_noncircular_spherical_rim_and_unsupported_heights_or_direction()
    {
        var body = BrepPrimitives.CreateBox(default, 4, 3, 1);
        var face = TopFace(body);
        await Assert.That(body.TryCreateDome(face, 1, DomeShape.Spherical, out _, out var noncircular)).IsFalse();
        await Assert.That(noncircular).IsEqualTo(DomeRefusal.SphericalNeedsCircle);
        await Assert.That(body.TryCreateDome(face, double.PositiveInfinity, DomeShape.Elliptical, out _, out var nonfinite)).IsFalse();
        await Assert.That(nonfinite).IsEqualTo(DomeRefusal.NonFiniteHeight);
        await Assert.That(body.TryCreateDome(face, 0, DomeShape.Elliptical, out _, out var flat)).IsFalse();
        await Assert.That(flat).IsEqualTo(DomeRefusal.NonPositiveHeight);
        await Assert.That(body.TryCreateDome(face, 1, DomeShape.Elliptical, out _, out var reverse, reverse: true)).IsFalse();
        await Assert.That(reverse).IsEqualTo(DomeRefusal.ReverseNotSupported);
    }

    [Test]
    public async Task Should_refuse_holes_and_a_rim_whose_turn_changes_about_the_face_centroid()
    {
        var tube = BrepPrimitives.CreateCylindricalBox(default, 1, 1, 2, 0, 360);
        await Assert.That(tube.TryCreateDome(TopFace(tube), 1, DomeShape.Elliptical, out _, out var holes)).IsFalse();
        await Assert.That(holes).IsEqualTo(DomeRefusal.Holes);

        Point3d[] polygon = [default, new(3, 0, 0), new(3, 1, 0), new(1, 1, 0), new(1, 3, 0), new(0, 3, 0)];
        var segments = Enumerable.Range(0, polygon.Length)
            .Select(i => (ICurve3d)new LineSegment3d(polygon[i], polygon[(i + 1) % polygon.Length])).ToArray();
        var concave = BrepPrimitives.CreateExtrusion(segments, new(0, 0, 1), 1);
        await Assert.That(concave.TryCreateDome(TopFace(concave), 1, DomeShape.Elliptical, out _, out var notStar)).IsFalse();
        await Assert.That(notStar).IsEqualTo(DomeRefusal.NotStar);
    }

    private static BrepFaceId TopFace(Brep body) => new(Enumerable.Range(0, body.Faces.Length)
        .Single(index => body.GetFace(new(index)).Surface.ControlPoints.ToArray().All(point => Math.Abs(point.Z - 1) < 1e-12)));
}
