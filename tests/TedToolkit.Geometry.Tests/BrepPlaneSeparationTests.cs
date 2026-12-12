namespace TedToolkit.Geometry.Tests;

internal sealed class BrepPlaneSeparationTests
{
    [Test]
    [Arguments("asymmetric-over", false, 1.005, 1d)]
    [Arguments("asymmetric-within", false, .99, 1d)]
    [Arguments("rational-over", true, 1.005, 1d)]
    [Arguments("rational-within", true, .99, 1d)]
    [Arguments("rational-trimmed", true, 1.005, .25)]
    [Arguments("angular-asymmetric-over", false, .5025, 1d)]
    [Arguments("angular-asymmetric-within", false, .495, 1d)]
    [Arguments("angular-rational-over", true, .5025, 1d)]
    [Arguments("angular-rational-within", true, .495, 1d)]
    [Arguments("angular-rational-trimmed", true, .5025, .25)]
    public async Task Should_certify_separation_over_the_modeled_curve_spans(string name, bool rational, double ratio, double intervalEnd)
    {
        const double band = 2e-5;
        var q = Math.Sqrt(.5);
        var origin = rational ? new Point3d(50, 0, 0) : default;
        var u = rational ? new Vector3d(-q, q, 0) : new(1, 0, 0);
        var v = rational ? new Vector3d(-q, -q, 0) : new(0, 1, 0);
        var width = rational ? 50 / q : 2;
        var sine = ratio * band / (rational ? 50 * (1 - q) : 10);
        var tiltedV = v.Scale(Math.Sqrt(1 - sine * sine)).Add(new(0, 0, sine));
        var top = Planar(origin, u, tiltedV, width);
        var bottom = Planar(origin, u, v, width);
        ICurve3d edge = rational
            ? new BSplineCurve(2, [new(50, 0, 0), new(50, 50, 0), new(0, 50, 0)], [0, 0, 0, 1, 1, 1], [1, q, 1])
            : new BSplineCurve(3, [default, new(2d / 3, 0, 0), new(4d / 3, 22.5, 0), new(2, 0, 0)],
                [0, 0, 0, 0, 1, 1, 1, 1]);
        var range = new ParameterInterval(0, intervalEnd);
        var body = WithEdge(bottom.Body, edge, range);
        var native = await SolidCoreReference.ReadObservations("plane_gap_current", "TEDTOOLKIT_PLANE_GAP_CURRENT_REFERENCE");
        var recorded = native[$"plane-gap-{name}"][0] == 1;

        await Assert.That(body.FacePlanesSeparate(new(0), bottom.Plane, top.Body, new(0), top.Plane)).IsEqualTo(recorded);
        await Assert.That(top.Body.FacePlanesSeparate(new(0), top.Plane, body, new(0), bottom.Plane)).IsEqualTo(recorded);

        if (name == "angular-asymmetric-over")
        {
            const double coincidence = 1e-5;
            // The midpoint is within the angular coincidence band. The interior maximum is outside it.
            await Assert.That(Math.Abs(edge.Evaluate(.5).OffsetFrom(origin).Dot(top.Plane.Normal))).IsLessThan(coincidence);
            await Assert.That(Math.Abs(edge.Evaluate(2d / 3).OffsetFrom(origin).Dot(top.Plane.Normal))).IsGreaterThan(coincidence);
        }
        if (!rational || intervalEnd != 1)
            return;

        // The same arc can be held in its analytic chart over a trimmed turn.
        var circle = new Circle3d(Frame3d.Identity, 50);
        var analytic = WithEdge(bottom.Body, circle, new(0, Math.PI / 2));
        await Assert.That(analytic.FacePlanesSeparate(new(0), bottom.Plane, top.Body, new(0), top.Plane)).IsEqualTo(recorded);
    }

    [Test]
    public async Task Should_project_a_tolerant_edge_onto_its_own_plane_before_comparing()
    {
        var u = new Vector3d(1, 0, 0);
        var v = new Vector3d(0, 1, 0);
        var bottom = Planar(default, u, v, 2);
        var top = Planar(new(0, 0, 1e-5), u, v, 2);
        var lifted = WithEdge(bottom.Body, new LineSegment3d(new(0, 0, 1e-4), new(2, 0, 1e-4)), new(0, 1), 2e-4);

        await Assert.That(lifted.FacePlanesSeparate(new(0), bottom.Plane, top.Body, new(0), top.Plane)).IsFalse();
    }

    private static (Brep Body, Plane3d Plane) Planar(Point3d origin, Vector3d u, Vector3d v, double width)
    {
        var support = new PlanarSurface3d(origin, u, v);
        u.Cross(v).TryNormalizeDirection(out var normal);
        return (BrepPrimitives.CreatePlanarRectangle(support, new(0, 0, width, .1)), new(origin, normal));
    }

    private static Brep WithEdge(Brep source, ICurve3d curve, ParameterInterval range, double tolerance = 0)
    {
        var edges = source.Edges.ToArray();
        edges[0] = edges[0] with { Curve = curve, Interval = range, Tolerance = tolerance };
        return new(source.Vertices.ToArray(), edges, source.Loops.ToArray(), source.Faces.ToArray(), source.Shells.ToArray(),
            source.Regions.ToArray());
    }
}
