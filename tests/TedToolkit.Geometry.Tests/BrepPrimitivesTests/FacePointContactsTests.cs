using System.Runtime.CompilerServices;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class FacePointContactsTests
{
    [Test]
    [Arguments("two-ordered", .5, .5, .07, .1)]
    [Arguments("equal-distance", .5, .5, .04, .1)]
    [Arguments("hole", 2, 2, .03, .1)]
    [Arguments("near-hole-rim", 1.03, 2, .06, .1)]
    [Arguments("outside-spatial-radius", 1.08, 2, .08, .1)]
    [Arguments("outside-outer-trim", -.03, 2, .03, .1)]
    [Arguments("outside-all", .5, .5, .25, .1)]
    [Arguments("exact-interior", .5, .5, 0, 0)]
    public async Task Should_match_native_face_membership_order_and_support_distance(string name, double x, double y, double z,
        double tolerance)
    {
        var observations = await SolidCoreReference.ReadObservations("face_point_contacts", "TEDTOOLKIT_FACE_POINT_CONTACTS_REFERENCE");
        var native = observations[name];
        var body = MakeSheets();
        var contacts = body.FindFacesAtPoint(new(x, y, z), tolerance);

        await Assert.That(contacts.Length).IsEqualTo((int)native[0]);
        for (var i = 0; i < contacts.Length; i++)
        {
            var contact = contacts[i];
            var id = (int)native[1 + 2 * i];
            await Assert.That(contact.Face.Index).IsEqualTo(id);
            await Assert.That(contact.Support.Distance).IsEqualTo(native[2 + 2 * i]).Within(1e-14);
            await Assert.That(contact.Support.Parameters).IsEqualTo(new Point2d(x, y));
            await Assert.That(contact.Support.Position).IsEqualTo(new Point3d(x, y, .08 * id));
        }
    }

    [Test]
    [Arguments("before-seam", -.12, 3.025, 1.5)]
    [Arguments("after-seam", .25, 2.98, 2.0)]
    [Arguments("just-outside-ruling", .605, 3.02, 2.4)]
    [Arguments("outside-ruling", .64, 3.04, 2.4)]
    [Arguments("past-axial-end", .25, 3.01, 3.075)]
    [Arguments("outside-support", .25, 3.09, 2.0)]
    public async Task Should_read_contacts_on_the_authored_turn_of_a_wound_face(string name, double angle, double radius, double z)
    {
        var observations = await SolidCoreReference.ReadObservations("wound_face_point_contacts", "TEDTOOLKIT_WOUND_FACE_CONTACTS_REFERENCE");
        var native = observations[name];
        var form = SurfaceSplineForm.CreateWound(new CylinderFaceLabel(Frame3d.Identity, 3), new(0, 0, 2 * Math.Tau, 4));
        var min = form.ToSplineParameters(new(Math.Tau - .3, 1));
        var max = form.ToSplineParameters(new(Math.Tau + .6, 3));
        var authored = BrepPrimitives.CreateSurfaceSheet(form.Spline, new Bounds2d(min, max));
        var inferred = BrepTestTopology.NewBody(authored.Vertices.ToArray(), authored.Edges.ToArray(), authored.Loops.ToArray(),
            [BrepTestTopology.NewFace(form.Spline, [new(0)])], authored.Shells.ToArray(), authored.Regions.ToArray());
        var point = new Point3d(radius * Math.Cos(angle), radius * Math.Sin(angle), z);

        foreach (var body in new[] { authored, inferred })
        {
            var contacts = body.FindFacesAtPoint(point, .05);
            await Assert.That(contacts.Length).IsEqualTo((int)native[0]).Because(name);
            if (contacts.Length == 0)
                continue;
            var support = contacts.Single().Support;
            var analytic = form.ToAnalyticParameters(support.Parameters);
            await Assert.That(support.Distance).IsEqualTo(native[1]).Within(1e-10);
            await Assert.That(analytic.X).IsEqualTo(native[2]).Within(1e-8);
            await Assert.That(analytic.Y).IsEqualTo(native[3]).Within(1e-8);
            var expected = new Point3d(3 * Math.Cos(native[2]), 3 * Math.Sin(native[2]), native[3]);
            await Assert.That(support.Position.OffsetFrom(expected).Length).IsLessThan(1e-8);
        }
    }

    private static Brep MakeSheets()
    {
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        Point2d[] outer = [new(0, 0), new(4, 0), new(4, 4), new(0, 4)];
        AddBoundary(outer, 0);
        AddBoundary([new(1, 1), new(1, 3), new(3, 3), new(3, 1)], 0);
        AddBoundary(outer, .08);
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var second = new PlanarSurface3d(new(0, 0, .08), new(1, 0, 0), new(0, 1, 0));
        Bounds2d domain = new(new Point2d(0, 0), new Point2d(4, 4));
        return BrepTestTopology.NewBody(vertices.ToArray(), edges.ToArray(), loops.ToArray(),
            [NewPlanarFace(first, domain, [new(0), new(1)], false, null), NewPlanarFace(second, domain, [new(2)], false, null)],
            [BrepTestTopology.NewShell(new(0), [new(new(0), false), new(new(0), true)], []),
             BrepTestTopology.NewShell(new(0), [new(new(1), false), new(new(1), true)], [])],
            [BrepTestTopology.NewRegion(true, [new(0), new(1)], true)]);

        void AddBoundary(Point2d[] corners, double height)
        {
            var firstVertex = vertices.Count;
            vertices.AddRange(corners.Select(corner => new BrepVertex(new(corner.X, corner.Y, height))));
            var uses = new BrepEdgeUse[corners.Length];
            for (var i = 0; i < corners.Length; i++)
            {
                var next = (i + 1) % corners.Length;
                var a = new BrepVertexId(firstVertex + i);
                var b = new BrepVertexId(firstVertex + next);
                var p = corners[i];
                var q = corners[next];
                uses[i] = new(new(edges.Count), false, new LineSegment3d(new(p.X, p.Y, 0), new(q.X, q.Y, 0)));
                edges.Add(new(new LineSegment3d(vertices[a.Index].Point, vertices[b.Index].Point), new(0, 1), a, b));
            }
            loops.Add(BrepTestTopology.NewLoop(uses));
        }
    }

    [UnsafeAccessor(UnsafeAccessorKind.Constructor)]
    private static extern BrepFace NewPlanarFace(PlanarSurface3d plane, Bounds2d domain, BrepLoopId[] loops,
        bool firstSideIsReversed, BrepFaceMassAttribute? massAttribute);
}
