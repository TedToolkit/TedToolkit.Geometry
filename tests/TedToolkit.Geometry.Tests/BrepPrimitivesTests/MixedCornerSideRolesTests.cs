using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class MixedCornerSideRolesTests
{
    [Test]
    [Arguments("sharp-notch", false)]
    [Arguments("tangent-seam", true)]
    public async Task Should_match_the_native_crossing_and_extending_rounds(string fixture, bool tangent)
    {
        var (body, vertex, first, second, side, row) = await ReadCorner(fixture);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var angle = .1 * Math.PI / 180;
        var resolved = ExactRoundBuilder.TryGetMixedCornerSideRoles(body, first, second, out var roles, angle);
        await Assert.That(resolved).IsTrue();
        await Assert.That(row[3] != 0).IsEqualTo(tangent);
        await Assert.That(roles.Vertex).IsEqualTo(vertex);
        await Assert.That(roles.SideEdge).IsEqualTo(side);
        var firstCrosses = tangent ? row[4] == 1 : (await SolidCoreReference.ReadObservations("mixed_corner_executive_roles",
            "TEDTOOLKIT_MIXED_CORNER_EXECUTIVE_ROLES_REFERENCE"))[fixture][0] == 1;
        await Assert.That(roles.CrossingRound).IsEqualTo(firstCrosses ? first : second);
        await Assert.That(roles.ExtendingRound).IsEqualTo(firstCrosses ? second : first);
        await Assert.That(ExactRoundBuilder.TryGetMixedCornerSideRoles(body, second, first, out var exchanged, angle)).IsTrue();
        await Assert.That(exchanged).IsEqualTo(roles);
        await Assert.That(ExactRoundBuilder.TryGetMixedCornerSideRoles(body, first, first, out _, angle)).IsFalse();
    }

    [Test]
    [Arguments("sharp-notch", "radius")]
    [Arguments("sharp-notch", "distance")]
    [Arguments("sharp-notch", "variable")]
    [Arguments("sharp-notch", "reversed")]
    [Arguments("tangent-seam", "radius")]
    [Arguments("tangent-seam", "distance")]
    [Arguments("tangent-seam", "variable")]
    [Arguments("tangent-seam", "reversed")]
    public async Task Should_extend_the_original_side_face_by_the_native_corner_distance(string fixture, string kind)
    {
        var (body, vertex, first, second, side, row) = await ReadCorner(fixture);
        var roles = new MixedCornerSideRoles(vertex, side, row[4] == 1 ? first : second, row[4] == 1 ? second : first);

        var law = new SplineRadiusLaw(1, [.4, 1.1], [0, 0, 1, 1]);
        MixedCornerSupportExtension? support;
        var success = kind switch
        {
            "radius" => ExactRoundBuilder.TryPrepareMixedCornerSupport(body, roles, .5, out support, secondRadius: 1.25),
            "distance" => ExactRoundBuilder.TryPrepareMixedCornerSupport(body, roles, .75, out support),
            "variable" => ExactRoundBuilder.TryPrepareMixedCornerSupport(body, roles, law, out support),
            _ => ExactRoundBuilder.TryPrepareMixedCornerSupport(body, roles, law.Reverse(), out support),
        };
        await Assert.That(success).IsTrue();
        var shared = body.GetRadialEdgeUses(side).ToArray().Select(use => use.Face)
            .Intersect(body.GetRadialEdgeUses(roles.CrossingRound).ToArray().Select(use => use.Face)).Single();
        await Assert.That(support!.Face).IsEqualTo(shared);

        var data = await SolidCoreReference.ReadObservations("mixed_corner_support_extension",
            "TEDTOOLKIT_MIXED_CORNER_SUPPORT_EXTENSION_REFERENCE");
        var expected = data[$"{fixture}-{kind}"];
        await Assert.That(support.Distance).IsEqualTo(expected[0]).Within(1e-12);
        var continued = support.Geometry;
        var original = body.GetFace(shared).NurbsForm;
        var oldBounds = ReadBounds(original, original.ActiveSurfaceBounds);
        var originalOnResult = ReadBounds(continued.Surface, continued.SourceDomain);
        var newBounds = ReadBounds(continued.Surface, continued.Domain);
        for (var i = 0; i < oldBounds.Length; i++)
        {
            await Assert.That(oldBounds[i]).IsEqualTo(expected[1 + i]).Within(2e-8);
            await Assert.That(originalOnResult[i]).IsEqualTo(oldBounds[i]).Within(2e-8);
            await Assert.That(newBounds[i]).IsEqualTo(expected[7 + i]).Within(2e-8);
        }
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(ExactRoundBuilder.TryPrepareMixedCornerSupport(body, roles with { SideEdge = roles.ExtendingRound },
            .75, out var invalid)).IsFalse();
        await Assert.That(invalid).IsNull();

        static double[] ReadBounds(ISurface3d surface, Bounds2d domain)
        {
            Point3d[] corners = [
                surface.Evaluate(domain.Min.X, domain.Min.Y), surface.Evaluate(domain.Max.X, domain.Min.Y),
                surface.Evaluate(domain.Min.X, domain.Max.Y), surface.Evaluate(domain.Max.X, domain.Max.Y),
            ];
            return [corners.Min(p => p.X), corners.Min(p => p.Y), corners.Min(p => p.Z),
                corners.Max(p => p.X), corners.Max(p => p.Y), corners.Max(p => p.Z)];
        }
    }

    [Test]
    [Arguments("line")]
    [Arguments("cylinder")]
    [Arguments("two-branches")]
    [Arguments("outside-trim")]
    [Arguments("off-face")]
    public async Task Should_find_the_native_extended_rail_endpoint_on_the_trimmed_face(string fixture)
    {
        var (body, vertex, first, second, side, row) = await ReadCorner("sharp-notch");
        var roles = new MixedCornerSideRoles(vertex, side, row[4] == 1 ? first : second, row[4] == 1 ? second : first);
        await Assert.That(ExactRoundBuilder.TryPrepareMixedCornerSupport(body, roles, .75, out var support)).IsTrue();
        var target = body.GetRadialEdgeUses(side).ToArray().Select(use => use.Face)
            .Intersect(body.GetRadialEdgeUses(roles.ExtendingRound).ToArray().Select(use => use.Face)).Single();
        var round = fixture switch
        {
            "cylinder" => MakeCylinder(),
            "outside-trim" => Plane(20, 20, 23, 26),
            "off-face" => Plane(16, 18, 12, 14),
            "two-branches" => new BSplineSurface(2, 1, [
                new(63, 16, 11), new(63, 20, 14), new(55, 16, 12), new(55, 20, 17), new(63, 16, 13), new(63, 20, 20),
            ], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]),
            _ => Plane(16, 20, 12, 14),
        };
        var rows = await SolidCoreReference.ReadObservations("mixed_corner_rail_intersection",
            "TEDTOOLKIT_MIXED_CORNER_RAIL_INTERSECTION_REFERENCE");
        var expectedRow = rows[fixture];
        var found = ExactRoundBuilder.TryFindMixedCornerExtendedRailIntersection(body, roles, support!, round, out var intersection);
        await Assert.That(found).IsEqualTo(expectedRow[0] == 1 && expectedRow[^1] == 1);
        if (!found)
        {
            await Assert.That(intersection).IsNull();
            var outside = new Point3d(expectedRow[4], expectedRow[5], expectedRow[6]);
            await Assert.That(body.ClosestPointOnFace(target, outside)!.Value.Distance).IsGreaterThan(1);
            if (fixture == "outside-trim")
            {
                var plane = body.GetFace(target).Plane;
                await Assert.That(plane).IsNotNull();
                var coordinates = plane!.GetParameters(outside);
                await Assert.That(plane.Evaluate(coordinates.X, coordinates.Y).OffsetFrom(outside).Length).IsLessThan(1e-7);
                await Assert.That(expectedRow[0]).IsEqualTo(1);
                await Assert.That(expectedRow[^1]).IsEqualTo(0);
            }
            return;
        }

        await Assert.That(intersection!.Face).IsEqualTo(target);
        var expected = new Point3d(expectedRow[1], expectedRow[2], expectedRow[3]);
        await Assert.That(intersection.Contact.Point.OffsetFrom(expected).Length).IsLessThan(3e-6);
        var geometry = support!.Geometry;
        var carrier = intersection.Section;
        var interval = new ParameterInterval(carrier.Curve.DomainStart, carrier.Curve.DomainEnd);
        await Assert.That(intersection.SectionParameter == interval.Min || intersection.SectionParameter == interval.Max).IsTrue();
        for (var i = 4; i + 2 < expectedRow.Length - 1; i += 3)
        {
            var witness = new Point3d(expectedRow[i], expectedRow[i + 1], expectedRow[i + 2]);
            var drop = carrier.Curve.DropPoint(witness, new(InitialParameter: interval.Midpoint), interval).Solution;
            await Assert.That(drop).IsNotNull();
            await Assert.That(drop!.Value.Distance).IsLessThan(3e-6);
        }
        for (var i = 0; i <= 8; i++)
        {
            var t = interval.Evaluate(i / 8d);
            var p = carrier.Curve.Evaluate(t);
            var a = carrier.FirstParameters.Evaluate(t);
            var b = carrier.SecondParameters.Evaluate(t);
            await Assert.That(round.Evaluate(a.X, a.Y).OffsetFrom(p).Length).IsLessThan(1e-6);
            await Assert.That(geometry.Surface.Evaluate(b.X, b.Y).OffsetFrom(p).Length).IsLessThan(1e-6);
        }
        await Assert.That(ExactRoundBuilder.TryFindMixedCornerExtendedRailIntersection(body, roles,
            support with { Face = target }, round, out _)).IsFalse();

        static BSplineSurface Plane(double fromY, double toY, double fromZ, double toZ) => new(1, 1, [
            new(58, fromY, fromZ), new(58, toY, toZ), new(62, fromY, fromZ), new(62, toY, toZ),
        ], [0, 0, 1, 1], [0, 0, 1, 1]);

        static BSplineSurface MakeCylinder()
        {
            if (!Frame3d.TryCreate(new(58, 19, 14), new(0, 1, 0), new(0, 0, 1), out var frame))
                throw new InvalidOperationException("The test cylinder frame is invalid.");
            var form = SurfaceSplineForm.CreateOnOwnArcs(new CylinderFaceLabel(frame, 1), new(0, 0, Math.PI / 2, 4));
            return form.Spline.Extract(form.ModeledDomain);
        }
    }

    private static async Task<(Brep Body, BrepVertexId Vertex, BrepEdgeId First, BrepEdgeId Second, BrepEdgeId Side, double[] Row)>
        ReadCorner(string fixture)
    {
        var (source, rows) = await SolidCoreReference.ReadRecord("mixed_corner_side_roles",
            "TEDTOOLKIT_MIXED_CORNER_SIDE_ROLES_REFERENCE", $"{fixture}-body");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(source), validateTopology: true);
        var tangent = fixture == "tangent-seam";
        var corner = tangent ? new Point3d(40, -10, 15) : new(60, 20, 10);
        Point3d[] picks = tangent
            ? [new(20, -10, 15), new(30, 0, 15), new(40, -10, 7.5)]
            : [new(50, 20, 10), new(60, 30, 10), new(60, 20, 15)];
        var vertex = Enumerable.Range(0, body.Vertices.Length).Select(i => new BrepVertexId(i))
            .Single(id => body.GetVertex(id).Point.OffsetFrom(corner).Length < 1e-7);
        return (body, vertex, EdgeThrough(body, vertex, picks[0]), EdgeThrough(body, vertex, picks[1]),
            EdgeThrough(body, vertex, picks[2]), rows[fixture]);
    }

    private static BrepEdgeId EdgeThrough(Brep body, BrepVertexId vertex, Point3d point)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            if ((edge.StartVertex == vertex || edge.EndVertex == vertex) &&
                edge.Curve.DropPoint(point, new(InitialParameter: edge.Interval.Midpoint), edge.Interval).Solution is { } found &&
                found.Distance < 1e-7)
                return new(i);
        }
        throw new InvalidOperationException($"No incident edge passes through {point}.");
    }
}
