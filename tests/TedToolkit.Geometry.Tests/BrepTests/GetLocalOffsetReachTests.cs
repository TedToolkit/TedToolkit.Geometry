using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class GetLocalOffsetReachTests
{
    private const string Fixture = "offset_reach";
    private const string Reference = "TEDTOOLKIT_OFFSET_REACH_REFERENCE";

    /// <summary>Compares replacement reach, shift, separated edges and transverse edges on every face of native bodies.</summary>
    [Test]
    [Arguments("local-raised", "box-record")]
    [Arguments("local-tilted", "box-record")]
    [Arguments("local-apart", "box-record")]
    [Arguments("local-unchanged", "box-record")]
    [Arguments("local-pyramid", "local-pyramid-record")]
    [Arguments("local-cylinder", "cylinder-record")]
    [Arguments("local-round-plane", "local-round-record")]
    [Arguments("local-round-separated", "local-round-record")]
    [Arguments("local-round-cylinder", "local-round-record")]
    [Arguments("local-net-plane", "local-round-record")]
    [Arguments("local-net-tilted-floor", "local-round-record")]
    [Arguments("local-parallel-cylinders", "local-parallel-cylinders-record")]
    public async Task Should_match_the_native_local_reach_for_replacement_supports(string name, string recordName)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord(Fixture, Reference, recordName);
        var record = BrepConverter.FromSolidCoreRecord(raw);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var expected = observations[name];
        var count = (int)expected[0];
        var moved = new BrepFaceReplacement[count];
        for (var i = 0; i < count; i++)
        {
            var id = new BrepFaceId((int)expected[i + 1]);
            moved[i] = new(id, Replacement(name, body.GetFace(id)));
        }
        await Assert.That(expected.Length).IsEqualTo(1 + count + 5 * body.Faces.Length);
        var onNet = name is "local-net-plane" or "local-net-tilted-floor";
        BrepFaceReplacement[] retained = [];
        if (onNet)
        {
            var id = new BrepFaceId((int)observations["local-round-cylinder"][1]);
            retained = [new(id, body.GetFace(id).NurbsForm)];
        }
        var tolerance = onNet || name is "local-cylinder" or "local-round-cylinder" or "local-parallel-cylinders" ? 2e-5 : 1e-8;
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var row = 1 + count + 5 * i;
            var use = new BrepFaceUse(new(i), expected[row] != 0);
            BrepLocalOffsetReach? result;
            if (i == 0)
                result = BrepOperations.GetLocalOffsetReach(record, use,
                    moved.Select(replacement => (replacement.Face, SurfaceConverter.ToRecord(replacement.Surface))).ToArray(),
                    retainedSupports: retained.Select(support => (support.Face, SurfaceConverter.ToRecord(support.Surface))).ToArray());
            else
                result = body.GetLocalOffsetReach(use, moved, retainedSupports: retained);
            await Assert.That(result is not null).IsTrue();
            await Assert.That(result!.Reach).IsEqualTo(expected[row + 1]).Within(tolerance).Because($"face {i}");
            await Assert.That(result.Shift).IsEqualTo(expected[row + 2]).Within(tolerance).Because($"face {i}");
            await Assert.That(Bits(result.ApartEdges)).IsEqualTo((ulong)expected[row + 3]).Because($"face {i}");
            var crossings = (ulong)expected[row + 4];
            await Assert.That(Bits(result.CrossingEdges) & crossings).IsEqualTo(crossings).Because($"face {i}");
            foreach (var edge in result.CrossingEdges.Where(edge => (crossings & (1UL << edge.Index)) == 0))
            {
                // The closed form can prove transverse circular rims that the native interval search leaves undecided.
                var witness = raw.GetProperty("edges")[edge.Index];
                await Assert.That(witness.GetProperty("curve").GetProperty("kind").GetString()).IsEqualTo("circle");
                var adjacent = body.GetRadialEdgeUses(edge).ToArray().Select(occurrence => occurrence.Face).Distinct().ToArray();
                await Assert.That(adjacent.Count(id => body.GetFace(id).Plane is not null)).IsEqualTo(1);
                await Assert.That(adjacent.Any(id => moved.Any(replacement => replacement.Face == id && replacement.Surface is CylinderSurface3d))).IsTrue();
            }
        }
    }

    /// <summary>Compares the spherical bore rim and axial plane corner bounds and the native uncertified decisions.</summary>
    [Test]
    [Arguments("full", "reach")]
    [Arguments("half", "reach")]
    [Arguments("full", "tangent")]
    [Arguments("half", "tangent")]
    [Arguments("full", "apart")]
    [Arguments("half", "apart")]
    public async Task Should_bound_coaxial_spherical_bore_sections_when_the_replacement_crosses(string shape, string operation)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord("draft_spherical_bore", "TEDTOOLKIT_DRAFT_SPHERICAL_BORE_REFERENCE", shape + "-input");
        var record = BrepConverter.FromSolidCoreRecord(raw);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var expected = observations[shape + "-" + operation];
        await Assert.That(expected.Length).IsEqualTo(6 * body.Faces.Length);
        var id = new BrepFaceId((int)observations[shape + "-one"][0]);
        const double slope = .05;
        var frame = Frame3d.Identity.Translate(new(0, 0, -4));
        ISurface3d replacement = operation == "reach" ? new ConeSurface3d(frame, .8, Math.Atan(slope))
            : new CylinderSurface3d(frame, operation == "tangent" ? 3 : 3.1);
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var row = 6 * i;
            var faceUse = new BrepFaceUse(new(i), expected[row] != 0);
            BrepLocalOffsetReach? Run() => i == id.Index
                ? BrepOperations.GetLocalOffsetReach(record, faceUse, [(id, SurfaceConverter.ToRecord(replacement))])
                : body.GetLocalOffsetReach(faceUse, [new(id, replacement)]);
            if (expected[row + 1] != 0)
            {
                await Assert.That(Run).Throws<NotSupportedException>();
                continue;
            }
            var result = Run();
            await Assert.That(result is not null).IsTrue();
            var near = 0d;
            var shift = 0d;
            foreach (var vertex in FaceVertices(body, faceUse.Face))
            {
                if (Math.Abs(double.Hypot(vertex.X, vertex.Y) - 1) >= 1e-10 || Math.Abs(vertex.OffsetFrom(default).Length - 3) >= 1e-10)
                    continue;
                var station = (-slope + Math.CopySign(Math.Sqrt(8 + 9 * slope * slope), vertex.Z)) / (1 + slope * slope);
                near = Math.Max(near, double.Hypot(slope * station, station - vertex.Z));
                shift = Math.Max(shift, Math.Abs(slope * vertex.Z) / double.Hypot(1, slope));
            }
            // The native interval refinement leaves a small positive excess over the meridian solution.
            await Assert.That(result!.Reach).IsGreaterThanOrEqualTo(near - 1e-12).Because($"face {i}");
            await Assert.That(result.Reach).IsEqualTo(expected[row + 2]).Within(6e-5).Because($"face {i}");
            await Assert.That(result.Shift).IsGreaterThanOrEqualTo(shift - 1e-12).Because($"face {i}");
            await Assert.That(result.Shift).IsEqualTo(expected[row + 3]).Within(6e-6).Because($"face {i}");
            await Assert.That(Bits(result.ApartEdges)).IsEqualTo((ulong)expected[row + 4]).Because($"face {i}");
            await Assert.That(Bits(result.CrossingEdges)).IsEqualTo((ulong)expected[row + 5]).Because($"face {i}");
        }

        static IEnumerable<Point3d> FaceVertices(Brep body, BrepFaceId id) => body.GetFace(id).Loops.ToArray()
            .SelectMany(loop => body.GetLoop(loop).Edges.ToArray())
            .SelectMany(use => new[] { body.GetEdge(use.Edge).StartVertex, body.GetEdge(use.Edge).EndVertex })
            .Where(vertex => vertex.HasValue).Distinct().Select(vertex => body.GetVertex(vertex!.Value).Point);
    }

    /// <summary>Rejects a meridian solution lying on the other side of the cone axis.</summary>
    [Test]
    public async Task Should_refuse_spherical_meetings_on_the_wrong_nappe()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 3);
        var wall = new OffsetSectionGeometry.AxialSupport(Frame3d.Identity, -1, 0);
        await Assert.That(() => OffsetSectionGeometry.MeetCoaxialSphere(new(1, 0, Math.Sqrt(8)), wall, sphere, 1e-6))
            .Throws<NotSupportedException>();
    }

    /// <summary>Compares full and axially cut bores after the cone tilts or a neighboring sphere moves off the axis.</summary>
    [Test]
    [Arguments("full", "skew-cone")]
    [Arguments("half", "skew-cone")]
    [Arguments("full", "eccentric-sphere")]
    [Arguments("half", "eccentric-sphere")]
    public async Task Should_bound_the_local_sections_when_analytic_supports_are_eccentric(string shape, string operation)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord("draft_spherical_bore", "TEDTOOLKIT_DRAFT_SPHERICAL_BORE_REFERENCE", shape + "-input");
        var input = BrepConverter.FromSolidCoreRecord(raw);
        var body = BrepConverter.ToKernel(input, validateTopology: true);
        var expected = observations[shape + "-" + operation];
        await Assert.That(expected.Length).IsEqualTo(6 * body.Faces.Length);
        var moved = new BrepFaceId(operation == "skew-cone" ? (int)observations[shape + "-one"][0] :
            Array.FindIndex(body.Faces.ToArray(), face => face.SurfaceLabel is SphereFaceLabel));
        var (sine, cosine) = Math.SinCos(.045);
        await Assert.That(Frame3d.TryCreate(new(.16, -.11, -4), new(cosine, 0, -sine), new(0, 1, 0), out var frame)).IsTrue();
        ISurface3d support = operation == "skew-cone" ? new ConeSurface3d(frame, .8, Math.Atan(.05))
            : new SphereSurface3d(Frame3d.Identity.Translate(new(.125, .08, .04)), 3);
        var replacement = SurfaceConverter.ToRecord(support);
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var row = 6 * i;
            var use = new BrepFaceUse(new(i), expected[row] != 0);
            await Assert.That(expected[row + 1]).IsEqualTo(0d);
            var found = i == moved.Index ? BrepOperations.GetLocalOffsetReach(input, use, [(moved, replacement)]) :
                body.GetLocalOffsetReach(use, [new(moved, support)]);
            await Assert.That(found is not null).IsTrue();
            await Assert.That(found!.Reach).IsEqualTo(expected[row + 2]).Within(1.5e-4).Because($"face {i}");
            await Assert.That(found.Shift).IsEqualTo(expected[row + 3]).Within(1.5e-4).Because($"face {i}");
            await Assert.That(Bits(found.ApartEdges)).IsEqualTo((ulong)expected[row + 4]).Because($"face {i}");
            var crossing = (ulong)expected[row + 5];
            await Assert.That(Bits(found.CrossingEdges) & crossing).IsEqualTo(crossing).Because($"face {i}");
            foreach (var edge in found.CrossingEdges.Where(edge => (crossing & (1UL << edge.Index)) == 0))
            {
                var adjacent = body.GetRadialEdgeUses(edge).ToArray();
                await Assert.That(operation).IsEqualTo("eccentric-sphere");
                await Assert.That(adjacent.Any(face => body.GetFace(face.Face).Plane is not null)).IsTrue();
                await Assert.That(adjacent.Any(face => face.Face == moved)).IsTrue();
            }
        }
    }

    /// <summary>Checks the interval certificate for a rotated and translated spherical and conical corner.</summary>
    [Test]
    public async Task Should_bound_a_rotated_mixed_corner_far_from_the_origin()
    {
        var axis = new Vector3d(1, 2, 3).Divide(Math.Sqrt(14));
        var radial = new Vector3d(0, 3, -2).Divide(Math.Sqrt(13));
        var normal = axis.Cross(radial);
        var origin = new Point3d(10000, -20000, 30000);
        await Assert.That(Frame3d.TryCreate(origin, radial, normal, out var frame)).IsTrue();
        var at = origin.Along(radial, 1).Along(axis, Math.Sqrt(8));
        const double slope = .05;
        var station = (-slope + Math.Sqrt(8 + 9 * slope * slope)) / (1 + slope * slope);
        var expected = double.Hypot(slope * station, station - Math.Sqrt(8));
        var cone = new OffsetSectionGeometry.AxialSupport(frame, 1, slope);
        var sphere = new SphereSurface3d(frame, 3);
        var reach = LocalOffsetQuadricSections.BoundCorner(at, new(origin, normal), new(cone), new(sphere), default);
        await Assert.That(reach).IsGreaterThanOrEqualTo(expected - 1e-8);
        await Assert.That(reach).IsLessThan(expected + 1e-8);
    }

    /// <summary>Writes no inferred meeting for a lamina and refuses a duplicate replacement before measuring.</summary>
    [Test]
    public async Task Should_distinguish_an_open_face_from_invalid_replacements()
    {
        var (raw, _) = await SolidCoreReference.ReadRecord(Fixture, Reference, "sheet-record");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(raw), validateTopology: true);
        var use = new BrepFaceUse(new(0), false);
        var replacement = new BrepFaceReplacement(new(0), new SphereSurface3d(Frame3d.Identity, 2));
        await Assert.That(body.GetLocalOffsetReach(use, [replacement])).IsNull();
        await Assert.That(() => body.GetLocalOffsetReach(use, [replacement, replacement])).Throws<ArgumentException>();
        await Assert.That(() => body.GetLocalOffsetReach(use, [], cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Checks a double root on the radical plane where two cylinders meet tangentially.</summary>
    [Test]
    public async Task Should_bound_the_tangent_meeting_on_the_radical_plane()
    {
        var bore = new CylinderSurface3d(Frame3d.Identity, 12);
        var round = new CylinderSurface3d(Frame3d.Identity.Translate(new(15.5, 0, 0)), 3.5);
        var radical = OffsetSectionGeometry.ReadRadicalPlane(bore, round)!.Value;
        var floor = new OffsetSectionGeometry.Plane(new Point3d(0, 0, 2), new Vector3d(0, 0, 1));
        var found = OffsetSectionGeometry.MeetCylinder(new(12.5, .25, 0), floor, radical, bore, 1e-6);
        var expected = Math.Sqrt(.5 * .5 + .25 * .25 + 4);
        await Assert.That(found.Reach).IsGreaterThanOrEqualTo(expected);
        await Assert.That(found.Reach).IsEqualTo(expected).Within(2e-6);
        await Assert.That(found.Crossing).IsFalse();
        await Assert.That(found.Apart).IsFalse();
    }

    /// <summary>Bounds normal sections and a corner on a paraboloid directly from its polynomial control net.</summary>
    [Test]
    public async Task Should_bound_planar_sections_of_a_polynomial_net()
    {
        double[] knots = [0, 0, 0, 1, 1, 1];
        var surface = new BSplineSurface(2, 2,
            [new(0, 0, 0), new(0, .5, 0), new(0, 1, .5), new(.5, 0, 0), new(.5, .5, 0), new(.5, 1, .5),
                new(1, 0, 1), new(1, .5, 1), new(1, 1, 1.5)], knots, knots);
        var net = new LocalOffsetSplineNet(surface);
        var plane = new Plane3d(new(.3, 0, 0), new(1, 0, 0));
        var oldEdge = new BSplineCurve(1, [new(0, 0, 0), new(0, 1, 0)], [0, 0, 1, 1]);
        const double tolerance = 1e-5;
        var edge = LocalOffsetSplineSections.BoundEdge(oldEdge, plane, net, tolerance, CancellationToken.None);
        var corner = LocalOffsetSplineSections.BoundCorner(new(.4, .4, 0), plane, new(new(0, .4, 0), new(0, 1, 0)), net, tolerance);
        var edgeDistance = double.Hypot(.3, .59);
        var cornerDistance = double.Hypot(.1, .17);
        await Assert.That(edge).IsGreaterThanOrEqualTo(edgeDistance);
        await Assert.That(edge).IsEqualTo(edgeDistance).Within(tolerance);
        await Assert.That(corner).IsGreaterThanOrEqualTo(cornerDistance);
        await Assert.That(corner).IsEqualTo(cornerDistance).Within(tolerance);
    }

    private static ISurface3d Replacement(string name, BrepFace source) => name switch
    {
        "local-raised" => new PlanarSurface3d(new(0, 0, 3.5), new(1, 0, 0), new(0, 1, 0)),
        "local-tilted" => new PlanarSurface3d(new(.5, 1, 3), new(1, 0, 0), new(0, Math.Cos(.3), Math.Sin(.3))),
        "local-apart" => new PlanarSurface3d(new(0, 0, 4), new(1, 0, 0), new(0, 1, 0)),
        "local-pyramid" => new PlanarSurface3d(new(0, .1 * Math.Sqrt(.5), 1 - .1 * Math.Sqrt(.5)), new(1, 0, 0), new(0, 1, 1)),
        "local-cylinder" => new CylinderSurface3d(Frame3d.Identity.Translate(new(0, 0, -1)), 2.4),
        "local-round-plane" or "local-net-plane" => new PlanarSurface3d(new(19.9, 0, 0), new(0, 1, 0), new(0, 0, 1)),
        "local-net-tilted-floor" => new PlanarSurface3d(new(15, 15, -.2), new(1, 0, -.05), new(0, 1, 0)),
        "local-round-separated" => new PlanarSurface3d(new(20.1, 0, 0), new(0, 1, 0), new(0, 0, 1)),
        "local-round-cylinder" => new CylinderSurface3d(Frame3d.Identity.Translate(new(15, 15, -1)), 5.1),
        "local-parallel-cylinders" => new CylinderSurface3d(Frame3d.Identity.Translate(new(
            ((CylinderSurface3d)source.NurbsForm.RecognizeAnalyticSupport(0)!).Frame.Origin.X < 0 ? -1 : 1, 0, -1)), 2),
        _ => throw new InvalidOperationException("Unexpected replacement case."),
    };

    private static ulong Bits(IEnumerable<BrepEdgeId> edges)
    {
        var value = 0UL;
        foreach (var edge in edges)
            value |= 1UL << edge.Index;
        return value;
    }
}
