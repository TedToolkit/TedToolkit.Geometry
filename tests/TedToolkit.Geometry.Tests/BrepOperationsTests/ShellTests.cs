using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class ShellTests
{
    /// <summary>Compares cap openings on a through-holed plate when its displaced side and bore walls cross or touch.</summary>
    [Test]
    [Arguments("shell-crossing")]
    [Arguments("shell-clear")]
    [Arguments("shell-tangent")]
    [Arguments("shell-closed-crossing")]
    [Arguments("notch-thin")]
    [Arguments("notch-touch")]
    [Arguments("notch-crossing")]
    public async Task Should_resolve_crossing_wall_loops_when_shelling_a_holed_plate(string name)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord("crossing_offset_loops", "TEDTOOLKIT_CROSSING_OFFSET_LOOPS_REFERENCE", name + "-input");
        var row = observations[name];
        var original = BrepConverter.FromSolidCoreRecord(raw);
        BrepFaceId[] opening = row[2] >= 0 ? [new((int)row[2])] : [];
        if (row[0] != 0)
        {
            await Assert.That(() => BrepOperations.Shell(original, row[1], opening)).Throws<BrepOffsetWallsTouchException>();
            return;
        }
        var record = BrepOperations.Shell(original, row[1], opening);
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length))
            .IsEqualTo(((int)row[3], (int)row[4], (int)row[5]));
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, opening.Length == 0 ? 1 : 0));
        await Assert.That(result.GetVolume(1e-7)).IsEqualTo(row[7]).Within(5e-5);
        await Assert.That(result.GetSurfaceArea(1e-7)).IsEqualTo(row[6]).Within(5e-5);
        var geometry = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(geometry.IsValid).IsTrue().Because(string.Join(", ", geometry.Findings));
        if (name == "shell-crossing")
        {
            var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(exchanged, new BrepTessellationOptions(.025, maximumEdgeLength: 6)));
            await Assert.That(mesh.OpenEdges).IsEqualTo(0);
            await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        }
    }

    /// <summary>Compares signed walls and face openings with the pinned Rust solid shell.</summary>
    [Test]
    [Arguments("inward-closed", -1d, 0)]
    [Arguments("inward-one-open", -1d, 1)]
    [Arguments("inward-two-open", -1d, 2)]
    [Arguments("outward-closed", 1d, 0)]
    [Arguments("outward-one-open", 1d, 1)]
    [Arguments("outward-two-open", 1d, 2)]
    [Arguments("inward-opposite-walls", -1d, 4)]
    [Arguments("outward-opposite-walls", 1d, 4)]
    public async Task Should_preserve_opening_planes_and_close_the_wall(string scenario, double thickness, int openings)
    {
        var source = BrepConverter.ToRecord(Box());
        var before = JsonSerializer.Serialize(source);
        var open = openings == 4 ? new BrepFaceId[] { new(2), new(3), new(4), new(5) } : [new(1), new(3)];
        var record = BrepOperations.Shell(source, thickness, open.AsSpan(0, openings));
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(exchanged);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((openings == 4 ? 2 : 1, openings == 0 ? 1 : 0));
        await CheckNativeShell(body, (await Native())[scenario]);
    }

    /// <summary>Checks that the offset intersects oblique support planes at their full wall distance.</summary>
    [Test]
    [Arguments("oblique-inward", -.5, 55.5)]
    [Arguments("oblique-outward", .5, 91.5)]
    public async Task Should_construct_mitered_walls_on_an_oblique_prism(string scenario, double thickness, double volume)
    {
        Point3d a = new(10, -20, 30), b = new(18, -20, 30), c = new(10, -14, 30);
        var source = BrepPrimitives.CreateLinearSweep(
            [new LineSegment3d(a, b).ToBSplineCurve(), new LineSegment3d(b, c).ToBSplineCurve(),
                new LineSegment3d(c, a).ToBSplineCurve()], new(0, 0, 1), 4);
        var record = BrepOperations.Shell(BrepConverter.ToRecord(source), thickness);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(record);
        await Assert.That(solid.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That(solid.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-7);
        await CheckNativeShell(solid, (await Native())[scenario]);
    }

    /// <summary>Rejects a wall that consumes the cavity and a selection that removes every wall.</summary>
    [Test]
    [Arguments("no-room", -4d, 0)]
    [Arguments("all-open", -1d, 6)]
    public async Task Should_refuse_when_the_wall_or_cavity_is_missing(string scenario, double thickness, int count)
    {
        var source = BrepConverter.ToRecord(Box());
        var faces = Enumerable.Range(0, count).Select(index => new BrepFaceId(index)).ToArray();
        await Assert.That((await Native())[scenario][0]).IsEqualTo(0d);
        await Assert.That(() => BrepOperations.Shell(source, thickness, faces)).Throws<InvalidOperationException>();
    }

    /// <summary>Rejects invalid distances and ambiguous opening IDs before constructing walls.</summary>
    [Test]
    public async Task Should_refuse_invalid_thickness_or_face_selection()
    {
        var source = BrepConverter.ToRecord(Box());
        await Assert.That((await Native())["invalid"][0]).IsEqualTo(0d);
        await Assert.That(() => BrepOperations.Shell(source, 0, [new(1)])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.Shell(source, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.Shell(source, 1, [new(6)])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.Shell(source, 1, [new(1), new(1)])).Throws<ArgumentException>();
    }

    /// <summary>Exits before offset construction when cancellation is requested.</summary>
    [Test]
    public async Task Should_observe_requested_cancellation()
    {
        using var canceled = new CancellationTokenSource();
        canceled.Cancel();
        var source = BrepConverter.ToRecord(Box());
        await Assert.That(() => BrepOperations.Shell(source, 1, cancellationToken: canceled.Token))
            .Throws<OperationCanceledException>();
    }

    /// <summary>Checks concentric sphere walls, pole locations and material measure against the pinned shell.</summary>
    [Test]
    [Arguments("sphere-inward", -1d)]
    [Arguments("sphere-outward", 1d)]
    public async Task Should_shell_a_sphere_about_its_original_center(string scenario, double thickness)
    {
        var center = new Point3d(2, 3, 4);
        var source = BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(center.OffsetFrom(default)), 5);
        var result = ReadRoundTrip(BrepOperations.Shell(BrepConverter.ToRecord(source), thickness));
        var expected = (await NativeRound())[scenario];
        await CheckNativeShell(result, expected, vertexStart: 9, measureTolerance: 1e-5);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 1));
        foreach (var face in result.Faces.ToArray())
        {
            var domain = face.Surface.ActiveSurfaceBounds;
            var point = face.Surface.Evaluate(domain.U.Evaluate(.18), domain.V.Evaluate(.72));
            var radius = point.OffsetFrom(center).Length;
            await Assert.That(Math.Min(Math.Abs(radius - 5), Math.Abs(radius - 5 - thickness))).IsLessThan(1e-9);
        }
    }

    /// <summary>Checks complete cylindrical walls, open cap rims and exact coaxial rim curves.</summary>
    [Test]
    [Arguments("cylinder-inward", -1d, "closed")]
    [Arguments("cylinder-outward", 1d, "closed")]
    [Arguments("cylinder-top-inward", -1d, "top")]
    [Arguments("cylinder-top-outward", 1d, "top")]
    [Arguments("cylinder-both-inward", -1d, "both")]
    [Arguments("cylinder-both-outward", 1d, "both")]
    [Arguments("cylinder-side-inward", -1d, "side")]
    [Arguments("cylinder-side-outward", 1d, "side")]
    public async Task Should_shell_a_cylinder_with_selected_openings(string scenario, double thickness, string openings)
    {
        var source = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 10);
        BrepFaceId[] open = openings switch
        {
            "top" => [new(2)],
            "both" => [new(1), new(2)],
            "side" => [new(0)],
            _ => [],
        };
        var result = ReadRoundTrip(BrepOperations.Shell(BrepConverter.ToRecord(source), thickness, open));
        var expected = (await NativeRound())[scenario];
        await CheckNativeShell(result, expected, vertexStart: 9, measureTolerance: 1e-5);
        await Assert.That(result.GetMaterialCensus()).IsEqualTo(((int)expected[7], (int)expected[8]));
        var rims = result.Edges.ToArray().Where(edge => edge.StartVertex == edge.EndVertex).ToArray();
        await Assert.That(rims.Length).IsEqualTo(4);
        foreach (var edge in rims)
        {
            var first = edge.Curve.Evaluate(edge.Interval.Min);
            var radius = Math.Sqrt(first.X * first.X + first.Y * first.Y);
            foreach (var station in new[] { .13, .47, .82 })
            {
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(station));
                await Assert.That(Math.Sqrt(point.X * point.X + point.Y * point.Y)).IsEqualTo(radius).Within(1e-9);
                await Assert.That(point.Z).IsEqualTo(first.Z).Within(1e-9);
            }
        }
    }

    /// <summary>Checks that a top opening follows its face and axis in a moved cylinder.</summary>
    [Test]
    public async Task Should_keep_an_open_rim_on_its_rotated_cap_plane()
    {
        await Assert.That(Frame3d.TryCreateFromStep(new(11, -25, 19), new(1, 2, 3), new(2, -1, 0), out var frame)).IsTrue();
        var source = BrepPrimitives.CreateCylinder(frame, 5, 10);
        var body = ReadRoundTrip(BrepOperations.Shell(BrepConverter.ToRecord(source), -1, [new(2)]));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(Math.PI * (25 * 10 - 16 * 9)).Within(1e-5);
        var topRadii = body.Edges.ToArray().Where(edge => edge.StartVertex == edge.EndVertex)
            .Select(edge => frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Min)))
            .Where(point => Math.Abs(point.Z - 10) < 1e-8)
            .Select(point => Math.Sqrt(point.X * point.X + point.Y * point.Y)).Order().ToArray();
        await Assert.That(topRadii.Length).IsEqualTo(2);
        await Assert.That(topRadii[0]).IsEqualTo(4d).Within(1e-8);
        await Assert.That(topRadii[1]).IsEqualTo(5d).Within(1e-8);
    }

    /// <summary>Reports a collapsed cavity or a sphere with its only face open as an unavailable wall.</summary>
    [Test]
    [Arguments("sphere-no-room", true, -5d, false, 1)]
    [Arguments("sphere-open", true, -1d, true, 2)]
    [Arguments("cylinder-no-room", false, -5d, false, 1)]
    public async Task Should_refuse_round_solids_with_no_wall_or_cavity(string scenario, bool sphere, double thickness,
        bool open, int refusal)
    {
        var body = sphere ? BrepPrimitives.CreateSphere(Frame3d.Identity, 5)
            : BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 10);
        var native = (await NativeRound())[scenario];
        var openings = open ? new BrepFaceId[] { new(0) } : [];
        await Assert.That(native[0]).IsEqualTo(0d);
        await Assert.That(native[1]).IsEqualTo((double)refusal);
        await Assert.That(() => body.Shell(thickness, openings)).Throws<InvalidOperationException>();
    }

    /// <summary>Checks the true normal offset of a conic flank and its exact disk intersections.</summary>
    [Test]
    [Arguments("frustum-top-inward", -1d, 1)]
    [Arguments("frustum-top-outward", 1d, 1)]
    [Arguments("frustum-closed-inward", -1d, 0)]
    [Arguments("frustum-both-outward", 1d, 2)]
    public async Task Should_shell_a_frustum_with_exact_circular_rims(string scenario, double thickness, int openings)
    {
        var source = BrepPrimitives.CreateCone(Frame3d.Identity, 5, 3, 10);
        var open = new BrepFaceId[] { new(2), new(1) };
        var result = ReadRoundTrip(BrepOperations.Shell(BrepConverter.ToRecord(source), thickness, open.AsSpan(0, openings)));
        await CheckNativeShell(result, (await NativeCapped())[scenario], measureTolerance: 1e-4);
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, openings == 0 ? 1 : 0));
        var rims = result.Edges.ToArray().Where(edge => edge.StartVertex == edge.EndVertex).ToArray();
        await Assert.That(rims.Length).IsEqualTo(4);
        foreach (var edge in rims)
        foreach (var station in new[] { .17, .39, .67 })
        {
            var point = edge.Curve.Evaluate(edge.Interval.Evaluate(station));
            var radial = double.Hypot(point.X, point.Y);
            var original = 5 - .2 * point.Z;
            var displaced = original + thickness * double.Hypot(1, .2);
            await Assert.That(Math.Min(Math.Abs(radial - original), Math.Abs(radial - displaced))).IsLessThan(1e-9);
        }
    }

    /// <summary>Checks concentric caps, the annular opening, and retention of the cut plane.</summary>
    [Test]
    [Arguments("dome-open-inward", -2d, 0d, 1)]
    [Arguments("dome-open-outward", 2d, 0d, 1)]
    [Arguments("dome-closed-inward", -2d, 0d, 0)]
    [Arguments("dome-closed-outward", 2d, 0d, 0)]
    [Arguments("high-cap-open-inward", -2d, 8d, 1)]
    [Arguments("dome-flat-wall", -2d, 0d, 2)]
    public async Task Should_shell_a_spherical_cap(string scenario, double thickness, double level, int opening)
    {
        var source = BrepPrimitives.CreateSphericalCapCell(Frame3d.Identity, 20, level, Brep.DefaultTolerance);
        BrepFaceId[] open = opening == 0 ? [] : [new(2 - opening)];
        var body = ReadRoundTrip(BrepOperations.Shell(BrepConverter.ToRecord(source), thickness, open));
        await CheckNativeShell(body, (await NativeCapped())[scenario], measureTolerance: 1e-4);
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, opening == 0 ? 1 : 0));
        if (opening == 1)
        {
            var annulus = body.Faces.ToArray().Single(face => face.Loops.Length == 2);
            var rimUses = annulus.Loops.ToArray().Select(loop => body.GetLoop(loop).GetTrim(0)).ToArray();
            foreach (var trim in rimUses)
            {
                var edge = body.GetEdge(trim.Edge!.Value);
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(.31));
                await Assert.That(point.Z).IsEqualTo(level).Within(1e-9);
                var radius = point.OffsetFrom(default).Length;
                await Assert.That(Math.Min(Math.Abs(radius - 20), Math.Abs(radius - 20 - thickness))).IsLessThan(1e-9);
            }
        }
    }

    /// <summary>Rejects an inward wall when the displaced sphere and cut plane leave no cavity.</summary>
    [Test]
    public async Task Should_refuse_a_dome_whose_inward_wall_consumes_the_cavity()
    {
        var source = BrepPrimitives.CreateSphericalCapCell(Frame3d.Identity, 20, 0, Brep.DefaultTolerance);
        var expected = (await NativeCapped())["dome-no-room"];
        await Assert.That(expected[0]).IsEqualTo(0d);
        await Assert.That(expected[1]).IsEqualTo(1d);
        await Assert.That(() => source.Shell(-11)).Throws<InvalidOperationException>();
    }

    private static Brep Box() => BrepPrimitives.CreateBox(Frame3d.Identity, 8, 6, 4);

    private static Brep ReadRoundTrip(BrepRecord record)
    {
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(exchanged);
    }

    private static async Task CheckNativeShell(Brep body, double[] expected, int vertexStart = 7, double measureTolerance = 1e-7)
    {
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[3]);
        var openEdges = Enumerable.Range(0, body.Edges.Length).Count(i => body.GetRadialEdgeUses(new(i)).Length == 1);
        await Assert.That(openEdges).IsEqualTo((int)expected[4]);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected[5]).Within(measureTolerance);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(expected[6]).Within(measureTolerance);
        var vertices = body.Vertices.ToArray();
        for (var i = vertexStart; i < expected.Length; i += 3)
        {
            var point = new Point3d(expected[i], expected[i + 1], expected[i + 2]);
            await Assert.That(vertices.Min(vertex => vertex.Point.OffsetFrom(point).Length)).IsLessThan(1e-8);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("planar_solid_shell", "TEDTOOLKIT_PLANAR_SOLID_SHELL_REFERENCE");

    private static Task<IReadOnlyDictionary<string, double[]>> NativeRound() =>
        SolidCoreReference.ReadObservations("round_solid_shell", "TEDTOOLKIT_ROUND_SOLID_SHELL_REFERENCE");

    private static Task<IReadOnlyDictionary<string, double[]>> NativeCapped() =>
        SolidCoreReference.ReadObservations("capped_analytic_shell", "TEDTOOLKIT_CAPPED_ANALYTIC_SHELL_REFERENCE");
}
