using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class WholeBodySweepTests
{
    private const string Fixture = "whole_body_sweep";
    private const string Reference = "TEDTOOLKIT_WHOLE_BODY_SWEEP_REFERENCE";

    [Test]
    [Arguments("box-axis", 0, 0, 1)]
    [Arguments("box-negative", 0, -1, 0)]
    [Arguments("box-diagonal", 1, 2, 3)]
    [Arguments("box-grazing", 1, 1, 0)]
    [Arguments("cylinder-axis", 0, 0, 1)]
    public async Task Should_match_existing_exterior_silhouettes_from_the_native_sweep_scene(string name, int x, int y, int z)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[$"{name}-silhouettes"];
        var source = name == "cylinder-axis"
            ? BrepPrimitives.CreateCylinder(Frame3d.Identity, 1.5, 3)
            : BrepPrimitives.CreateBox(Frame3d.Identity, 3, 7, 2);
        var silhouette = source.GetSweepSilhouetteEdges(new(x, y, z));
        await Assert.That(native[0]).IsEqualTo(1);
        await Assert.That(silhouette.Length).IsEqualTo((int)native[1]);
        await Assert.That(source.Faces.Length).IsEqualTo((int)native[2]);
        var edges = silhouette.Select(source.GetEdge).ToList();
        for (var i = 3; i < native.Length; i += 3)
        {
            Point3d witness = new(native[i], native[i + 1], native[i + 2]);
            var match = edges.FindIndex(edge => edge.Curve.DropPoint(witness,
                new(InitialParameter: edge.Interval.Midpoint), edge.Interval).Solution is { Distance: < 1e-8 });
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"native silhouette through {witness}");
            edges.RemoveAt(match);
        }
    }

    [Test]
    public async Task Should_classify_sheet_boundaries_and_leave_wires_out()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 7, 2);
        var sheet = source.CopyTranslatedSweepEnd(new(source, faces: [new(0)]), new(0, 0, 2)).Body;
        var wire = source.CopyTranslatedSweepEnd(new(source, edges: [new(0)]), new(0, 0, 20)).Body;
        var combined = BrepStitcher.Compose([sheet, wire]);
        var outline = combined.GetSweepSilhouetteEdges(new(0, 0, 1));
        await Assert.That(outline.Length).IsEqualTo(4);
        await Assert.That(outline.All(edge => combined.IsLaminaEdge(edge))).IsTrue();
    }

    [Test]
    [Arguments("box-axis", 0, 0, 1)]
    [Arguments("box-negative", 0, -1, 0)]
    [Arguments("box-diagonal", 1, 2, 3)]
    [Arguments("box-grazing", 1, 1, 0)]
    public async Task Should_match_the_native_planar_translational_sweep(string name, int x, int y, int z)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 7, 2);
        var direction = new Vector3d(x, y, z);
        if (!direction.TryNormalizeDirection(out var unit))
            throw new ArgumentException("The test direction must be nonzero.");
        await AssertNativeSweep(name, source, unit.Scale(4));
    }

    [Test]
    [Arguments("sphere-axis", 0, 0, 1)]
    [Arguments("sphere-negative", 0, 0, -1)]
    [Arguments("sphere-oblique", 1, 2, 3)]
    [Arguments("sphere-side", 1, 0, 0)]
    [Arguments("cylinder-axis", 0, 0, 1)]
    [Arguments("cylinder-axis-short", 0, 0, 1)]
    [Arguments("cylinder-axis-tall", 0, 0, 1)]
    [Arguments("cylinder-negative", 0, 0, -1)]
    [Arguments("cylinder-oblique", 1, 2, 3)]
    [Arguments("cylinder-side", 1, 0, 0)]
    public async Task Should_match_the_native_whole_sweep_of_curved_faces(string name, int x, int y, int z)
    {
        var height = name switch
        {
            "cylinder-axis-short" => 2,
            "cylinder-axis-tall" => 5,
            _ => 3,
        };
        var source = name.StartsWith("sphere", StringComparison.Ordinal)
            ? BrepPrimitives.CreateSphere(Frame3d.Identity, 1.5)
            : BrepPrimitives.CreateCylinder(Frame3d.Identity, 1.5, height);
        if (name == "sphere-side")
            source = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(source), validateTopology: true);
        var direction = new Vector3d(x, y, z);
        if (!direction.TryNormalizeDirection(out var unit))
            throw new ArgumentException("The test direction must be nonzero.");
        await AssertNativeSweep(name, source, unit.Scale(4), curved: true);
    }

    [Test]
    [Arguments("bowl-sheet", false, false)]
    [Arguments("bowl-holed", true, false)]
    [Arguments("bowl-remapped", false, true)]
    public async Task Should_match_the_native_whole_sweep_of_spline_sheets(string name, bool hole, bool remap)
    {
        var source = TrimmedFaceSilhouetteTests.HoledBowl(withHole: hole, remapChart: remap);
        var displacement = new Vector3d(1, 2, 3).Scale(4 / Math.Sqrt(14));
        await AssertNativeSweep(name, source, displacement, curved: true);
    }

    [Test]
    [Arguments("free-edge")]
    [Arguments("parallel-edge")]
    [Arguments("isolated-point")]
    [Arguments("mixed-box-wire")]
    [Arguments("planar-sheet")]
    public async Task Should_match_the_native_whole_sweep_of_open_topology(string name)
    {
        Point3d first = new(12, 15, 0);
        var last = name == "parallel-edge" ? new Point3d(12, 15, 2) : new Point3d(15, 15, 0);
        var wire = new Brep([new(first), new(last)],
            [new(new LineSegment3d(first, last), new(0, 1), new(0), new(1))], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var source = name switch
        {
            "isolated-point" => new Brep([new(new Point3d(12, 8, 1))], [], [], [],
                [new(new(0), [], [], new(0))], [new(true, [new(0)])]),
            "mixed-box-wire" => BrepStitcher.Compose([BrepPrimitives.CreateBox(Frame3d.Identity, 3, 7, 2), wire]),
            "planar-sheet" => BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 3, 7),
            _ => wire,
        };
        await AssertNativeSweep(name, source, new(0, 0, 4));
    }

    [Test]
    [Arguments("intersect-contact", 0, 0, 0, 3, false)]
    [Arguments("intersect-partial", -1, 0, 0, 2, false)]
    [Arguments("intersect-inside", 1, 3, 0, 2, false)]
    [Arguments("intersect-through", -1, 3, 0, 4, false)]
    [Arguments("intersect-attached", -1, 3, 0, 0, false)]
    [Arguments("intersect-box-through", -1, 3, 0, 4, false)]
    [Arguments("intersect-rail-through", 1, 3, -1, 1, true)]
    [Arguments("intersect-rail-inside", 1, 3, 0, 1, true)]
    [Arguments("intersect-rail-boundary", 0, 3, 0, 0, true)]
    public async Task Should_merge_intersecting_swept_topology_like_the_native_union(
        string name, int x, int y, int z, int endX, bool point)
    {
        var profile = name == "intersect-box-through"
            ? BrepPrimitives.CreateBox(Frame3d.Identity, 3, 7, 2)
            : BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 3, 7);
        Point3d first = new(x, y, z);
        Point3d last = new(endX, y, z);
        var lower = point
            ? new Brep([new(first)], [], [], [], [new(new(0), [], [], new(0))], [new(true, [new(0)])])
            : new Brep([new(first), new(last)], [new(new LineSegment3d(first, last), new(0, 1), new(0), new(1))],
                [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var result = await AssertNativeSweep(name, BrepStitcher.Compose([profile, lower]), new(0, 0, 4));
        if (name != "intersect-rail-through")
            return;
        var exterior = result!.Shells.ToArray().Single(shell => !shell.WireEdges.IsEmpty);
        var rail = result.GetEdge(exterior.WireEdges[0]);
        await Assert.That(exterior.Faces.IsEmpty).IsFalse();
        await Assert.That(result.Loops.ToArray().Any(loop => loop.Vertex == rail.EndVertex)).IsTrue();
    }

    [Test]
    [Arguments("intersect-rail-sphere-pole", 0d, 0d)]
    [Arguments("intersect-rail-sphere-off-axis", .75, .5)]
    public async Task Should_imprint_a_rail_on_the_swept_spherical_boundary(string name, double x, double y)
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 1.5);
        var point = new Brep([new(new Point3d(x, y, -3))], [], [], [],
            [new(new(0), [], [], new(0))], [new(true, [new(0)])]);
        var body = await AssertNativeSweep(name, BrepStitcher.Compose([sphere, point]), new(0, 0, 4), curved: true);
        var shell = body!.Shells.ToArray().Single(use => use.WireEdges.Length == 1);
        await Assert.That(shell.Faces.IsEmpty).IsFalse();
    }

    [Test]
    [Arguments("merge-sphere-offset", -2d, 2d, .5, 0d)]
    [Arguments("merge-sphere-seam", -2d, 2d, 0d, 0d)]
    [Arguments("merge-sphere-cap", -2d, 2d, .5, -.75)]
    [Arguments("merge-sphere-outside", 1.30, 2d, 1.32, 0d)]
    public async Task Should_merge_a_swept_sheet_with_a_spherical_body(string name, double x0, double x1, double y, double z)
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 1.5);
        Point3d start = new(x0, y, z);
        Point3d end = new(x1, y, z);
        var wire = new Brep([new(start), new(end)],
            [new(new LineSegment3d(start, end), new(0, 1), new(0), new(1))], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        await AssertNativeSweep(name, BrepStitcher.Compose([sphere, wire]), new(0, 0, 4), curved: true);
    }

    [Test]
    public async Task Should_trim_a_cylindrical_swept_sheet_against_planar_swept_faces()
    {
        var plate = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 3, 7);
        var circle = new Circle3d(Frame3d.Identity.Translate(new(1.5, 3.5, 0)), 2);
        var wire = CreateCircularWire(circle);
        await AssertNativeSweep("merge-cylinder-sheet", BrepStitcher.Compose([plate, wire]), new(0, 0, 4), curved: true);
    }

    [Test]
    [Arguments("merge-coincident-sphere", 0d, 4d)]
    [Arguments("merge-coincident-sphere-negative", 0d, -4d)]
    [Arguments("merge-coincident-cylinder", 1d, 4d)]
    [Arguments("merge-coincident-cylinder-extension", 4d, 4d)]
    public async Task Should_resolve_coincident_ruled_sheets_like_solidcore(string name, double elevation, double travel)
    {
        var primary = elevation == 0 ? BrepPrimitives.CreateSphere(Frame3d.Identity, 1.5)
            : BrepPrimitives.CreateCylinder(Frame3d.Identity, 1.5, 3);
        var wire = CreateCircularWire(new(Frame3d.Identity.Translate(new(0, 0, elevation)), 1.5));
        var source = BrepStitcher.Compose([primary, wire]);
        var swept = await AssertNativeSweep(name, source, new(0, 0, travel), curved: true);
        if (swept is not null)
        {
            await Assert.That(primary.TrySweepBody(new(0, 0, travel), out var stock)).IsTrue();
            await Assert.That(swept.GetSurfaceArea()).IsEqualTo(stock!.GetSurfaceArea()).Within(1e-8);
            await Assert.That(swept.GetVolume()).IsEqualTo(stock.GetVolume()).Within(1e-8);
        }
    }

    private static Brep CreateCircularWire(Circle3d circle) =>
        new([new(circle.Evaluate(0))], [new(circle, new(0, Math.Tau), new(0), new(0))], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);

    [Test]
    [Arguments("merge-partial-sphere-circle", -.5, 4d, true)]
    [Arguments("merge-partial-sphere-arc", -.5, 4d, false)]
    [Arguments("merge-partial-sphere-negative", .5, -4d, false)]
    [Arguments("merge-partial-sphere-forward-refusal", .5, 4d, false)]
    [Arguments("merge-coincident-sphere-arc", 0d, 4d, false)]
    [Arguments("merge-touch-sphere-arc", 4d, 4d, false)]
    public async Task Should_preserve_the_exposed_part_of_a_coincident_curved_sweep(string name, double z, double travel, bool closed)
    {
        var primary = BrepPrimitives.CreateSphere(Frame3d.Identity, 1.5);
        var circle = new Circle3d(Frame3d.Identity.Translate(new(0, 0, z)), 1.5);
        var wire = closed ? CreateCircularWire(circle) : CreateArcWire(circle);
        await AssertNativeSweep(name, BrepStitcher.Compose([primary, wire]), new(0, 0, travel), curved: true);
    }

    private static Brep CreateArcWire(Circle3d circle)
    {
        var curve = new CircularArc3d(circle, double.DegreesToRadians(10), double.DegreesToRadians(100)).ToBSplineCurve();
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        return new([new(curve.Evaluate(domain.Min)), new(curve.Evaluate(domain.Max))], [new(curve, domain, new(0), new(1))],
            [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
    }

    private static async Task<Brep?> AssertNativeSweep(string name, Brep source, Vector3d displacement, bool curved = false)
    {
        var fixture = name == "intersect-box-through" ? "whole_body_sweep_through_current" : Fixture;
        var observations = await SolidCoreReference.ReadObservations(fixture, Reference);
        var native = observations[$"{name}-result"];
        var nativeRecord = observations[$"{name}-record"];
        var succeeded = curved ? source.TrySweepBody(displacement, out var swept) :
            source.TrySweepPlanarBody(displacement, out swept);
        await Assert.That(succeeded).IsEqualTo(native[0] == 1);
        if (!succeeded)
        {
            await Assert.That(swept).IsNull();
            return null;
        }
        var body = swept!;
        if (observations.TryGetValue($"{name}-boundary", out var boundary))
            await AssertNondegenerateBoundary(body, native, boundary);
        else
        {
            await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
            await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        }
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        var measureTolerance = curved ? 2e-5 : 1e-7;
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(native[4]).Within(measureTolerance);
        await Assert.That(body.GetVolume()).IsEqualTo(native[5]).Within(measureTolerance);
        await Assert.That(body.Regions.Length).IsEqualTo((int)nativeRecord[1]);
        await Assert.That(body.Shells.Length).IsEqualTo((int)nativeRecord[2]);
        var vertices = body.Vertices.ToArray().Select(vertex => vertex.Point).ToList();
        for (var i = 6; i < native.Length; i += 3)
        {
            Point3d point = new(native[i], native[i + 1], native[i + 2]);
            var match = vertices.FindIndex(candidate => candidate.OffsetFrom(point).Length < (curved ? 2e-5 : 1e-8));
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"native vertex {point}");
            vertices.RemoveAt(match);
        }
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var portable = nativeRecord[0] == 1;
        if (portable)
            record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: portable);
        await Assert.That(restored.Faces.Length).IsEqualTo(body.Faces.Length);
        await Assert.That(restored.Edges.Length).IsEqualTo(body.Edges.Length);
        await Assert.That(restored.GetSurfaceArea()).IsEqualTo(native[4]).Within(measureTolerance);
        await Assert.That(restored.GetVolume()).IsEqualTo(native[5]).Within(measureTolerance);
        if (portable)
        {
            var mesh = curved
                ? BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.015) { RefineSurfaceInterior = true })
                : BrepTessellator.TessellateAll(record);
            await Assert.That(mesh.GetSurfaceArea()).IsEqualTo(native[4]).Within(curved ? .03 * native[4] : 1e-7);
        }
        return body;
    }

    private static async Task AssertNondegenerateBoundary(Brep body, double[] native, double[] boundary)
    {
        const double resolution = 1e-8;
        var degenerate = (int)boundary[0];
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1] - degenerate);
        await Assert.That((int)boundary[1]).IsEqualTo((int)native[2]);
        var points = Enumerable.Range(0, (int)native[3]).Select(index => ReadPoint(native, 6 + 3 * index)).ToArray();
        var reference = Enumerable.Range(0, (int)boundary[1])
            .Select(index => (ReadPoint(boundary, 2 + 6 * index), ReadPoint(boundary, 5 + 6 * index)));
        var managed = body.Edges.ToArray().Select(edge =>
            (edge.Curve.Evaluate(edge.Interval.Min), edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left)));
        await Assert.That(Spans(reference).SetEquals(Spans(managed))).IsTrue();

        // Compare both representations at every known vertex on a straight edge.
        HashSet<(int, int)> Spans(IEnumerable<(Point3d First, Point3d Last)> segments)
        {
            var pieces = new HashSet<(int, int)>();
            foreach (var (first, last) in segments)
            {
                var offset = last.OffsetFrom(first);
                if (!offset.TryGetLengthAndDirection(out var length, out var unit) || length <= resolution)
                    continue;
                var cuts = Enumerable.Range(0, points.Length).Select(index =>
                {
                    var step = points[index].OffsetFrom(first);
                    return (Index: index, Along: step.Dot(unit), Across: step.Cross(unit).Length);
                }).Where(cut => cut.Along >= -resolution && cut.Along <= length + resolution && cut.Across <= resolution)
                    .OrderBy(cut => cut.Along).ToArray();
                for (var i = 1; i < cuts.Length; i++)
                {
                    var a = cuts[i - 1].Index;
                    var b = cuts[i].Index;
                    pieces.Add((Math.Min(a, b), Math.Max(a, b)));
                }
            }
            return pieces;
        }

        static Point3d ReadPoint(double[] row, int index) => new(row[index], row[index + 1], row[index + 2]);
    }

    [Test]
    public async Task Should_keep_disjoint_swept_components_separate()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 7, 2);
        var pair = BrepStitcher.Compose([box, box.Translate(new(30, 0, 0))]);
        var displacement = new Vector3d(1, 2, 3);
        var singleSucceeded = box.TrySweepPlanarBody(displacement, out var single);
        var pairSucceeded = pair.TrySweepPlanarBody(displacement, out var swept);
        await Assert.That(singleSucceeded && pairSucceeded).IsTrue();
        await Assert.That(swept!.GetMaterialCensus().SolidCount).IsEqualTo(2);
        await Assert.That(swept.Faces.Length).IsEqualTo(2 * single!.Faces.Length);
        await Assert.That(swept.GetVolume()).IsEqualTo(2 * single.GetVolume()).Within(1e-8);
        BrepConverter.ToRecordWithRadialUses(swept).ValidateTopology(requireMatchingTrimParameters: true);
    }

    [Test]
    public async Task Should_refuse_a_short_translation_and_a_support_that_needs_a_new_outline()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 7, 2);
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 1.5);
        await Assert.That(box.TrySweepPlanarBody(new(0, 0, box.Tolerance), out _)).IsFalse();
        await Assert.That(sphere.TrySweepPlanarBody(new(0, 0, 4), out _)).IsFalse();
    }
}
