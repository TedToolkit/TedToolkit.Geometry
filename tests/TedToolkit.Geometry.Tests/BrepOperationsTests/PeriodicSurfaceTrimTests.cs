using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class PeriodicSurfaceTrimTests
{
    private const string Fixture = "periodic_surface_trims";
    private const string Reference = "TEDTOOLKIT_PERIODIC_SURFACE_TRIMS_REFERENCE";

    [Test]
    public async Task Should_trim_a_periodic_sheet_inside_its_original_chart()
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))["away"];
        await Assert.That(native[0]).IsEqualTo(1d);
        var output = BrepOperations.CreateTrimmedSurfaceSheet(Cylinder(false), [Boundary(60, 140, 1, 3)]);
        var body = await CheckSheet(output);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[6]).Within(2e-6);
    }

    [Test]
    [Arguments("crossing", false)]
    [Arguments("crossing", true)]
    [Arguments("single-side-hole", false)]
    [Arguments("single-side-hole", true)]
    [Arguments("crossed-hole", false)]
    [Arguments("crossed-hole", true)]
    public async Task Should_recover_spatial_trims_and_partition_the_same_faces_as_the_pinned_seam_split(string name, bool swap)
    {
        var direct = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        await Assert.That(direct[0]).IsEqualTo(0d);
        var seam = await CurvatureSampleReference.Read();
        var native = seam[name switch
        {
            "single-side-hole" => "periodic-face-seams-hole-positive",
            "crossed-hole" => "periodic-face-seams-hole-crossing",
            _ => "periodic-face-seams-crossed-cylinder",
        }];
        var outer = Boundary(-45, 45, 1, 3, reverse: swap);
        var surface = Cylinder(swap);
        var output = name switch
        {
            "single-side-hole" => BrepOperations.CreateTrimmedSurfaceSheet(surface, [outer, Boundary(15, 30, 1.5, 2.5, !swap)]),
            "crossed-hole" => BrepOperations.CreateTrimmedSurfaceSheet(surface, [outer, Boundary(-30, 15, 1.5, 2.5, !swap)]),
            _ => BrepOperations.CreateTrimmedSurfaceSheet(surface, [outer]),
        };
        var body = await CheckSheet(output);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[3]);
        var rings = body.Faces.ToArray().Select(face => face.Loops.Length).Order();
        await Assert.That(rings.SequenceEqual(name == "crossing" ? [1, 1] : native.Skip(4).Take(2).Select(x => (int)x))).IsTrue();
        var incidences = Enumerable.Range(0, body.Edges.Length).Select(i => body.GetRadialEdgeUses(new(i)).Length).Order();
        await Assert.That(incidences.SequenceEqual(native.Skip(name == "crossing" ? 4 : 6).Select(n => (int)n))).IsTrue();
        var seams = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => body.GetRadialEdgeUses(id).Length == 2).ToArray();
        var expectedLength = name == "crossed-hole" ? 1d : 2d;
        await Assert.That(seams.Sum(id => body.GetEdgeLength(id))).IsEqualTo(expectedLength).Within(1e-8);
        foreach (var id in seams)
        {
            var first = body.GetRadialEdgeUses(id)[0];
            var second = body.GetRadialEdgeUses(id)[1];
            await Assert.That(first.Face).IsNotEqualTo(second.Face);
            await Assert.That(first.IsUpper).IsNotEqualTo(second.IsUpper);
        }
        var holeDegrees = name == "crossed-hole" ? 45 : name == "single-side-hole" ? 15 : 0;
        var area = 2 * Math.PI - 2 * holeDegrees * (Math.PI / 180);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(2e-5);
    }

    [Test]
    [Arguments("", false)]
    [Arguments("", true)]
    [Arguments("-staggered", false)]
    [Arguments("-staggered", true)]
    [Arguments("-holed", false)]
    [Arguments("-holed", true)]
    public async Task Should_trim_a_torus_across_both_seams_like_the_pinned_partition(string suffix, bool swap)
    {
        var reference = await CurvatureSampleReference.Read();
        var native = reference[$"periodic-face-seams-both-axes{suffix}"];
        var geometry = reference[$"periodic-face-seams-both-axes-geometry{suffix}"];
        var support = SurfaceOfRevolution3d.CreateTorus(Frame3d.Identity, 5, 1).ToBSplineSurface();
        var surface = (SplineSurfaceRecord)SurfaceConverter.ToRecord(swap ? support.SwapUV() : support);
        Point2d[] outline = suffix == "-staggered"
            ? [new(-45, -45), new(-15, -45), new(-15, 15), new(45, 15), new(45, 45), new(-45, 45)]
            : [new(-45, -45), new(45, -45), new(45, 45), new(-45, 45)];
        var outside = TorusBoundary(outline, swap);
        var output = suffix == "-holed"
            ? BrepOperations.CreateTrimmedSurfaceSheet(surface, [outside, TorusBoundary([
                new(15, 15), new(15, 30), new(30, 30), new(30, 15)], swap)])
            : BrepOperations.CreateTrimmedSurfaceSheet(surface, [outside]);

        var body = await CheckSheet(output);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[4]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[5]);
        var seams = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => body.GetRadialEdgeUses(id).Length == 2).ToArray();
        await Assert.That(seams.Length).IsEqualTo((int)geometry[1]);
        var incidence = new int[body.Vertices.Length];
        foreach (var id in seams)
        {
            var edge = body.GetEdge(id);
            incidence[edge.StartVertex!.Value.Index]++;
            incidence[edge.EndVertex!.Value.Index]++;
            var uses = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses[0].Face).IsNotEqualTo(uses[1].Face);
            await Assert.That(uses[0].IsUpper).IsNotEqualTo(uses[1].IsUpper);
        }
        await Assert.That(incidence.Max()).IsEqualTo((int)geometry[0]);
        var lengths = seams.Select(id => body.GetEdgeLength(id)).Order().ToArray();
        for (var i = 0; i < lengths.Length; i++)
            await Assert.That(lengths[i]).IsEqualTo(geometry[i + 2]).Within(1e-5);

        var area = Math.PI / 2 * (5 * Math.PI / 2 + Math.Sqrt(2));
        if (suffix == "-staggered")
            area -= Math.PI / 3 * (5 * Math.PI / 3 + Math.Sin(Math.PI / 12) + Math.Sqrt(.5));
        if (suffix == "-holed")
        {
            area -= Math.PI / 12 * (5 * Math.PI / 12 + Math.Sin(Math.PI / 6) - Math.Sin(Math.PI / 12));
            var loops = body.Faces.ToArray().Select(face => face.Loops.Length).Order();
            await Assert.That(loops.SequenceEqual(native.Skip(6).Select(count => (int)count))).IsTrue();
        }
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(2e-5);
    }

    private static ImmutableArray<CurveRecord> TorusBoundary(Point2d[] outline, bool reverse)
    {
        var curves = new BSplineCurve[outline.Length];
        for (var i = 0; i < curves.Length; i++)
        {
            var a = outline[i];
            var b = outline[(i + 1) % curves.Length];
            var sweep = a.Y == b.Y;
            var from = (sweep ? a.X : a.Y) * Math.PI / 180;
            var to = (sweep ? b.X : b.Y) * Math.PI / 180;
            var (sin, cos) = Math.SinCos((sweep ? a.Y : a.X) * Math.PI / 180);
            var frame = Frame3d.Identity.Translate(new(0, 0, sin));
            if (!sweep && !Frame3d.TryCreate(new(5 * cos, 5 * sin, 0), new(cos, sin, 0), new(0, 0, 1), out frame))
                throw new ArithmeticException("The torus tube frame could not be constructed.");
            var arc = new CircularArc3d(new(frame, sweep ? 5 + cos : 1), Math.Min(from, to), Math.Max(from, to)).ToBSplineCurve();
            curves[i] = from < to ? arc : arc.Reverse();
        }
        return reverse ? [.. curves.Reverse().Select(curve => CurveConverter.ToRecord(curve.Reverse()))]
            : [.. curves.Select(CurveConverter.ToRecord)];
    }

    private static SplineSurfaceRecord Cylinder(bool swap)
    {
        var surface = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 2, 4).ToBSplineSurface();
        return (SplineSurfaceRecord)SurfaceConverter.ToRecord(swap ? surface.SwapUV() : surface);
    }

    private static ImmutableArray<CurveRecord> Boundary(double start, double end, double low, double high, bool reverse = false)
    {
        var from = start * Math.PI / 180;
        var to = end * Math.PI / 180;
        var bottom = Arc(low);
        var top = Arc(high);
        BSplineCurve[] ring =
        [
            bottom,
            new LineSegment3d(bottom.Evaluate(bottom.DomainEnd), top.Evaluate(top.DomainEnd)).ToBSplineCurve(),
            top.Reverse(),
            new LineSegment3d(top.Evaluate(top.DomainStart), bottom.Evaluate(bottom.DomainStart)).ToBSplineCurve(),
        ];
        return reverse ? [.. ring.Reverse().Select(curve => CurveConverter.ToRecord(curve.Reverse()))]
            : [.. ring.Select(CurveConverter.ToRecord)];

        BSplineCurve Arc(double height) => new CircularArc3d(
            new(Frame3d.Identity.Translate(new(0, 0, height)), 2), from, to).ToBSplineCurve();
    }

    private static async Task<Brep> CheckSheet(BrepRecord record)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(", ", report.Findings.ToArray()));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02) { RefineSurfaceInterior = true });
        await Assert.That(mesh.GetFacesWithTriangles(body.Faces.Length).All(covered => covered)).IsTrue();
        return body;
    }
}
