using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class FaceRefinementReportTests
{
    private static readonly Point2d[] Square = [new(0, 0), new(1, 0), new(1, 1), new(0, 1)];
    private static readonly double[] Linear = [0, 0, 1, 1];
    private static readonly double[] Quadratic = [0, 0, 0, 1, 1, 1];
    private const double Height = .03;

    /// <summary>Compares retained structured mesh error and missing probes with the native sag report.</summary>
    [Test]
    [Arguments("budget-met", false)]
    [Arguments("budget-exceeded", false)]
    [Arguments("missing-shared-probes", true)]
    public async Task Should_report_native_sag_and_probe_coverage_when_budget_is_exhausted(string name, bool signed)
    {
        var native = (await ReadNative())[name];
        ISurface3d surface = signed
            ? new HomogeneousBSplineSurface(1, 1,
                [new(default, 1), new(new(0, 1, 0), 1), new(new(-1, 0, 0), -1), new(new(-1, -1, 0), -1)], Linear, Linear)
            : new BSplineSurface(2, 1, [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0),
                new(1, 0, Height), new(1, 1, Height)], Quadratic, Linear);
        var grid = signed ? new FaceChartGrid([], [new(0, 1, 2), new(0, 2, 3)])
            : new FaceChartGrid([new(.5, .5)], [new(0, 1, 4), new(1, 2, 4), new(2, 3, 4), new(3, 0, 4)]);
        var held = Square.Select(p => surface.Evaluate(p.X, p.Y)).ToArray();
        var sag = new StructuredMeshSag(Sample, (_, _) => false);
        var refined = sag.Apply(Square, held, grid, native[0], 0, flip: false)!;
        var report = sag.MeasureLimit(0, Square, held, refined, native[0], thinning: null)!.Value;
        await Compare(report, native);
        var reason = FaceRefinementLimitReason.PointBudget;
        if (signed)
            reason |= FaceRefinementLimitReason.ParameterResolution;
        await Assert.That(report.Reason).IsEqualTo(reason);
        await Assert.That(report.GridThinning).IsNull();

        StructuredMeshSag.Sample? Sample(Point2d p)
        {
            try
            {
                var (position, du, dv) = surface.EvaluateWithDerivatives(p.X, p.Y);
                return new(position, SurfaceMeshSizing.TryNormal(du, dv, out var normal) ? normal : null);
            }
            catch (ArithmeticException)
            {
                return null;
            }
        }
    }

    /// <summary>Checks the native line counts, retained endpoints, and independent grid cap diagnostic.</summary>
    [Test]
    [Arguments("oversize-square")]
    [Arguments("oversize-strip")]
    [Arguments("below-cap")]
    public async Task Should_record_only_a_grid_that_lost_lines(string name)
    {
        var native = (await ReadNative())[name];
        var u = Enumerable.Range(0, (int)native[1]).Select(i => (double)i).ToArray();
        var v = Enumerable.Range(0, (int)native[2]).Select(i => (double)i).ToArray();
        var thinning = NurbsMeshGrid.ThinFaceGrid(ref u, ref v, (int)native[0]);
        await Assert.That(u.Length).IsEqualTo((int)native[3]);
        await Assert.That(v.Length).IsEqualTo((int)native[4]);
        await Assert.That(u[0]).IsEqualTo(0d);
        await Assert.That(v[0]).IsEqualTo(0d);
        await Assert.That(u[^1]).IsEqualTo(native[1] - 1);
        await Assert.That(v[^1]).IsEqualTo(native[2] - 1);
        if (name == "below-cap")
        {
            await Assert.That(thinning).IsNull();
            return;
        }
        var expected = new BrepFaceGridThinning((int)native[1], (int)native[2], (int)native[3], (int)native[4]);
        var sag = new StructuredMeshSag(p => new(new(p.X, p.Y, 0), new Vector3d(0, 0, 1)), (_, _) => false);
        var held = Square.Select(p => new Point3d(p.X, p.Y, 0)).ToArray();
        var grid = new FaceChartGrid([], [new(0, 1, 2), new(0, 2, 3)]);
        var limited = sag.Apply(Square, held, grid, .02, 2, flip: false)!;
        var report = sag.MeasureLimit(5, Square, held, limited, .02, thinning)!.Value;
        await Assert.That(report.Face).IsEqualTo(5);
        await Assert.That(report.Reason).IsEqualTo(FaceRefinementLimitReason.GridThinned);
        await Assert.That(report.GridThinning.GetValueOrDefault()).IsEqualTo(expected);
        await Assert.That(report.IsWithinChordTolerance == true).IsTrue();
    }

    /// <summary>Checks that the public mesh keeps a structured cap report when its final facets meet the chord tolerance.</summary>
    [Test]
    public async Task Should_return_a_verified_chord_result_for_the_retained_structured_face()
    {
        var native = (await ReadNative())["budget-met"];
        var surface = new SplineSurfaceRecord(2, 1,
            [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, Height), new(1, 1, Height)],
            [.. Quadratic], [.. Linear], []);
        Coordinate3[] sites = [default, new(1, 0, Height), new(1, 1, Height), new(0, 1, 0)];
        var edges = new EdgeRecord[4];
        var trims = new TrimRecord[4];
        for (var i = 0; i < sites.Length; i++)
        {
            var next = (i + 1) % sites.Length;
            var (a, b) = (sites[i], sites[next]);
            CurveRecord edge = i % 2 == 0
                ? new SplineCurveRecord(2, [a, new(.5, a.Y, 0), b], [.. Quadratic], [])
                : new SegmentRecord(a, b);
            edges[i] = new(edge, 0, 1, i, next, false, null);
            trims[i] = new(i, null, false, new SplineCurve2dRecord(1,
                [new(Square[i].X, Square[i].Y), new(Square[next].X, Square[next].Y)], [.. Linear]));
        }
        var body = new BrepRecord(BrepRecord.CurrentVersion, [.. sites.Select(p => new VertexRecord(p, null))],
            [.. edges], [new([.. trims])], [new(surface, [0], false, null)], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        var mesh = BrepTessellator.TessellateAll(body, new BrepTessellationOptions(native[0])
        {
            UseStructuredFaceGrids = true,
            MaximumInteriorPointsPerFace = 1,
        });
        await Assert.That(mesh.Triangles.Length).IsEqualTo(4);
        await Assert.That(mesh.Vertices.Length).IsEqualTo(5);
        await Assert.That(mesh.EdgeVertices.All(e => e.Length == 2)).IsTrue();
        var report = mesh.FaceRefinementLimits.Single();
        await Assert.That(report.Reason).IsEqualTo(FaceRefinementLimitReason.PointBudget);
        await Compare(report, native);
    }

    private static async Task Compare(BrepFaceRefinementLimit report, double[] native)
    {
        await Assert.That(report.ChordTolerance.GetValueOrDefault()).IsEqualTo(native[0]);
        await Assert.That(report.MaximumChordError).IsEqualTo(native[1]).Within(1e-13);
        await Assert.That(report.UnmeasuredSampleCount).IsEqualTo((int)native[2]);
        await Assert.That(report.IsWithinChordTolerance).IsEqualTo((bool?)(native[3] == 1));
        await Assert.That(report.Reason.HasFlag(FaceRefinementLimitReason.PointBudget)).IsEqualTo(native[4] == 1);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() => SolidCoreReference.ReadObservations(
        "face_refinement_reports", "TEDTOOLKIT_FACE_REFINEMENT_REPORTS_REFERENCE");
}
