using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class SurfaceChartAlignmentTests
{
    private const double Tol = 1e-7;
    private const double A = .4;
    private const double B = 6.55;
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    public async Task Should_count_torus_tube_quarters_and_snap_roundoff_at_the_seam()
    {
        var rust = await ReadRust();
        const double seam = 1.9108289509806595;
        var torus = new TorusFaceLabel(default, 2.5, 1.8, 0);
        var index = 0;
        for (var k = 0; k < 4; k++)
        {
            var start = seam + k * (Math.PI / 2);
            var on = k * (Math.PI / 2);
            await Count(start, Math.Tau + start, Tol);
            await Count(-start, Math.Tau - start, Tol);
            await Count(on, on + Math.Tau, 0);
        }
        var near = Math.PI / 2 - 1e-9;
        var shortOf = Math.PI / 2 - 1e-5;
        await Count(0, Math.Tau * (1 + .5e-9), 0);
        await Count(near, near + Math.Tau, 1e-6);
        await Count(shortOf, shortOf + Math.Tau, 1e-6);
        await Count(seam, seam + Math.PI, Tol);
        await Count(0, Math.PI, 0);
        await Assert.That(index).IsEqualTo(rust["tube-counts"].Length);

        var cylinder = new CylinderFaceLabel(Frame(new(1, 2, 3), X, Y), 21.2);
        index = 0;
        foreach (var start in new[] { Math.Tau - 2e-12, -2.2e-12, Math.Tau + 2e-12 })
        {
            var face = new AnalyticFaceChart(cylinder, new(start, 0, start + Math.Tau, 10));
            var aligned = SurfaceChartAlignment.Align([face], [], 2e-5)[0];
            await Assert.That(aligned).IsEqualTo(face);
            var form = SurfaceSplineForm.Create(aligned.Label, aligned.Domain, 2e-5);
            var expected = new ParameterInterval(rust["snap"][index++], rust["snap"][index++]);
            await Assert.That(form.ModeledDomain.U).IsEqualTo(expected);
            await Assert.That(form.Spline.DomainU).IsEqualTo((expected.Min, expected.Max));
        }

        async Task Count(double start, double end, double tolerance)
        {
            var chart = new AnalyticFaceChart(torus, new(0, start, Math.PI / 2, end));
            await Assert.That(SurfaceChartAlignment.GetQuarterCount(chart, tolerance, alongTube: true))
                .IsEqualTo((int)rust["tube-counts"][index++]);
        }
    }

    [Test]
    public async Task Should_rotate_joined_opposite_axes_and_share_one_edge_parameterization()
    {
        var rust = await ReadRust();
        var common = new Circle3d(Frame(new(0, 0, 1), X, Y), 2);
        AnalyticFaceChart[] original =
        [
            new(new CylinderFaceLabel(default, 2), new(A, 0, B, 1)),
            new(new CylinderFaceLabel(Frame(new(0, 0, 2), X, new(0, -1, 0)), 2), new(Math.Tau - B, 0, Math.Tau - A, 1)),
        ];
        var charts = SurfaceChartAlignment.Align(original, [new(common, [0, 1])], Tol);
        var forms = new SurfaceSplineForm[2];
        for (var i = 0; i < charts.Length; i++)
        {
            await Assert.That(SurfaceChartAlignment.GetQuarterCount(original[i], Tol)).IsEqualTo(5);
            await Assert.That(SurfaceChartAlignment.GetQuarterCount(charts[i], Tol)).IsEqualTo(4);
            var rotated = ((CylinderFaceLabel)charts[i].Label).Frame;
            await AssertVector(rotated.XAxis, rust["common-frame"], i * 7 + 1, "native common X");
            await AssertVector(rotated.YAxis, rust["common-frame"], i * 7 + 4, "native common Y");
            forms[i] = SurfaceSplineForm.Create(charts[i].Label, charts[i].Domain, Tol);
            await GeometryAssert.Close(forms[i].Spline.DomainU.Start, rust["common-grid"][i * 4 + 2], "native support start");
            await GeometryAssert.Close(forms[i].Spline.DomainU.End, rust["common-grid"][i * 4 + 3], "native support end");
        }

        var record = MakeBands(forms, charts, out var trimData);
        for (var i = 0; i < trimData.Length; i++)
            await GeometryAssert.Close(trimData[i], rust["common-trims"][i], "native shared pcurve");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);

        var shared = body.GetEdge(new(1));
        foreach (var fraction in new[] { 0d, .17, .5, .83, 1 })
        {
            var t = fraction == 1 ? shared.Interval.Max : shared.Interval.Min + fraction * shared.Interval.Length;
            var point = shared.Curve.Evaluate(t);
            foreach (var use in new[] { (Face: 0, Use: 2), (Face: 1, Use: 0) })
            {
                var face = body.GetFace(new(use.Face));
                var uv = UvCurveConverter.ToKernel((UvCurveRecord)record.Loops[use.Face].Trims[use.Use].ParameterCurve).Evaluate(t);
                await GeometryAssert.Close(Distance(face.Surface.Evaluate(uv.X, uv.Y), point), 0, "shared lift");
            }
        }
        await GeometryAssert.Close(body.GetSurfaceArea(relativeTolerance: 1e-10), 4 * (B - A), "two-band area");
        var mesh = BrepTessellator.TessellateAll(record, 64);
        var sharedSamples = mesh.EdgeVertices[1];
        await Assert.That(sharedSamples.Length).IsGreaterThan(2);
        for (var face = 0; face < 2; face++)
        {
            var indices = mesh.Triangles.Where(t => t.Face == face).SelectMany(t => new[] { t.A, t.B, t.C }).ToHashSet();
            await Assert.That(sharedSamples.All(indices.Contains)).IsTrue().Because("the faces use the same sampled vertex indices");
        }
    }

    [Test]
    public async Task Should_use_the_tube_end_when_it_matches_a_neighbouring_axis_grid()
    {
        var rust = await ReadRust();
        const double start = .5;
        const double end = 6.55;
        const double phase = .1;
        var torus = new TorusFaceLabel(default, 5, 1.5, phase);
        var tube = new AnalyticFaceChart(torus, new(0, start, 1, end));
        var pipe = new AnalyticFaceChart(new CylinderFaceLabel(TubeFrame(phase + end - Math.Tau), 1.5), new(0, 0, 1.2, 1));
        var circle = new Circle3d(TubeFrame(.7), 1.5);
        var aligned = SurfaceChartAlignment.Align([tube, pipe], [new(circle, [0, 1])], Tol);
        var turned = (TorusFaceLabel)aligned[0].Label;
        var native = rust["tube-end"];
        await Assert.That(native[0]).IsEqualTo(0d).Because("the native begin candidate misses the pipe grid");
        await Assert.That(native[1]).IsEqualTo(1d).Because("the native end candidate fits the pipe grid");
        await Assert.That(aligned[1]).IsEqualTo(pipe);
        await GeometryAssert.Close(turned.TubeStartRadians, native[2], "selected tube phase");
        await GeometryAssert.Close(aligned[0].Domain.Min.Y, native[3], "rephased tube start");
        await GeometryAssert.Close(aligned[0].Domain.Max.Y, native[4], "rephased tube end");
        await Assert.That(SurfaceChartAlignment.GetQuarterCount(aligned[0], Tol, alongTube: true)).IsEqualTo(4);
        var form = SurfaceSplineForm.Create(turned, aligned[0].Domain, Tol);
        var old = new TorusSurface3d(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians);
        foreach (var v in new[] { start, 2d, 4d, end })
        {
            var mapped = form.ToSplineParameters(new(.37, v - (end - Math.Tau)));
            await GeometryAssert.Close(Distance(old.Evaluate(.37, v), form.Spline.Evaluate(mapped.X, mapped.Y)), 0, "same torus point");
        }

        await CheckEdge("tube", circle, new(-.6, .4), [tube], rust);
        await CheckEdge("axis-preference", circle, new(-.6, .4), [tube, pipe], rust);
        var theta = .63;
        var reversed = new Circle3d(Frame(new(0, 0, 3), new(Math.Cos(theta), Math.Sin(theta), 0),
            new(Math.Sin(theta), -Math.Cos(theta), 0)), 2);
        await CheckEdge("axis-opposed", reversed, new(-.5, .75),
            [new(new CylinderFaceLabel(default, 2), new(0, 0, 1, 1))], rust);

        const double deviation = 5e-10;
        var slightlyTilted = new Circle3d(Frame(new(5, 0, 0), new(Math.Cos(deviation), Math.Sin(deviation), 0), Z), 1.5);
        await Assert.That(SurfaceChartAlignment.TryAlignCircle(slightlyTilted, [tube], Tol, out var preserved, out var shift)).IsTrue();
        foreach (var angle in new[] { -.6, 0d, .4 })
            await GeometryAssert.Close(Distance(preserved.Evaluate(angle + shift), slightlyTilted.Evaluate(angle)), 0,
                "aligning a near tube circle preserves its plane");

        var offCenter = new Circle3d(Frame(new(5, 0, .01), X, Z), 1.5);
        await Assert.That(SurfaceChartAlignment.TryAlignCircle(offCenter, [tube, pipe], Tol, out var refused, out var rejectedShift)).IsFalse();
        await Assert.That(refused).IsEqualTo(offCenter);
        await Assert.That(rejectedShift).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_preserve_fixed_groups_and_align_incompatible_ones_separately()
    {
        var cylinder = new CylinderFaceLabel(default, 2);
        AnalyticFaceChart first = new(cylinder, new(A, 0, A + Math.Tau, 1));
        AnalyticFaceChart second = new(cylinder, new(.7, 0, .7 + Math.Tau, 1));
        var circle = new Circle3d(default, 2);
        var turns = SurfaceChartAlignment.Align([first, second], [new(circle, [0, 1])], Tol);
        for (var i = 0; i < 2; i++)
        {
            await Assert.That(turns[i].Domain.U).IsEqualTo(new ParameterInterval(0, Math.Tau));
            var normal = ((CylinderFaceLabel)turns[i].Label).Frame.XAxis;
            await GeometryAssert.Close(Math.Atan2(normal.Y, normal.X), i == 0 ? A : .7, "independent start");
        }
        var profile = new BSplineCurve(1, [default, new(2, 0, 1)], [0, 0, 1, 1]);
        var unturnable = new RevolutionFaceLabel(new(profile, default, Z, default));
        AnalyticFaceChart anchor = new(unturnable, new(0, 0, Math.Tau, 1));
        var locked = SurfaceChartAlignment.Align([first, anchor], [new(circle, [0, 1])], Tol);
        await Assert.That(locked[0]).IsEqualTo(first);
        await Assert.That(locked[1]).IsEqualTo(anchor);

        var placed = new RevolutionFaceLabel(new(profile, default, Z,
            new(new(4, -1, 2), new(-2, 0, 0), new(1, 2, 0), new(0, 0, 3))));
        var frame = (await ReadRust())["revolution-frame"];
        await Assert.That(SurfaceChartAlignment.TryGetFrame(placed, out var result)).IsTrue();
        await AssertVector(new(result.Origin.X, result.Origin.Y, result.Origin.Z), frame, 0, "placed origin");
        await AssertVector(result.XAxis, [-1, 0, 0], 0, "normalized native reference");
        await AssertVector(result.ZAxis, [0, 0, -1], 0, "native sweep orientation");
        Action invalid = () => SurfaceChartAlignment.Align([first], [new(circle, [0, 1])], Tol);
        await Assert.That(invalid).Throws<ArgumentException>();
    }

    private static BrepRecord MakeBands(SurfaceSplineForm[] forms, AnalyticFaceChart[] charts, out double[] trimData)
    {
        var vertices = Enumerable.Range(0, 3).SelectMany(z => new[] { new VertexRecord(Position(A, z), null), new(Position(B, z), null) })
            .ToImmutableArray();
        var edges = ImmutableArray.CreateBuilder<EdgeRecord>(7);
        for (var z = 0; z < 3; z++)
        {
            var ring = new CircleRecord(new(0, 0, z), new(1, 0, 0), new(0, 1, 0), 2);
            edges.Add(BrepConverter.WithAnalyticEdgeForm(new(ring, A, B, 2 * z, 2 * z + 1, false, null), charts, Tol));
        }
        for (var i = 0; i < 4; i++)
            edges.Add(new(new SegmentRecord(vertices[i].Point, vertices[i + 2].Point), 0, 1, i, i + 2, false, null));
        var loops = ImmutableArray.CreateBuilder<LoopRecord>(2);
        var faces = ImmutableArray.CreateBuilder<FaceRecord>(2);
        for (var index = 0; index < forms.Length; index++)
        {
            var form = forms[index];
            int[] extent = [index, 4 + 2 * index, index + 1, 3 + 2 * index];
            var trims = ImmutableArray.CreateBuilder<TrimRecord>(4);
            for (var i = 0; i < 4; i++)
            {
                var edge = edges[extent[i]];
                if (!BrepConverter.TryRecoverExactParameterCurve(form.Spline, edge, out var uv, Tol, form.ModeledDomain))
                    throw new InvalidOperationException($"Face {index} edge {extent[i]} has no exact parameter curve.");
                trims.Add(new(extent[i], null, i >= 2, uv));
            }
            loops.Add(new(trims.MoveToImmutable()));
            faces.Add(BrepConverter.CreateAnalyticFace(form, [index]));
        }
        trimData = [.. GetTrim(loops[0].Trims[2]), .. GetTrim(loops[1].Trims[0])];
        return new(BrepRecord.CurrentVersion, vertices, edges.MoveToImmutable(), loops.MoveToImmutable(), faces.MoveToImmutable(),
            [new([new(0, false), new(1, false)], [])], [new(true, false, [new(0, false)])]);

        static IEnumerable<double> GetTrim(TrimRecord use)
        {
            var spline = (SplineCurve2dRecord)use.ParameterCurve;
            return spline.Knots.Concat(spline.Controls.SelectMany(cp => new[] { cp.X, cp.Y }));
        }
    }

    private static async Task CheckEdge(string name, Circle3d circle, ParameterInterval range, AnalyticFaceChart[] faces,
        IReadOnlyDictionary<string, double[]> rust)
    {
        await Assert.That(SurfaceChartAlignment.TryAlignCircle(circle, faces, Tol, out var aligned, out var shift)).IsTrue();
        var reference = rust[name];
        await GeometryAssert.Close(range.Min + shift, reference[0], name + " angular start");
        await GeometryAssert.Close(range.Max + shift, reference[1], name + " angular end");
        await AssertVector(aligned.Frame.XAxis, reference, 4, name + " X");
        await AssertVector(aligned.Frame.YAxis, reference, 7, name + " Y");
        var shape = new CircleRecord(Coordinates(circle.Center), Coordinates(circle.Frame.XAxis), Coordinates(circle.Frame.YAxis), circle.Radius);
        var edge = BrepConverter.WithAnalyticEdgeForm(new(shape, range.Min, range.Max, 0, 1, true, new(2, 1)), faces, Tol);
        await Assert.That(edge.IsRayTraversalReversed).IsTrue();
        await Assert.That(edge.MassAttribute).IsEqualTo(new MassAttributeRecord(2, 1));
        await GeometryAssert.Close(edge.Start, reference[2], name + " spline start");
        await GeometryAssert.Close(edge.End, reference[3], name + " spline end");
        var record = new BrepRecord(BrepRecord.CurrentVersion,
            [new(Coordinates(circle.Evaluate(range.Min)), null), new(Coordinates(circle.Evaluate(range.Max)), null)],
            [edge], [], [], [new([], [0])], [new(true, false, [new(0, false)])]);
        var curve = BrepConverter.ToKernel(record, validateTopology: true).GetEdge(new(0)).Curve;
        for (var number = 0; number < 3; number++)
        {
            var t = number switch { 0 => edge.Start, 1 => edge.Start + (edge.End - edge.Start) * .37, _ => edge.End };
            var jet = curve.EvaluateJet(t, number == 2 ? SplineKnotSide.Left : SplineKnotSide.Right);
            await AssertVector(new(jet.Position.X, jet.Position.Y, jet.Position.Z), reference, 10 + 6 * number, name + " Rust point");
            await AssertVector(jet.FirstDerivative, reference, 13 + 6 * number, name + " Rust spline derivative");
        }
    }
    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("surface_chart_alignment", "TEDTOOLKIT_SURFACE_CHART_ALIGNMENT_SOLIDCORE_REFERENCE");

    private static Frame3d TubeFrame(double phase)
    {
        var (s, c) = Math.SinCos(phase);
        return Frame(new(5, 0, 0), new(c, 0, s), new(-s, 0, c));
    }

    private static Frame3d Frame(Point3d center, Vector3d x, Vector3d y) =>
        Frame3d.TryCreate(center, x, y, out var frame) ? frame : throw new InvalidOperationException("Invalid test frame.");

    private static Coordinate3 Position(double angle, double height) => new(2 * Math.Cos(angle), 2 * Math.Sin(angle), height);
    private static Coordinate3 Coordinates(Point3d point) => new(point.X, point.Y, point.Z);
    private static Coordinate3 Coordinates(Vector3d vector) => new(vector.X, vector.Y, vector.Z);
    private static double Distance(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);

    private static async Task AssertVector(Vector3d actual, double[] expected, int offset, string name)
    {
        await GeometryAssert.Close(actual.X, expected[offset], name + " X");
        await GeometryAssert.Close(actual.Y, expected[offset + 1], name + " Y");
        await GeometryAssert.Close(actual.Z, expected[offset + 2], name + " Z");
    }
}
