using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class SurfaceParameterLoopTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly ParameterInterval Unit = new(0, 1);
    private static readonly ParameterInterval Turn = new(0, Math.Tau);
    private static readonly ParameterInterval Meridian = new(-Math.PI / 2, Math.PI / 2);
    private static readonly double[] Fractions = [0, .125, .375, .625, .875, 1];

    [Test]
    public async Task Should_recover_a_seam_one_turn_apart_from_every_starting_occurrence()
    {
        var rust = await ReadRust();
        var cylinder = new CylinderSurface3d(default, 3);
        var lower = new Circle3d(default, 3);
        var upper = new Circle3d(Frame3d.Identity.Translate(new(0, 0, 4)), 3);
        var seam = new LineSegment3d(new(3, 0, 0), new(3, 0, 4));
        SurfaceParameterEdgeUse[] uses = [Use(lower, Turn), Use(seam, Unit), Use(upper, Turn, true), Use(seam, Unit, true)];
        for (var i = 0; i < uses.Length; i++)
        {
            SurfaceParameterEdgeUse[] rotated = [.. uses.Skip(i), .. uses.Take(i)];
            var recovered = await Compare($"cylinder-{i}", cylinder, rotated, rust, 1e-9);
            await AssertJunctions(rotated, recovered);
            await GeometryAssert.Close(SignedArea(recovered, rotated), 4 * Math.Tau, "one full cylinder period");
        }
    }

    [Test]
    public async Task Should_close_a_periodic_spline_cylinder_through_record_area_and_welded_mesh()
    {
        var rust = await ReadRust();
        var form = CylinderForm();
        var lowRecord = BrepConverter.WithAnalyticEdgeForm(new(
            new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 3), 0, Math.Tau, 0, 0, false, null));
        var highRecord = BrepConverter.WithAnalyticEdgeForm(new(
            new CircleRecord(new(0, 0, 4), new(1, 0, 0), new(0, 1, 0), 3), 0, Math.Tau, 1, 1, false, null));
        var seamRecord = new EdgeRecord(new SegmentRecord(new(3, 0, 0), new(3, 0, 4)), 0, 1, 0, 1, false, null);
        var (low, lowRange) = ConicSplineForm.Create(new Circle3d(default, 3), 0, Math.Tau);
        var (high, highRange) = ConicSplineForm.Create(new Circle3d(Frame3d.Identity.Translate(new(0, 0, 4)), 3), 0, Math.Tau);
        var seam = new LineSegment3d(new(3, 0, 0), new(3, 0, 4));
        SurfaceParameterEdgeUse[] uses = [Use(low, lowRange), Use(seam, Unit), Use(high, highRange, true), Use(seam, Unit, true)];
        var curves = await Compare("spline-cylinder", form.Spline, uses, rust, 1e-7, form.ModeledDomain);
        await AssertJunctions(uses, curves);
        await GeometryAssert.Close(SignedArea(curves, uses), 16, "quarter-arc chart area");

        EdgeRecord[] edges = [lowRecord, seamRecord, highRecord];
        var authored = new SplineCurve2dRecord(1, [new(8, 0), new(8, 4)], [0, 0, 1, 1]);
        ParameterLoopUse[] occurrences = [new(0), new(1, AuthoredCurve: authored), new(2, true), new(1, true)];
        if (!BrepConverter.TryRecoverExactParameterLoop(form.Spline, edges, occurrences, out var loop, faceDomain: form.ModeledDomain))
            throw new InvalidOperationException("The periodic cylinder has a portable boundary loop.");
        for (var i = 0; i < occurrences.Length; i++)
        {
            await Assert.That(loop.Trims[i].Edge).IsEqualTo(occurrences[i].Edge);
            await Assert.That(loop.Trims[i].IsReversed).IsEqualTo(occurrences[i].IsReversed);
            var recordCurve = UvCurveConverter.ToKernel((UvCurveRecord)loop.Trims[i].ParameterCurve);
            foreach (var fraction in Fractions)
            {
                var expected = Along(curves[i], false, fraction);
                var actual = Along(recordCurve, false, fraction);
                await GeometryAssert.Close(double.Hypot(actual.X - expected.X, actual.Y - expected.Y), 0, "portable loop occurrence");
            }
        }
        var record = new BrepRecord(BrepRecord.CurrentVersion, [new(new(3, 0, 0), null), new(new(3, 0, 4), null)],
            [.. edges], [loop],
            [BrepConverter.CreateAnalyticFace(form, [0])], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var decoded = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(decoded))).IsEqualTo(json);
        await GeometryAssert.Close(decoded.GetSurfaceArea(relativeTolerance: 1e-10), 12 * Math.Tau, "cylinder surface area");
        var mesh = BrepTessellator.TessellateAll(record, 64);
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
        await Assert.That(mesh.EdgeVertices[1].Length).IsGreaterThan(1);
        var meshIndices = mesh.Triangles.SelectMany(triangle => new[] { triangle.A, triangle.B, triangle.C }).ToHashSet();
        await Assert.That(mesh.EdgeVertices[1].All(meshIndices.Contains)).IsTrue();
        foreach (var point in mesh.Vertices)
            await GeometryAssert.Close(double.Hypot(point.X, point.Y), 3, "tessellated cylinder radius");
        Action missingEdge = () => BrepConverter.TryRecoverExactParameterLoop(form.Spline, edges, [new(3)], out _);
        await Assert.That(missingEdge).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_match_the_spherical_face_width_even_with_free_pole_coordinates()
    {
        var rust = await ReadRust();
        var sphere = new SphereSurface3d(default, 6);
        var seam = new Circle3d(Frame(default, X, Z), 6);
        for (var i = 0; i < 4; i++)
        {
            var range = i % 2 == 0 ? Meridian : new(Meridian.Min + 1e-9, Meridian.Max - 1e-9);
            SurfaceParameterEdgeUse[] uses = [Use(seam, range, i >= 2), Use(seam, range, i < 2)];
            var recovered = await Compare($"sphere-{i}", sphere, uses, rust, 1e-7);
            var first = recovered[0].Evaluate(0).X;
            var last = recovered[1].Evaluate(0).X;
            await GeometryAssert.Close(Math.Abs(first - last), Math.Tau, "full seam or near-poles");
            await Assert.That(SignedArea(recovered, uses)).IsGreaterThan(0);
        }

        var west = new Circle3d(Frame(default, new(0, -1, 0), Z), 6);
        Bounds2d[] boxes =
        [
            new(0, Meridian.Min, 1.5 * Math.PI, Meridian.Max),
            new(-Math.PI / 2, Meridian.Min, 0, Meridian.Max),
        ];
        for (var i = 0; i < boxes.Length; i++)
        {
            for (var flip = 0; flip < 2; flip++)
            {
                SurfaceParameterEdgeUse[] uses = [Use(seam, Meridian, flip != 0), Use(west, Meridian, flip == 0)];
                var recovered = await Compare($"lune-{2 * i + flip}", sphere, uses, rust, 1e-7, boxes[i]);
                var width = Math.Abs(recovered[0].Evaluate(0).X - recovered[1].Evaluate(0).X);
                await GeometryAssert.Close(width, boxes[i].Width, "modeled lune width");
            }
        }
    }

    [Test]
    public async Task Should_close_both_torus_periods_with_the_same_spatial_seams()
    {
        var rust = await ReadRust();
        var placed = Frame(new(1, 2, 3), new(0, .6, .8), new(0, -.8, .6));
        foreach (var (name, frame) in new[] { ("torus", Frame3d.Identity), ("placed-torus", placed) })
        {
            var torus = new TorusSurface3d(frame, 10, 2);
            var equator = new Circle3d(frame, 12);
            var tube = new Circle3d(Frame(frame.ToWorld(new Point3d(10, 0, 0)), frame.XAxis, frame.ZAxis), 2);
            SurfaceParameterEdgeUse[] uses = [Use(equator, Turn), Use(tube, Turn), Use(equator, Turn, true), Use(tube, Turn, true)];
            var recovered = await Compare(name, torus, uses, rust, 1e-9);
            await AssertJunctions(uses, recovered);
            await GeometryAssert.Close(SignedArea(recovered, uses), Math.Tau * Math.Tau, "both chart periods");
        }
    }

    [Test]
    public async Task Should_retain_authored_controls_and_place_periodic_loops_from_their_hulls()
    {
        var rust = await ReadRust();
        var cylinder = CylinderForm().Spline;
        var edge = new SurfaceBoundaryEdge(new LineSegment3d(new(3, 0, 0), new(3, 0, 4)), Unit);
        var cubic = new BSplineCurve2d(3, [new(3.5, .2), new(4.5625, .4), new(3.5, .6), new(3.5, .8)], [0, 0, 0, 0, 1, 1, 1, 1]);
        SurfaceParameterEdgeUse[] bowed = [new(edge, cubic), new(edge, Uv(new(3.5, .8), new(3.5, .2)))];
        var recovered = await Compare("authored-cubic", cylinder, bowed, rust, 1e-7);
        await Assert.That(ReferenceEquals(recovered[0], cubic)).IsTrue();
        foreach (var (name, a, b, gap) in new[]
        {
            ("authored-crossing", 3d, 5d, 0d), ("authored-overrun", 3.9996, 7.9996, 0d),
            ("authored-rounded", 3.99999985, 7.99999985, 5e-7),
        })
        {
            SurfaceParameterEdgeUse[] sides =
            [
                new(edge, Uv(new(a, .2), new(b, .2))), new(edge, Uv(new(b, .2), new(b, .8))),
                new(edge, Uv(new(b, .8), new(a, .8))), new(edge, Uv(new(a + gap, .8), new(a + gap, .2))),
            ];
            await Compare(name, cylinder, sides, rust, 1e-7);
        }

        var rational = new HomogeneousBSplineCurve2d(2, [new(new(4.3, .2), 1), new(new(2.35, .25), .5), new(new(10, 1.6), 2)],
            [0, 0, 0, 1, 1, 1]);
        var shifted = await Compare("authored-rational", cylinder,
            [new(edge, rational), new(edge, Uv(new(5, .8), new(4.3, .2)))], rust, 1e-7);
        var weighted = (HomogeneousBSplineCurve2d)shifted[0];
        await Assert.That(weighted.Knots.ToArray().SequenceEqual(rational.Knots.ToArray())).IsTrue();
        for (var i = 0; i < rational.ControlPoints.Length; i++)
        {
            var original = rational.ControlPoints[i];
            var translated = weighted.ControlPoints[i];
            await Assert.That(translated.Weight).IsEqualTo(original.Weight);
            await GeometryAssert.Close(translated.Numerator.X, original.Numerator.X - 4 * original.Weight, "weighted shift");
        }
        await Assert.That(rust["authored-interval"][0]).IsEqualTo(0d);
        var wrong = new BSplineCurve2d(1, [new(0, 0), new(0, 1)], [0, 0, 2, 2]);
        Action invalid = () => SurfaceParameterCurves.TryRecoverLoop(cylinder, [new(edge, wrong)], out _);
        await Assert.That(invalid).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_use_the_affine_patch_chart_and_honor_an_individual_edge_tolerance()
    {
        var rust = await ReadRust();
        var patch = new BSplineSurface(1, 1, [new(1, 2, 3), new(3, 6, 3), new(7, 2, 3), new(9, 6, 3)],
            [2, 2, 5, 5], [-1, -1, 3, 3]);
        var spline = new BSplineCurve(3, [new(2, 2.5, 3), new(6, 3, 3), new(2, 5, 3), new(7, 5, 3)], [0, 0, 0, 0, 1, 1, 1, 1]);
        await Compare("affine-patch", patch, [Use(spline, Unit)], rust, 1e-7);

        var plane = PlanarSurface3d.FromPoints(new(1, 2, 3), new(3, 2, 3), new(1, 2, 7));
        var off = new BSplineCurve(3, [new(1, 2, 3), new(2, 2.0001, 4), new(3, 2.0001, 5), new(4, 2, 6)], [0, 0, 0, 0, 1, 1, 1, 1]);
        var use = Use(off, Unit);
        await Assert.That(rust["face-reach"][0]).IsEqualTo(0d);
        await Assert.That(SurfaceParameterCurves.TryRecoverLoop(plane, [use], out var refused, 1e-5)).IsFalse();
        await Assert.That(refused).IsNull();
        await Compare("edge-reach", plane, [use with { EdgeTolerance = 2e-4 }], rust, 1e-5);
    }

    private static async Task<ICurve2d[]> Compare(string name, ISurface3d surface, SurfaceParameterEdgeUse[] uses,
        IReadOnlyDictionary<string, double[]> rust, double tolerance, Bounds2d? domain = null)
    {
        var reference = rust[name];
        await Assert.That(reference[0]).IsEqualTo(1d).Because(name);
        if (!SurfaceParameterCurves.TryRecoverLoop(surface, uses, out var result, tolerance, domain))
            throw new InvalidOperationException($"No parameter loop for {name}.");
        await Assert.That(result.Length).IsEqualTo(uses.Length).Because(name);
        await Assert.That(reference.Length).IsEqualTo(1 + result.Length * (2 + 4 * Fractions.Length));
        for (var i = 0; i < result.Length; i++)
        {
            var curve = UvCurveConverter.ToKernel(UvCurveConverter.ToRecord(result[i]));
            var k = 1 + i * (2 + 4 * Fractions.Length);
            await Assert.That(curve.DomainStart).IsEqualTo(reference[k++]).Because(name);
            await Assert.That(curve.DomainEnd).IsEqualTo(reference[k++]).Because(name);
            var edge = uses[i].Edge;
            foreach (var f in Fractions)
            {
                var t = edge.Interval.Evaluate(f);
                var side = f == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var (uv, slope) = curve.EvaluateWithDerivative(t, side);
                await GeometryAssert.Close(uv.X, reference[k++], name + " U");
                await GeometryAssert.Close(uv.Y, reference[k++], name + " V");
                await GeometryAssert.Close(slope.X, reference[k++], name + " U derivative");
                await GeometryAssert.Close(slope.Y, reference[k++], name + " V derivative");
                if (uses[i].AuthoredCurve is null)
                {
                    var at = surface.Evaluate(uv.X, uv.Y);
                    var modelTolerance = Math.Max(tolerance, uses[i].EdgeTolerance) / 2;
                    await Assert.That(Distance(at, edge.Curve.Evaluate(t, side))).IsLessThan(modelTolerance).Because(name);
                }
            }
        }
        return result;
    }

    private static async Task AssertJunctions(SurfaceParameterEdgeUse[] uses, ICurve2d[] curves)
    {
        for (var i = 0; i < curves.Length; i++)
        {
            var j = (i + 1) % curves.Length;
            var end = Along(curves[i], uses[i].Edge.IsReversed, 1);
            var start = Along(curves[j], uses[j].Edge.IsReversed, 0);
            await GeometryAssert.Close(double.Hypot(end.X - start.X, end.Y - start.Y), 0, "UV junction");
        }
    }

    private static double SignedArea(ICurve2d[] curves, SurfaceParameterEdgeUse[] uses)
    {
        var prior = Along(curves[^1], uses[^1].Edge.IsReversed, 1);
        var twiceArea = 0d;
        for (var i = 0; i < curves.Length; i++)
        {
            foreach (var f in Fractions)
            {
                var current = Along(curves[i], uses[i].Edge.IsReversed, f);
                twiceArea += prior.X * current.Y - current.X * prior.Y;
                prior = current;
            }
        }
        return twiceArea / 2;
    }
    private static Point2d Along(ICurve2d curve, bool reversed, double f)
    {
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var t = range.Evaluate(reversed ? 1 - f : f);
        return curve.Evaluate(t, t == range.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
    }

    private static SurfaceParameterEdgeUse Use(ICurve3d curve, ParameterInterval range, bool reversed = false) =>
        new(new(curve, range, reversed));

    private static SurfaceSplineForm CylinderForm() => SurfaceSplineForm.Create(new CylinderFaceLabel(default, 3), new(0, 0, Math.Tau, 4));

    private static BSplineCurve2d Uv(Point2d start, Point2d end) => new(1, [start, end], [0, 0, 1, 1]);

    private static Frame3d Frame(Point3d origin, Vector3d x, Vector3d y) =>
        Frame3d.TryCreate(origin, x, y, out var frame) ? frame : throw new InvalidOperationException("Invalid frame.");

    private static double Distance(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("pcurve_loops", "TEDTOOLKIT_PCURVE_LOOPS_SOLIDCORE_REFERENCE");
}
