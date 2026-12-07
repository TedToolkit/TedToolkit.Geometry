using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedCurveGapTests
{
    [Test]
    [Arguments("line", .31, 4.2e-7, 1e-9)]
    [Arguments("reversed", .31, .5830951894846813, 1e-9)]
    [Arguments("spike", 1d / 64, .001, 1e-9)]
    [Arguments("rational", .65, .02, 1e-7)]
    [Arguments("crease", .5, .08, 1e-7)]
    public async Task Should_enclose_the_native_paired_lifts_across_spans(string fixture, double station, double maximum, double resolution)
    {
        var native = (await CurvatureSampleReference.Read())[$"certified-curve-gap-{fixture}"];
        var (curve, uv, target) = MakeLift(fixture);
        var success = curve.TryBoundLiftGap(uv, target, out var bound, resolution: resolution);
        await Assert.That(success).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(maximum - 2e-15);
        await Assert.That(bound).IsLessThanOrEqualTo(maximum + Math.Max(3 * resolution, maximum * .0011));
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(bound).IsEqualTo(native[1]).Within(Math.Max(3 * resolution, maximum * .0012));

        var pointEnclosed = curve.TryBoundLiftGapAt(uv, target, station, out var gap);
        await Assert.That(pointEnclosed).IsTrue();
        var measured = GapAt(station);
        await Assert.That(gap.Min).IsLessThanOrEqualTo(measured + 3e-15);
        await Assert.That(gap.Max).IsGreaterThanOrEqualTo(measured - 3e-15);
        await Assert.That(gap.Length).IsLessThan(1e-10);
        await Assert.That(native[2]).IsEqualTo(1d);
        await Assert.That(gap.Min).IsEqualTo(native[3]).Within(1e-10);

        var sampledMaximum = Enumerable.Range(0, 257).Select(i => GapAt(i / 256d)).Max();
        await Assert.That(bound).IsGreaterThanOrEqualTo(sampledMaximum - 2e-15);

        double GapAt(double t)
        {
            var w = uv.Evaluate(t);
            return curve.Evaluate(t).OffsetFrom(target.Evaluate(w.X, w.Y)).Length;
        }
    }

    [Test]
    public async Task Should_refuse_an_empty_interval_or_a_guide_outside_the_chart()
    {
        var native = (await CurvatureSampleReference.Read())["certified-curve-gap-empty"];
        var (curve, uv, target) = MakeLift("line");
        await Assert.That(curve.TryBoundLiftGap(uv, target, out _, new(.5))).IsEqualTo(native[0] == 1);
        var outside = Line(new(1.01, .3, 0), new(1.2, .4, 0));
        await Assert.That(curve.TryBoundLiftGap(outside, target, out _)).IsFalse();
        await Assert.That(curve.TryBoundLiftGapAt(uv, target, -1, out _)).IsFalse();
        await Assert.That(() => curve.TryBoundLiftGap(uv, target, out _, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(() => curve.TryBoundLiftGap(curve, target, out _)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_bound_the_native_line_and_bow_against_a_face_through_record()
    {
        var native = await CurvatureSampleReference.Read();
        var plane = new PlanarSurface3d(new(0, 0, 3), new(1, 0, 0), new(0, 1, 0));
        var face = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 1, 2));
        var record = BrepConverter.ToRecord(face);
        const double lift = 6.8e-5;
        const double height = 3 + lift;
        var line = Line(new(.2, .3, height), new(.3, 1.7, height));
        var bow = new BSplineCurve(2, [new(.2, .3, height), new(.9, .5, height), new(.3, 1.7, height)], [0, 0, 0, 1, 1, 1]);
        var lineProof = BrepOperations.TryBoundCurveToFaceGap(record, new(0), CurveConverter.ToRecord(line), out var lineBound);
        await Assert.That(lineProof).IsEqualTo(native["certified-curve-gap-face-line"][0] == 1);
        await Assert.That(lineBound).IsEqualTo(native["certified-curve-gap-face-line"][1]).Within(2e-10);
        var nativeBow = native["certified-curve-gap-face-bow"];
        var bowProof = face.TryBoundCurveToFaceGap(new(0), bow, out var bowBound, resolution: 1e-9);
        await Assert.That(bowProof).IsEqualTo(nativeBow[0] == 1);
        await Assert.That(bowBound).IsGreaterThanOrEqualTo(lift - 2e-15);
        await Assert.That(bowBound).IsEqualTo(nativeBow[1]).Within(8e-8);
        const double enough = 1.01 * lift;
        var sufficient = face.TryBoundCurveToFaceGap(new(0), bow, out var shortBound, resolution: 1e-9, sufficientBound: enough);
        await Assert.That(sufficient).IsEqualTo(nativeBow[2] == 1);
        await Assert.That(shortBound).IsLessThanOrEqualTo(enough);
        await Assert.That(shortBound).IsGreaterThanOrEqualTo(bowBound);
        await Assert.That(face.TryBoundCurveToFaceGap(new(0), bow, out _, new(.5))).IsEqualTo(nativeBow[4] == 1);
    }

    [Test]
    public async Task Should_certify_bounded_edge_feet_and_a_clipped_conic_record()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var support = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 1, 2));
        var curve = Line(new(-.2, .4, .1), new(-.2, 1.6, .1));
        var proved = support.TryBoundCurveToFaceGap(new(0), curve, out var edgeBound);
        await Assert.That(proved).IsTrue();
        await Assert.That(edgeBound).IsEqualTo(Math.Sqrt(.05)).Within(2e-11);

        var portable = BrepConverter.ToRecord(support);
        var native = await CurvatureSampleReference.Read();
        var ellipse = new EllipseRecord(new(.5, 1, .04), new(1, 0, 0), new(0, 1, 0), .25, .3);
        var circle = new CircleRecord(new(.5, 1, .04), new(1, 0, 0), new(0, 1, 0), .25);
        (string Name, CurveRecord Curve, ParameterInterval Angles)[] conics =
            [("ellipse", ellipse, new(.31, 1.7)), ("circle", circle, new(5.95, 6.65))];
        foreach (var conic in conics)
        {
            var expected = native[$"certified-curve-gap-face-{conic.Name}"];
            var prepared = BrepOperations.TryBoundCurveToFaceGap(portable, new(0), conic.Curve, out var conicBound,
                conic.Angles, sufficientBound: .04004);
            await Assert.That(expected[0]).IsEqualTo(1d);
            await Assert.That(prepared).IsTrue();
            await Assert.That(conicBound).IsGreaterThanOrEqualTo(.04 - 2e-15);
            await Assert.That(conicBound).IsLessThanOrEqualTo(.04004);
            await Assert.That(conicBound).IsEqualTo(expected[1]).Within(6e-5);
        }
    }

    private static (BSplineCurve Curve, BSplineCurve Uv, BSplineSurface Surface) MakeLift(string shape)
    {
        var full = new Bounds2d(0, 0, 1, 1);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(full);
        var guide = Line(new(.2, .3, 0), new(.7, .6, 0));
        if (shape == "spike")
        {
            Point3d At(double t, double z = 0) => new(.2 + .5 * t, .3 + .3 * t, z);
            return (new(1, [At(0), At(1d / 64, .001), At(1d / 32), At(1)], [0, 0, 1d / 64, 1d / 32, 1, 1]), guide, plane);
        }
        var middle = Line(new(0, .5, 0), new(1, .5, 0));
        if (shape == "rational")
        {
            double[] knots = [0, 0, 0, 1, 1, 1];
            double[] weights = [1, Math.Sqrt(.5), 1];
            var baseCurve = new BSplineCurve(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], knots, weights);
            var raised = new BSplineCurve(2, [new(1, 0, .52), new(1, 1, .52), new(0, 1, .52)], knots, weights);
            var surface = new LinearExtrusionSurface3d(baseCurve, new(0, 0, 1)).ToSplineForm(full);
            return (raised, middle, surface);
        }
        if (shape == "crease")
        {
            Point3d[] controls = [new(0, 0, .1), new(0, 1, .1), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, .1), new(1, 1, .1)];
            return (Line(new(0, .5, .08), new(1, .5, .08)), middle,
                new(1, 1, controls, [0, 0, .5, 1, 1], [0, 0, 1, 1]));
        }
        return (Line(new(.2, .3, 4.2e-7), new(.7, .6, 4.2e-7)), shape == "reversed" ? guide.Reverse() : guide, plane);
    }

    private static BSplineCurve Line(Point3d a, Point3d b) => new LineSegment3d(a, b).ToBSplineCurve();
}
