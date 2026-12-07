using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSplineReaderTests
{
    [Test]
    public async Task Should_read_explicit_implicit_and_rational_curve_nets_without_changing_the_parameterization()
    {
        var reader = new StepGeometryReader(ReadExchange("step_splines.stp"));
        var rust = await ReadRust();
        for (var id = 20UL; id <= 26; id++)
        {
            var curve = reader.ReadCurve(id);
            var key = $"curve-{id}";
            await CompareCurve(curve, rust[key], key);
            if (curve is BSplineCurve spline)
            {
                await Compare([spline.Degree, spline.DomainStart, spline.DomainEnd, spline.ControlPoints.Length,
                    .. spline.Knots, .. spline.Weights], rust[$"curve-data-{id}"], key);
            }
            else
                await Assert.That(curve).IsTypeOf<Polyline3d>();
        }

        var polynomial = (BSplineCurve)reader.ReadCurve(20);
        await Assert.That(polynomial.Weights.IsEmpty).IsTrue();
        await Assert.That(polynomial.Evaluate(.5)).IsEqualTo(new Point3d(1, 1, 0));
        var rational = (BSplineCurve)reader.ReadCurve(21);
        await Assert.That(rational.Weights[1]).IsEqualTo(Math.Sqrt(.5));
        foreach (var t in new[] { .1, .5, .9 })
        {
            var point = rational.Evaluate(t);
            await GeometryAssert.Close(double.Hypot(point.X, point.Y), 1, "rational quarter-circle radius");
        }
        var repeated = (BSplineCurve)reader.ReadCurve(24);
        await Assert.That(repeated.Knots.ToArray().SequenceEqual(new double[] { 0, 0, 0, 1, 1, 2, 2 })).IsTrue();
        await Assert.That(repeated.DomainEnd).IsEqualTo(1d);
        var uniform = (BSplineCurve)reader.ReadCurve(25);
        await Assert.That(uniform.IsClamped).IsFalse();
        await Assert.That(uniform.Knots.ToArray().SequenceEqual(new double[] { -2, -1, 0, 1, 2, 3, 4 })).IsTrue();
        var polyline = (Polyline3d)reader.ReadCurve(26);
        await Assert.That(polyline.Evaluate(1.5)).IsEqualTo(new Point3d(4, 1, 0));
    }

    [Test]
    public async Task Should_read_surface_grid_in_u_then_v_order_and_keep_weights_and_knot_spans()
    {
        var reader = new StepGeometryReader(ReadExchange("step_splines.stp"));
        var rust = await ReadRust();
        for (var id = 40UL; id <= 45; id++)
        {
            var surface = reader.ReadSurface(id);
            double[] net = surface switch
            {
                BSplineSurface spline => [spline.DegreeU, spline.DegreeV, spline.KnotsU.Length, spline.KnotsV.Length,
                    .. spline.KnotsU, .. spline.KnotsV, .. spline.Weights],
                HomogeneousBSplineSurface spline => [spline.DegreeU, spline.DegreeV, spline.KnotsU.Length, spline.KnotsV.Length,
                    .. spline.KnotsU, .. spline.KnotsV],
                _ => throw new InvalidOperationException(),
            };
            await Compare(net, rust[$"surface-data-{id}"], $"spline net #{id}");

            var json = JsonSerializer.Serialize(SurfaceConverter.ToRecord(surface));
            var restored = SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
            await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(restored))).IsEqualTo(json);
            var key = $"surface-{id}";
            await CompareSurface(restored, rust[key], key);
        }
        await Assert.That(reader.ReadSurface(40).Evaluate(.5, .5)).IsEqualTo(new Point3d(.5, .5, .25));
        await Compare(Coordinates(reader.ReadSurface(41).Evaluate(.5, .5)), [.6, .6, .4], "weighted bilinear midpoint");
        var broken = (HomogeneousBSplineSurface)reader.ReadSurface(45);
        await Assert.That(broken.EvaluateWithDerivatives(1, .5, SplineKnotSide.Left, SplineKnotSide.Right).Point)
            .IsEqualTo(new Point3d(1, .5, 0));
        await Assert.That(broken.EvaluateWithDerivatives(1, .5, SplineKnotSide.Right, SplineKnotSide.Right).Point)
            .IsEqualTo(new Point3d(3, .5, 0));
    }

    [Test]
    public async Task Should_apply_trim_preferences_and_direction_with_model_and_angular_units()
    {
        var reader = new StepGeometryReader(ReadExchange("step_splines.stp"), 103);
        var rust = await ReadRust();
        for (var id = 30UL; id <= 39; id++)
        {
            var curve = (StepTrimmedCurve)reader.ReadCurve(id);
            var actual = new List<double> { curve.SenseAgreement ? 1 : 0, (int)curve.Preference, curve.Trim1.Length, curve.Trim2.Length };
            foreach (var selection in curve.Trim1.Concat(curve.Trim2))
                actual.AddRange(selection switch
                {
                    StepTrimSelection.Cartesian p => [0, .. Coordinates(p.Point)],
                    StepTrimSelection.Parameter p => [1, p.Value],
                    _ => throw new NotSupportedException(),
                });
            var native = (double[])rust[$"trim-data-{id}"].Clone();
            if (id == 34)
            {
                // The native reader leaves nested trim selectors in file angles.
                native[5] *= reader.Context.RadiansPerAngleUnit;
                native[7] *= reader.Context.RadiansPerAngleUnit;
            }
            await Compare(actual.ToArray(), native, $"authored trim #{id}");

            var samples = rust[$"trim-{id}"];
            for (var i = 0; i < 3; i++)
            {
                var parameter = curve.DomainStart + curve.Interval.Length * i / 2;
                var jetSample = curve.EvaluateJet(parameter, SplineKnotSide.Right);
                await Compare(Coordinates(jetSample.Position), samples.AsSpan(4 * i + 1, 3).ToArray(), $"trim #{id}, sample {i}");
            }
        }

        var reversed = (StepTrimmedCurve)reader.ReadCurve(31);
        var jet = reversed.EvaluateJet(reversed.DomainStart + reversed.Interval.Length / 2, SplineKnotSide.Right);
        await Compare(Coordinates(jet.Position), [254, 0, 0], "reversed seam midpoint");
        await Compare(Coordinates(jet.FirstDerivative), [0, -254, 0], "reversed tangent");
        await Compare(Coordinates(jet.SecondDerivative), [-254, 0, 0], "unchanged second derivative");
        await Compare(Coordinates(jet.ThirdDerivative!.Value), [0, 254, 0], "reversed third derivative");
        await GeometryAssert.Close(reversed.Interval.Length, Math.PI / 6, "short reverse traversal");
        await Assert.That(((StepTrimmedCurve)reader.ReadCurve(38)).Interval.Length).IsEqualTo(Math.Tau);
    }

    [Test]
    public async Task Should_choose_interior_limits_for_reversed_polyline_trims()
    {
        var exchange = StepPart21.Parse("""
            ISO-10303-21;DATA;
            #1=CARTESIAN_POINT('',(0.,0.,0.)); #2=CARTESIAN_POINT('',(4.,0.,0.)); #3=CARTESIAN_POINT('',(4.,2.,0.));
            #4=POLYLINE('',(#1,#2,#3)); #5=TRIMMED_CURVE('',#4,(2.),(0.),.F.,.PARAMETER.);
            ENDSEC;END-ISO-10303-21;
            """);
        var curve = (StepTrimmedCurve)new StepGeometryReader(exchange).ReadCurve(5);
        await Assert.That(curve.Evaluate(0)).IsEqualTo(new Point3d(4, 2, 0));
        await Assert.That(curve.Evaluate(2)).IsEqualTo(new Point3d(0, 0, 0));
        await Assert.That(curve.EvaluateJet(1, SplineKnotSide.Left).FirstDerivative).IsEqualTo(new Vector3d(0, -2, 0));
        await Assert.That(curve.EvaluateJet(1, SplineKnotSide.Right).FirstDerivative).IsEqualTo(new Vector3d(-4, 0, 0));
        await Assert.That(curve.EvaluateJet(0, SplineKnotSide.Left).FirstDerivative).IsEqualTo(new Vector3d(0, -2, 0));
        Action outOfBounds = () => curve.Evaluate(-.1);
        await Assert.That(outOfBounds).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_keep_rectangle_corners_and_senses_in_the_basis_parameter_units()
    {
        var reader = new StepGeometryReader(ReadExchange("step_splines.stp"), 103);
        var rust = await ReadRust();
        for (var id = 50UL; id <= 52; id++)
        {
            var surface = (StepRectangularTrimmedSurface)reader.ReadSurface(id);
            await Compare([surface.FirstCorner.X, surface.FirstCorner.Y, surface.SecondCorner.X, surface.SecondCorner.Y,
                surface.USense ? 1 : 0, surface.VSense ? 1 : 0], rust[$"rectangle-data-{id}"], $"rectangle #{id}");
            await CompareSurface(surface, rust[$"rectangle-{id}"], $"rectangle #{id}");
        }
        var cylinder = (StepRectangularTrimmedSurface)reader.ReadSurface(50);
        await Compare(Coordinates(cylinder.Evaluate(Math.PI / 2, 254)), [0, 127, 254], "cylinder at the trimmed corner");
        var authoredOrder = (StepRectangularTrimmedSurface)reader.ReadSurface(51);
        await Assert.That(authoredOrder.FirstCorner.X).IsGreaterThan(authoredOrder.SecondCorner.X);
        await Assert.That(authoredOrder.USense).IsFalse();
        var rational = (StepRectangularTrimmedSurface)reader.ReadSurface(52);
        await Assert.That(rational.FirstCorner).IsEqualTo(new Point2d(.2, .1));
        await Assert.That(rational.VSense).IsFalse();
    }

    [Test]
    public async Task Should_reject_inconsistent_control_nets_and_trim_definitions()
    {
        var reader = new StepGeometryReader(ReadExchange("step_splines.stp"), 103);
        var rust = (await ReadRust())["errors"];
        ulong[] ids = [60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 75];
        await Assert.That(rust.Length).IsEqualTo(ids.Length);
        for (var i = 0; i < ids.Length; i++)
        {
            var id = ids[i];
            Action read = id is 66 or 68 or 71 ? () => reader.ReadSurface(id) : () => reader.ReadCurve(id);
            await Assert.That(read).Throws<StepGeometryException>().Because($"invalid STEP instance #{id}");
            // SolidCore preserves these invalid selections until the stored trim is used.
            await Assert.That(rust[i]).IsEqualTo(id is 69 or 75 ? 0d : 1d);
        }
    }

    [Test]
    public async Task Should_evaluate_a_closed_rim_read_from_the_pinned_cylinder_and_move_its_seam()
    {
        var reader = new StepGeometryReader(ReadExchange("closed-spline-cylinder.step"), 5);
        var rim = (BSplineCurve)reader.ReadCurve(23);
        await CompareCurve(rim, (await ReadRust())["closed-rim"], "closed rim");
        var moved = rim.MoveSeam(3.5);
        await Assert.That(moved.DomainStart).IsEqualTo(3.5);
        await Assert.That(moved.DomainEnd).IsEqualTo(7.5);
        await Assert.That(moved.Evaluate(3.5)).IsEqualTo(moved.Evaluate(7.5));
        await Assert.That(moved.Evaluate(4.5)).IsEqualTo(rim.Evaluate(.5));
    }

    [Test]
    public async Task Should_read_both_halves_of_the_pinned_cylinder_rim_with_the_authored_sense()
    {
        var reader = new StepGeometryReader(ReadExchange("closed-spline-cylinder.step"), 5);
        var rust = (await ReadRust())["closed-rim"];
        foreach (var (id, wraps, height) in new[] { (34UL, false, 0d), (35UL, true, 0d), (36UL, false, 2d), (37UL, true, 2d) })
        {
            var edge = reader.ReadEdge(id);
            await Assert.That(edge.IsReversed).IsFalse();
            await Assert.That(edge.Interval).IsEqualTo(wraps ? new ParameterInterval(3, 5) : new(1, 3));
            for (var i = 0; i < rust.Length / 4; i++)
            {
                var old = rust[4 * i];
                var station = wraps && old < edge.Interval.Min ? old + 4 : old;
                if (!edge.Interval.Contains(station))
                    continue;
                var sample = edge.Curve.EvaluateJet(station, SplineKnotSide.Right);
                var p = new Point3d(sample.Position.X, sample.Position.Y, sample.Position.Z - height);
                await Compare(Coordinates(p), rust.AsSpan(4 * i + 1, 3).ToArray(), $"STEP rim #{id}");
            }
        }
    }

    private static async Task CompareCurve(ICurve3d curve, double[] rust, string key)
    {
        for (var i = 0; i < rust.Length / 4; i++)
        {
            var t = rust[4 * i];
            var jet = curve.EvaluateJet(t, t == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
            await Compare(Coordinates(jet.Position), rust.AsSpan(4 * i + 1, 3).ToArray(), key);
        }
    }

    private static async Task CompareSurface(ISurface3d surface, double[] rust, string key)
    {
        for (var i = 0; i < rust.Length; i += 5)
            await Compare(Coordinates(surface.Evaluate(rust[i], rust[i + 1])), rust.AsSpan(i + 2, 3).ToArray(), key);
    }

    private static async Task Compare(double[] actual, double[] expected, string key)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < actual.Length; i++)
            await GeometryAssert.Close(actual[i], expected[i], $"{key}, value {i}");
    }

    private static double[] Coordinates(Point3d point) => [point.X, point.Y, point.Z];
    private static double[] Coordinates(Vector3d vector) => [vector.X, vector.Y, vector.Z];

    private static StepExchange ReadExchange(string fixture) =>
        StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", fixture)));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("step_splines", "TEDTOOLKIT_STEP_SPLINES_SOLIDCORE_REFERENCE");
}
