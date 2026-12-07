using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class ConicFormTests
{
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly CircleRecord Circle = new(new(1, 2, 0), X, Y, 2);
    private static readonly CircleRecord UnitCircle = new(default, X, Y, 1);
    private static readonly EllipseRecord Ellipse = new(new(1, 2, 3), new(0, 0, 1), Y, 3, 1.5);

    [Test]
    public async Task Should_certify_exact_forms_and_keep_the_authored_parameter()
    {
        var rust = await ReadRust();
        (string Name, CurveRecord Label, HomogeneousSplineCurveRecord Form, double Degrees, bool NativeRetainsForm)[] cases =
        [
            ("quarter", Circle, Quarter(Circle.Center, X, Y, 2, 2), 90, true),
            ("tilted-ellipse", Ellipse, Quarter(Ellipse.Center, Ellipse.XAxis, Ellipse.YAxis, 3, 1.5), 90, true),
            ("stationary-start", UnitCircle, ReparameterizedUnitCircle(0), 90, false),
            ("240-degrees", UnitCircle, Arcs(80, [0, 1, 2, 3]), 240, true),
            ("uneven-full-turn", UnitCircle, Arcs(90, [0, .01, .02, .03, 1]), 360, true),
        ];
        foreach (var item in cases)
        {
            var reference = rust[item.Name];
            await Assert.That(reference[0]).IsEqualTo(1d).Because(item.Name);
            await Assert.That(reference[3]).IsEqualTo(item.Degrees).Because(item.Name);
            await Assert.That(reference[4] == 1).IsEqualTo(item.NativeRetainsForm).Because(item.Name);
            var cartesian = new SplineCurveRecord(item.Form.Degree, [.. item.Form.Controls.Select(Cartesian)], item.Form.Knots,
                [.. item.Form.Controls.Select(control => control.Weight)]);
            foreach (var form in new CurveRecord[] { item.Form, cartesian })
            {
                var record = Wire(item.Label, form, item.Form);
                var body = BrepConverter.ToKernel(record, validateTopology: true);
                await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(JsonSerializer.Serialize(record));
                var edge = body.GetEdge(new(0));
                await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(reference[1], reference[2]));

                for (var index = 0; index < 3; index++)
                {
                    var t = edge.Interval.Min + index * .5 * (edge.Interval.Max - edge.Interval.Min);
                    var jet = edge.Curve.EvaluateJet(t, index == 2 ? SplineKnotSide.Left : SplineKnotSide.Right);
                    double[] observed = [jet.Position.X, jet.Position.Y, jet.Position.Z, jet.FirstDerivative.X,
                        jet.FirstDerivative.Y, jet.FirstDerivative.Z];
                    for (var axis = 0; axis < observed.Length; axis++)
                    {
                        await GeometryAssert.Close(observed[axis], reference[5 + index * 6 + axis], item.Name + " SolidCore");
                    }
                    await AssertOnLabel(item.Label, jet.Position);
                }
                if (item.Label is CircleRecord circle)
                    await GeometryAssert.Close(body.GetEdgeLength(new(0), 1e-11),
                        circle.Radius * item.Degrees * Math.PI / 180, item.Name + " analytic arc length");
            }
        }
    }

    [Test]
    public async Task Should_certify_a_form_cut_across_five_quarters()
    {
        var rust = await ReadRust();
        (double Start, double End)[] cases =
        [
            (30.02 * Math.PI / 180, 360.02 * Math.PI / 180),
            (89.98 * Math.PI / 180, 419.98 * Math.PI / 180),
            (1, 6.5),
            (-2.5, -2.5 + Math.Tau),
        ];
        for (var index = 0; index < cases.Length; index++)
        {
            var (start, end) = cases[index];
            var data = rust[$"quarter-grid-{index}-net"];
            var knotCount = (int)data[0];
            var knots = data.AsSpan(1, knotCount).ToArray().ToImmutableArray();
            var controls = ImmutableArray.CreateBuilder<HomogeneousCoordinate3>((data.Length - 1 - knotCount) / 4);
            for (var i = 1 + knotCount; i < data.Length; i += 4)
                controls.Add(new(new(data[i], data[i + 1], data[i + 2]), data[i + 3]));
            var form = new HomogeneousSplineCurveRecord(2, controls.MoveToImmutable(), knots);
            var record = Wire(Circle, form, form);
            var body = BrepConverter.ToKernel(record, validateTopology: true);
            var reference = rust[$"quarter-grid-{index}-geometry"];
            var edge = body.GetEdge(new(0));
            await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(reference[0], reference[2]));
            await GeometryAssert.Close(reference[3], (end - start) * 180 / Math.PI, "native angular sweep");
            await GeometryAssert.Close(body.GetEdgeLength(new(0), 1e-11), 2 * (end - start), "analytic arc length");
            double[] angles = [start, start + (end - start) / 2, end];
            for (var i = 0; i < angles.Length; i++)
            {
                var point = edge.Curve.Evaluate(reference[i]);
                await GeometryAssert.Close(point.X, reference[4 + 3 * i], "SolidCore arc X");
                await GeometryAssert.Close(point.Y, reference[5 + 3 * i], "SolidCore arc Y");
                await GeometryAssert.Close(point.Z, reference[6 + 3 * i], "SolidCore arc Z");
                await GeometryAssert.Close(point.X, 1 + 2 * Math.Cos(angles[i]), "analytic arc X");
                await GeometryAssert.Close(point.Y, 2 + 2 * Math.Sin(angles[i]), "analytic arc Y");
            }
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(JsonSerializer.Serialize(record));
        }
    }

    [Test]
    public async Task Should_reject_off_conic_forms_backtracking_and_more_than_one_turn()
    {
        var rust = await ReadRust();
        var exact = Quarter(Circle.Center, X, Y, 2, 2);
        var middle = exact.Controls[1];
        var wrongInterior = exact with
        {
            Controls = exact.Controls.SetItem(1, middle with { Numerator = middle.Numerator with { X = middle.Numerator.X + 1e-8 } }),
        };
        var backtracking = ReparameterizedUnitCircle(.02);
        (string Name, CurveRecord Label, HomogeneousSplineCurveRecord Form, double Reason)[] cases =
        [
            ("off-plane", Circle, Quarter(new(1, 2, 1e-9), X, Y, 2, 2), 1),
            ("wrong-radius", Circle, Quarter(Circle.Center, X, Y, 2 + 1e-9, 2 + 1e-9), 1),
            ("wrong-interior", Circle, wrongInterior, 1),
            ("reversed", Circle, exact with { Controls = [.. exact.Controls.Reverse()] }, 2),
            ("backtracks-between-samples", UnitCircle, backtracking, 2),
            ("stationary", Circle, exact with { Controls = [exact.Controls[0], exact.Controls[0], exact.Controls[0]] }, 2),
            ("400-degrees", UnitCircle, Arcs(80, [0, 1, 2, 3, 4, 5]), 2),
        ];
        foreach (var item in cases)
        {
            await Assert.That(rust[item.Name][0]).IsEqualTo(0d).Because(item.Name);
            await Assert.That(rust[item.Name][1]).IsEqualTo(item.Reason).Because(item.Name);
            var record = Wire(item.Label, item.Form, item.Form);
            record.ValidateStructure();
            Func<Brep> import = () => BrepConverter.ToKernel(record);
            await Assert.That(import).Throws<ArgumentException>().Because(item.Name);
        }

        await Assert.That(wrongInterior.Controls[0]).IsEqualTo(exact.Controls[0]);
        await Assert.That(wrongInterior.Controls[^1]).IsEqualTo(exact.Controls[^1]);
        var curve = new HomogeneousBSplineCurve(backtracking.Degree,
            backtracking.Controls.Select(control => new HomogeneousPoint3d(
                new(control.Numerator.X, control.Numerator.Y, control.Numerator.Z), control.Weight)).ToArray(), backtracking.Knots.AsSpan());
        var previous = -1d;
        for (var index = 0; index <= 16; index++)
        {
            var point = curve.Evaluate(index / 16.0);
            await AssertOnLabel(UnitCircle, point);
            var angle = Math.Atan2(point.Y, point.X);
            await Assert.That(angle).IsGreaterThan(previous);
            previous = angle;
        }
        var back = curve.EvaluateJet(.01);
        await AssertOnLabel(UnitCircle, back.Position);
        await Assert.That(back.Position.X * back.FirstDerivative.Y - back.Position.Y * back.FirstDerivative.X).IsLessThan(0);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("conic_form", "TEDTOOLKIT_CONIC_FORM_SOLIDCORE_REFERENCE");

    private static async Task AssertOnLabel(CurveRecord label, Point3d point)
    {
        if (label is CircleRecord circle)
        {
            await GeometryAssert.Close(point.Z, circle.Center.Z, "circle plane");
            await GeometryAssert.Close(double.Hypot(point.X - circle.Center.X, point.Y - circle.Center.Y),
                circle.Radius, "circle radius");
        }
        else
        {
            await GeometryAssert.Close(point.X, 1, "tilted ellipse plane");
            await GeometryAssert.Close(double.Hypot((point.Z - 3) / 3, (point.Y - 2) / 1.5), 1, "unit ellipse equation");
        }
    }

    private static BrepRecord Wire(CurveRecord label, CurveRecord form, HomogeneousSplineCurveRecord source)
    {
        var a = Cartesian(source.Controls[0]);
        var b = Cartesian(source.Controls[^1]);
        return new(BrepRecord.CurrentVersion, [new(a, null), new(b, null)],
            [new EdgeRecord(form, source.Knots[source.Degree], source.Knots[source.Controls.Length], 0, 1, false, null) { CurveLabel = label }],
            [], [], [new([], [0])], [new(true, false, [new(0, false)])]);
    }

    private static Coordinate3 Cartesian(HomogeneousCoordinate3 control) =>
        new(control.Numerator.X / control.Weight, control.Numerator.Y / control.Weight, control.Numerator.Z / control.Weight);

    private static HomogeneousSplineCurveRecord Quarter(Coordinate3 origin, Coordinate3 x, Coordinate3 y, double rx, double ry)
    {
        return new(2, [Control(rx, 0, 1), Control(rx, ry, Math.Sqrt(.5)), Control(0, ry, 1)], [8, 8, 8, 11, 11, 11]);

        HomogeneousCoordinate3 Control(double u, double v, double w) => new(new((origin.X + x.X * u + y.X * v) * w,
            (origin.Y + x.Y * u + y.Y * v) * w, (origin.Z + x.Z * u + y.Z * v) * w), w);
    }

    private static HomogeneousSplineCurveRecord ReparameterizedUnitCircle(double a)
    {
        // The exact rational circle uses s(t) = (t - a)². Its first .02 units run clockwise for a = .02.
        var squared = new[] { a * a * a * a, -4 * a * a * a, 6 * a * a, -4 * a, 1 };
        var s = new[] { a * a, -2 * a, 1, 0, 0 };
        return new(4, [.. Enumerable.Range(0, 5).Select(Control)], [0, 0, 0, 0, 0, 1, 1, 1, 1, 1]);

        HomogeneousCoordinate3 Control(int i)
        {
            var r = Bernstein(i, squared);
            return new(new(1 - r, 2 * Bernstein(i, s), 0), 1 + r);
        }

        static double Bernstein(int i, double[] powers)
        {
            var value = powers[0];
            var ratio = 1d;
            for (var j = 1; j <= i; j++)
            {
                ratio *= (i - j + 1) / (5d - j);
                value += ratio * powers[j];
            }
            return value;
        }
    }

    private static HomogeneousSplineCurveRecord Arcs(double degrees, double[] breaks)
    {
        var half = degrees * Math.PI / 360;
        var knots = ImmutableArray.CreateBuilder<double>(2 * breaks.Length + 2);
        var controls = ImmutableArray.CreateBuilder<HomogeneousCoordinate3>(2 * breaks.Length - 1);
        knots.AddRange(breaks[0], breaks[0], breaks[0]);
        controls.Add(new(new(1, 0, 0), 1));
        for (var index = 1; index < breaks.Length; index++)
        {
            var start = 2 * half * (index - 1);
            controls.Add(Control(start + half, Math.Cos(half)));
            controls.Add(Control(start + 2 * half, 1));
            knots.AddRange(breaks[index], breaks[index]);
        }
        knots.Add(breaks[^1]);
        return new(2, controls.MoveToImmutable(), knots.MoveToImmutable());

        static HomogeneousCoordinate3 Control(double angle, double weight)
        {
            var (sin, cos) = Math.SinCos(angle);
            return new(new(cos, sin, 0), weight);
        }
    }
}
