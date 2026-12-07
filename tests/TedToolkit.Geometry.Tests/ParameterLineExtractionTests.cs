// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class ParameterLineExtractionTests
{
    [Test]
    public async Task Should_match_bilinear_controls_and_exact_shared_budget()
    {
        var knots = new double[] { 0, 0, 1, 1 };
        var plane = Grid(2, 2, (u, v) => PlanePoint(u, v));
        var negative = Grid(2, 2, (u, v) => PlanePoint(u, v, -1));
        var tiny = Grid(2, 2, (u, v) => PlanePoint(u, v, 1e-310));
        foreach (var (key, start, end, budget, controls) in new (string, Point2d, Point2d, int, HomogeneousPoint3d[])[]
        {
            ("line-diagonal", default, new(1, 1), 48, plane),
            ("line-reversed", new(1, 1), default, 48, plane),
            ("line-iso-u", new(0, .25), new(1, .25), 32, plane),
            ("line-iso-v", new(1, .75), new(1, .25), 32, plane),
            ("line-budget-first", default, new(1, 1), 1, plane),
            ("line-budget-late", default, new(1, 1), 47, plane),
            ("line-coincident", default, default, 48, plane),
            ("line-domain", default, new(-1, 1), 48, plane),
            ("line-infinite", default, new(double.PositiveInfinity, 1), 48, plane),
            ("line-negative-weight", default, new(1, 1), 48, negative),
            ("line-subnormal-weight", default, new(1, 1), 48, tiny),
        })
            await CompareExtraction(key, new(1, 1, controls, knots, knots), start, end, budget);
    }

    [Test]
    public async Task Should_match_rational_tensors_with_multiple_spans_and_evaluate_after_record_round_trip()
    {
        double[] uKnots = [0, 0, 0, .375, 1, 1, 1];
        double[] vKnots = [0, 0, .625, 1, 1];
        var controls = Grid(4, 3, (u, v) =>
        {
            var weight = 1 + u * .25 + v * .125;
            return new(new(u * weight, v * weight, (u * u + u * v + v) * weight), weight);
        });
        var surface = new HomogeneousBSplineSurface(2, 1, controls, uKnots, vKnots);
        foreach (var (key, start, end) in new (string, Point2d, Point2d)[]
        {
            ("tensor-asymmetric", new(.125, .125), new(.875, .875)),
            ("tensor-reversed", new(.875, .875), new(.125, .125)),
            ("tensor-coincident-knots", new(0, .25), new(.75, 1)),
            ("tensor-iso-on-knot", new(.375, .125), new(.375, .875)),
            ("tensor-outside-moving", new(.1, .59), new(.9, .95)),
        })
            await CompareExtraction(key, surface, start, end, 1000);

        var translation = new Vector3d(1e7, -2e7, 4e7);
        var shifted = controls.Select(p => new HomogeneousPoint3d(p.Numerator.Add(translation.Scale(p.Weight)), p.Weight)).ToArray();
        await CompareExtraction("tensor-translated", new(2, 1, shifted, uKnots, vKnots), new(.125, .125), new(.875, .875),
            1000, tolerance: 1e-7);

        var weights = controls.Select(c => c.Weight).ToArray();
        var cartesian = controls.Select(c => c.Numerator.Divide(c.Weight).AsPoint()).ToArray();
        var positive = new BSplineSurface(2, 1, cartesian, uKnots, vKnots, weights);
        var exact = positive.ExtractParameterLine(new(.125, .125), new(.875, .875));
        var readback = CurveConverter.ToKernel(CurveConverter.ToRecord(exact));
        foreach (var t in new[] { 0d, .18, .53, .81, 1 })
        {
            var uv = .125 + t * .75;
            await Assert.That(readback.Evaluate(t).OffsetFrom(surface.Evaluate(uv, uv)).Length).IsLessThan(1e-11);
        }
    }

    [Test]
    public async Task Should_match_one_sided_extraction_and_refusals_at_discontinuous_knots()
    {
        double[] knotsU = [0, 0, .5, .5, 1, 1];
        double[] knotsV = [0, 0, 1, 1];
        var kink = new HomogeneousBSplineSurface(1, 1, Grid(4, 2, (u, v) => PlanePoint(u switch
        {
            0 => 0, 3 => 1, _ => .5,
        }, v)), knotsU, knotsV);
        var jump = new HomogeneousBSplineSurface(1, 1, Grid(4, 2, (u, v) => PlanePoint(u switch
        {
            0 => 0, 1 => .5, 2 => .75, _ => 1,
        }, v)), knotsU, knotsV);
        await CompareExtraction("break-joined", kink, new(.125, .125), new(.875, .875), 500);
        await CompareExtraction("break-jump", jump, new(.125, .125), new(.875, .875), 500);
        await CompareExtraction("break-start-left", jump, new(.5, .125), new(0, .875), 500);
        await CompareExtraction("break-iso-right", jump, new(.5, .125), new(.5, .875), 500);

        var highDegree = new HomogeneousBSplineSurface(9, 8, Grid(10, 9, (u, v) => PlanePoint(u, v)),
            Clamp(10), Clamp(9));
        await CompareExtraction("line-degree-limit", highDegree, default, new(1, 1), 1000);

        static double[] Clamp(int repetitions) => [.. Enumerable.Repeat(0d, repetitions), .. Enumerable.Repeat(1d, repetitions)];
    }

    [Test]
    public async Task Should_match_basis_insertion_bernstein_coefficients_and_authored_row_restriction()
    {
        foreach (var (key, knots, parameter) in new (string, double[], double)[]
        {
            ("split-interior", [0, .25, .5, 1], .4), ("split-repeat", [0, 0, 0, 1], 0), ("split-outside", [0, 0, 1], 2),
        })
        {
            var split = ParameterLineOperations.SplitBasis(knots, parameter);
            await Compare(key, split is { } value ? [1, value.Left, value.Right] : [0]);
        }
        foreach (var (key, knots, a, b) in new (string, double[], double, double)[]
        {
            ("basis-nonuniform", [0, .25, .5, 1], .3, .4), ("basis-quadratic", [0, 0, 1, 1], .25, .75),
            ("basis-disjoint", [0, 0, 1, 1], 1, 2), ("basis-interior-knot", [0, .25, .5, 1], .3, .6),
            ("basis-short", [0], 0, 1),
        })
        {
            var values = Attempt(() => ParameterLineOperations.GetBezierBasis(knots, a, b));
            await Compare(key, values.Error == 1 ? [1, .. values.Result!] : [values.Error]);
        }
        var row = new HomogeneousBSplineCurve(2,
            [new(new(0, 0, 0), 1), new(new(1, -1, 0), .5), new(new(2, 0, -2), 1.5), new(new(3, 1, 1), 1)],
            [0, 0, 0, .375, 1, 1, 1]);
        foreach (var (key, start, end) in new (string, double, double)[]
        {
            ("row-crossing", .125, .875), ("row-one-span", .5, .875), ("row-from-knot", .375, 1), ("row-invalid", .5, 1.25),
        })
        {
            var result = Attempt(() => ParameterLineOperations.RestrictRow(row, new(start, end)));
            await Compare(key, result.Result is { } curve ? [1, .. Read(curve)] : [result.Error]);
            if (result.Result is { } restricted)
                await Assert.That(restricted.Evaluate((start + end) * .5).OffsetFrom(row.Evaluate((start + end) * .5)).Length).IsLessThan(1e-11);
        }
    }

    private static async Task CompareExtraction(string key, HomogeneousBSplineSurface surface, Point2d start, Point2d end,
        int remaining, double tolerance = 1e-10)
    {
        var result = Attempt(() => ParameterLineOperations.Extract(surface, start, end, ref remaining));
        await Compare(key, result.Result is { } curve ? [1, remaining, .. Read(curve)] : [result.Error, remaining], tolerance);
        if (result.Result is not { } lifted)
            return;
        var delta = end.OffsetFrom(start);
        foreach (var t in new[] { .001, .19, .49, .51, .81, .999 })
        {
            var uv = start.Along(delta, t);
            var surfaceJet = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            var curveJet = lifted.EvaluateWithDerivative(t);
            var tangent = surfaceJet.DerivativeU.Scale(delta.X).Add(surfaceJet.DerivativeV.Scale(delta.Y));
            await Assert.That(curveJet.Point.OffsetFrom(surfaceJet.Point).Length).IsLessThan(tolerance * 16).Because(key);
            await Assert.That(curveJet.Derivative.Subtract(tangent).Length).IsLessThan(tolerance * 64).Because(key);
        }
    }

    private static double[] Read(HomogeneousBSplineCurve curve)
    {
        List<double> data = [curve.Knots.Length, curve.ControlPoints.Length, .. curve.Knots];
        foreach (var control in curve.ControlPoints)
            data.AddRange([control.Numerator.X, control.Numerator.Y, control.Numerator.Z, control.Weight]);
        return data.ToArray();
    }

    private static (int Error, T? Result) Attempt<T>(Func<T> action) where T : class
    {
        try
        {
            return (1, action());
        }
        catch (ArgumentException)
        {
            return (-1, null);
        }
        catch (NotSupportedException)
        {
            return (-2, null);
        }
        catch (InvalidOperationException)
        {
            return (-3, null);
        }
    }

    private static HomogeneousPoint3d[] Grid(int countU, int countV, Func<int, int, HomogeneousPoint3d> create)
    {
        var controls = new HomogeneousPoint3d[countU * countV];
        for (var u = 0; u < countU; u++)
            for (var v = 0; v < countV; v++)
                controls[u * countV + v] = create(u, v);
        return controls;
    }

    private static HomogeneousPoint3d PlanePoint(double u, double v, double weight = 1) =>
        new(new(u * weight, v * weight, (u + v) * weight), weight);

    private static async Task Compare(string key, double[] actual, double tolerance = 1e-10)
    {
        var reference = await SolidCoreReference.ReadObservations("parameter_lines", "TEDTOOLKIT_PARAMETER_LINES_REFERENCE");
        var expected = reference[key];
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(tolerance).Because($"{key}, value {i}");
    }
}
