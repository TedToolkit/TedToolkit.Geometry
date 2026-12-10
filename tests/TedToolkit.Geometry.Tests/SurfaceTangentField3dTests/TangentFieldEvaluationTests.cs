// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts tests in SolidCore's curve/tangent_field.rs. See NOTICE.

namespace TedToolkit.Geometry.Tests.SurfaceTangentField3dTests;

internal sealed class TangentFieldEvaluationTests
{
    private static readonly Vector3d Start = new(0, 1, .5);
    private static readonly Vector3d End = new(1, 0, -.5);

    /// <summary>Checks field values, tangent-plane projection and native forward differences across the interval.</summary>
    [Test]
    [Arguments(false, "plane-field")]
    [Arguments(true, "curved-field")]
    public async Task Should_match_native_values_on_planar_and_curved_supports(bool curved, string key)
    {
        var trace = Trace(curved);
        var field = new SurfaceTangentField3d(trace, Start, End);
        var row = (await Reference())[key];
        await CheckSamples(field, row, start: 0);
        await Assert.That(field.Evaluate(field.DomainStart)).IsEqualTo(Start);
        await Assert.That(field.Evaluate(field.DomainEnd)).IsEqualTo(End);
        await Assert.That(field.EvaluateWithDerivative(field.DomainEnd).Derivative).IsEqualTo(default(Vector3d));
        foreach (var t in new[] { .2, .5, .8 })
        {
            var uv = trace.EvaluateUv(t);
            await Assert.That(trace.Surface.TryEvaluateNormal(uv.X, uv.Y, out var normal)).IsTrue();
            await Assert.That(Math.Abs(field.Evaluate(t).Dot(normal))).IsLessThan(2e-13);
        }
    }

    /// <summary>Checks geometric endpoint matching, reversed endpoint tangents, and first-order availability.</summary>
    [Test]
    public async Task Should_sample_both_adjacent_curves_and_reject_a_mismatched_endpoint()
    {
        var (trace, boundary, start, end) = AdjacentCurveSources();
        var field = SurfaceTangentField3d.CreateFromAdjacentCurves(trace, boundary, start, end);
        var native = await Reference();
        await CheckSamples(field, native["adjacent"], start: 0);
        var flags = native["flags"];
        await Assert.That(flags[2]).IsEqualTo(1);
        await Assert.That(flags[3]).IsEqualTo(1);
        await Assert.That(((ICurve3d)field).Evaluate(.5).OffsetFrom(default)).IsEqualTo(field.Evaluate(.5));
        await Assert.That(() => ((ICurve3d)field).EvaluateJet(.5, SplineKnotSide.Right)).Throws<NotSupportedException>();
        const double tolerance = 1e-6;
        var error = await Assert.That(() => SurfaceTangentField3d.CreateFromAdjacentCurves(trace, boundary, start,
                end with { Parameter = 1 }, tolerance))
            .Throws<SurfaceTangentEndpointGapException>();
        await Assert.That(error?.ParamName).IsEqualTo("source");
        await Assert.That(error is { IsStart: false }).IsTrue();
        await Assert.That(error?.Gap).IsEqualTo(2d);
        await Assert.That(error?.Tolerance).IsEqualTo(tolerance);
    }

    /// <summary>Reports the start gap when the end matches and when both ends exceed tolerance.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(1d)]
    public async Task Should_report_the_start_gap_before_checking_the_end(double endParameter)
    {
        const double tolerance = 1e-6;
        var (trace, boundary, start, end) = AdjacentCurveSources();
        var error = await Assert.That(() => SurfaceTangentField3d.CreateFromAdjacentCurves(trace, boundary,
                start with { Parameter = 1 }, end with { Parameter = endParameter }, tolerance))
            .Throws<SurfaceTangentEndpointGapException>();
        await Assert.That(error?.ParamName).IsEqualTo("source");
        await Assert.That(error is { IsStart: true }).IsTrue();
        await Assert.That(error?.Gap).IsEqualTo(1d);
        await Assert.That(error?.Tolerance).IsEqualTo(tolerance);
    }

    /// <summary>Accepts both endpoints when their measured gaps equal the tolerance.</summary>
    [Test]
    public async Task Should_accept_endpoint_gaps_equal_to_the_tolerance()
    {
        const double tolerance = .125;
        var (trace, boundary, start, end) = AdjacentCurveSources();
        var field = SurfaceTangentField3d.CreateFromAdjacentCurves(trace, boundary,
            start with { Parameter = tolerance }, end with { Parameter = tolerance / 2 }, tolerance);
        await Assert.That(field.StartTangent).IsEqualTo(new Vector3d(0, 1, 0));
        await Assert.That(field.EndTangent).IsEqualTo(new Vector3d(0, -2, 0));
    }

    /// <summary>Checks equivalent spline definitions and distinguishes stored direction codes from field computation.</summary>
    [Test]
    public async Task Should_compare_equivalent_supports_and_preserve_archived_mode_codes()
    {
        var field = new SurfaceTangentField3d(Trace(curved: false), Start, End);
        var copy = new SurfaceTangentField3d(Trace(curved: false), Start, End);
        var constant = new SurfaceTangentField3d(field.Trace, Start, End, directionTypeCode: 0);
        var flags = (await Reference())["flags"];
        await Assert.That(field.ApproximatelyEquals(copy)).IsEqualTo(flags[0] != 0);
        await Assert.That(field.ApproximatelyEquals(constant)).IsEqualTo(flags[1] != 0);
        await Assert.That(constant.Evaluate(.3)).IsEqualTo(field.Evaluate(.3));
        var curved = Trace(curved: true);
        var bounds = new Bounds2d(new Point2d(.1, .7), new Point2d(.9, .95));
        var clippedCurve = new CurveOnSurface(curved.Surface, curved.ParameterCurve, bounds);
        var full = new SurfaceTangentField3d(curved, Start, End);
        await Assert.That(new SurfaceTangentField3d(clippedCurve, Start, End).Evaluate(.5)).IsEqualTo(full.Evaluate(.5));
    }

    internal static CurveOnSurface Trace(bool curved)
    {
        var surface = BSplineSurface.CreateBilinear(default, new(1, 0, 0), new(0, 1, 0), new(1, 1, curved ? 1 : 0));
        var parameter = new BSplineCurve(1, [new(.1, .2, 0), new(.8, .9, 0)], [0, 0, 1, 1]);
        return new(surface, parameter);
    }

    private static (CurveOnSurface, LineSegment3d, SurfaceTangentSource, SurfaceTangentSource) AdjacentCurveSources() =>
        (Trace(curved: false), new(default, new(1, 0, 0)),
            new(new LineSegment3d(default, new(0, 1, 0)), 0),
            new(new LineSegment3d(new(1, 0, 0), new(1, 2, 0)), 0, ReverseTangent: true));

    internal static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("surface_tangent_field", "TEDTOOLKIT_TANGENT_FIELD_REFERENCE");

    internal static async Task CheckSamples(SurfaceTangentField3d field, double[] row, int start)
    {
        for (var index = start; index < row.Length; index += 7)
        {
            var actual = field.EvaluateWithDerivative(row[index]);
            var value = ReadVector(row, index + 1);
            var derivative = ReadVector(row, index + 4);
            await Assert.That(actual.Value.Subtract(value).Length).IsLessThan(3e-13);
            await Assert.That(actual.Derivative.Subtract(derivative).Length)
                .IsLessThan(Math.Max(2e-7, 2e-13 * derivative.MaximumMagnitude));
        }
    }

    internal static Vector3d ReadVector(double[] values, int offset) => new(values[offset], values[offset + 1], values[offset + 2]);
}
