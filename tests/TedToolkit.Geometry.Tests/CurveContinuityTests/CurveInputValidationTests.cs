// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts TestSmCreateCurveInvalidInputs in tests/SM_API_test/src/TestSmCurves.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.CurveContinuityTests;

internal sealed class CurveInputValidationTests
{
    [Test]
    public async Task Should_validate_curve_factories_and_propagate_each_continuity_failure()
    {
        await CheckCircleFactories();
        await CheckInterpolation();
        await CheckContinuity();
    }

    private static async Task CheckCircleFactories()
    {
        const double limit = 1e-12;
        var invalid = new (Point3d Center, double Radius)[]
        {
            (new(double.NaN, 0, 0), 5),
            (new(double.PositiveInfinity, 0, 0), 5),
            (new(0, double.NaN, 0), 5),
            (new(0, 0, double.PositiveInfinity), 5),
            (default, 0),
            (default, -5),
            (default, double.NaN),
            (default, double.PositiveInfinity),
            (default, limit),
            (default, 0.5 * limit),
            (new(1e18, 0, 0), 1),
            (new(1e18, 0, 0), 1e-6),
            (new(0, 1e18, 0), 1),
            (new(2e18, 0, 0), 5),
        };

        var sentinel = new Circle3d(default, 10);
        var sentinelSpline = sentinel.ToBSplineCurve();
        foreach (var (center, radius) in invalid)
        {
            var analytic = sentinel;
            BSplineCurve? spline = sentinelSpline;
            await Assert.That(Circle3d.TryCreate(center, radius, out analytic)).IsFalse();
            await Assert.That(analytic).IsEqualTo(default(Circle3d));
            await Assert.That(BSplineCurve.TryCreateCircle(center, radius, out spline)).IsFalse();
            await Assert.That(spline is null).IsTrue();
        }

        var smallRadius = 2 * limit;
        await Assert.That(Circle3d.TryCreate(default, smallRadius, out var small)).IsTrue();
        await Assert.That(small.Radius).IsEqualTo(smallRadius);
        await Assert.That(BSplineCurve.TryCreateCircle(default, smallRadius, out var smallSpline)).IsTrue();
        await Assert.That(smallSpline!.Evaluate(0)).IsEqualTo(new Point3d(smallRadius, 0, 0));
    }

    private static async Task CheckInterpolation()
    {
        Point3d[] samples = [new(0, 0, 0), new(1, 1, 0), new(2, 0, 0), new(3, 1, 0)];
        Action shortFit = () => BSplineCurve.Interpolate(samples.AsSpan(0, 3));
        await Assert.That(shortFit).Throws<ArgumentOutOfRangeException>();

        Point3d[] nonfinite = [samples[0], samples[1], new(double.NaN, 0, 0), samples[3]];
        Action fitNonfinite = () => BSplineCurve.Interpolate(nonfinite, parameterization: SplineInterpolationParameterization.Centripetal);
        await Assert.That(fitNonfinite).Throws<ArgumentException>();

        foreach (var value in new[] { -1, 3, 999 })
        {
            Action fit = () => BSplineCurve.Interpolate(samples, parameterization: (SplineInterpolationParameterization)value);
            await Assert.That(fit).Throws<ArgumentOutOfRangeException>();
        }

        Point3d[] duplicates = [samples[0], samples[1], samples[1], samples[3]];
        Point3d[][] separatedInputs =
        [
            duplicates,
            [samples[0], samples[1], new(1, 1, 0.5e-12), samples[3]],
            [new(2, 2, 2), new(2, 2, 2), new(2, 2, 2), new(2, 2, 2)],
        ];
        foreach (var mode in new[] { SplineInterpolationParameterization.ChordLength, SplineInterpolationParameterization.Centripetal })
        {
            foreach (var points in separatedInputs)
            {
                Action fit = () => BSplineCurve.Interpolate(points, parameterization: mode);
                await Assert.That(fit).Throws<ArgumentException>();
            }
        }

        var uniform = BSplineCurve.Interpolate(duplicates, parameterization: SplineInterpolationParameterization.Uniform);
        await Assert.That(uniform.Degree).IsEqualTo(3);
        await Assert.That(uniform.Evaluate(0)).IsEqualTo(samples[0]);
        await Assert.That(uniform.Evaluate(1)).IsEqualTo(samples[3]);
    }

    private static async Task CheckContinuity()
    {
        ICurve3d line = new LineSegment3d(new(0, 0, 0), new(10, 0, 0));
        await Assert.That(CurveContinuity.Evaluate(line, 0.5)).IsEqualTo(
            new CurveContinuity(CurveContinuityOrder.Third, CurveContinuityOrder.Third));
        Action nan = () => CurveContinuity.Evaluate(line, double.NaN);
        Action missing = () => CurveContinuity.Evaluate(null!, 0.5);
        Action pastEnd = () => CurveContinuity.Evaluate(line, line.DomainEnd + 1);
        await Assert.That(nan).Throws<ArgumentOutOfRangeException>();
        await Assert.That(missing).Throws<ArgumentNullException>();
        await Assert.That(pastEnd).Throws<ArgumentOutOfRangeException>();

        foreach (var side in new[] { SplineKnotSide.Right, SplineKnotSide.Left })
        {
            var curve = new FailingSegment(side);
            ArithmeticException? observed = null;
            try
            {
                CurveContinuity.Evaluate(curve, 0.5);
            }
            catch (ArithmeticException exception)
            {
                observed = exception;
            }

            await Assert.That(ReferenceEquals(observed, curve.Failure)).IsTrue();
            await Assert.That(curve.Calls.Count).IsEqualTo(side == SplineKnotSide.Right ? 1 : 2);
            await Assert.That(curve.Calls[^1]).IsEqualTo(side);
        }
    }

    private sealed class FailingSegment(SplineKnotSide failFrom) : ICurve3d
    {
        private readonly ICurve3d _segment = new LineSegment3d(new(0, 0, 0), new(10, 0, 0));

        public double DomainStart => _segment.DomainStart;

        public double DomainEnd => _segment.DomainEnd;

        public List<SplineKnotSide> Calls { get; } = [];

        public ArithmeticException Failure { get; } = new("The one-sided evaluation did not converge.");

        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
        {
            Calls.Add(side);
            if (side == failFrom)
                throw Failure;
            return _segment.EvaluateJet(parameter, side);
        }
    }
}
