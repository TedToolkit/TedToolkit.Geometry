// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.ExactRoundBuilderTests;

internal sealed class ReadSmoothInteriorStationSectionsTests
{
    /// <summary>Checks the native C² support crossing, the untouched rails and the detached local correction at the station.</summary>
    [Test]
    public async Task Should_extract_the_full_equal_area_jumps_at_the_pinned_cubic_crossing()
    {
        var definition = CreateFixture(curved: true);
        var station = Crossing(curved: true);
        var pair = ExactRoundBuilder.ReadSmoothInteriorStationSections(definition, station);
        var flatStation = Crossing(curved: false);
        var smooth = ExactRoundBuilder.ReadSmoothInteriorStationSections(CreateFixture(curved: false), flatStation);
        await Assert.That(pair).IsNotNull();
        await Assert.That(smooth).IsNotNull();
        await Assert.That(ExactRoundBuilder.ReadSmoothInteriorStationSections(definition, 0)).IsNull();
        await Assert.That(ExactRoundBuilder.ReadSmoothInteriorStationSections(definition, flatStation)).IsNull();

        const double limit = 1e-9;
        var maximumNormal = 0d;
        var maximumCurvature = 0d;
        for (var sample = 0; sample <= 8; sample++)
        {
            var t = sample / 8d;
            await Assert.That(pair!.TryRead(t, out var left, out var right, out var jump)).IsTrue();
            await Assert.That(smooth!.TryRead(t, out var smoothLeft, out var smoothRight, out _)).IsTrue();
            var flatA = Read(smoothLeft);
            var flatB = Read(smoothRight);
            await Assert.That(NormalJump(flatA, flatB)).IsLessThanOrEqualTo(limit);
            await Assert.That(Math.Abs(Curvature(flatA) - Curvature(flatB))).IsLessThanOrEqualTo(limit);

            var a = Read(left);
            var b = Read(right);
            var normal = NormalJump(a, b);
            maximumNormal = Math.Max(maximumNormal, normal);
            maximumCurvature = Math.Max(maximumCurvature, Math.Abs(Curvature(a) - Curvature(b)));
            await Assert.That(a.Position.Subtract(b.Position).Length).IsLessThanOrEqualTo(limit);
            if (sample is 0 or 8)
            {
                var (foot, n) = sample == 0 ? (Center(5, true).Along(new Vector3d(0, 1, 0), -2), new Vector3d(0, -1, 0)) : Foot(5, true);
                foreach (var jet in new[] { a, b })
                {
                    await Assert.That(jet.Position.Subtract(foot.OffsetFrom(default)).Length).IsLessThanOrEqualTo(limit);
                    await Assert.That(Math.Abs(jet.HeightFirst.Dot(n))).IsLessThanOrEqualTo(limit);
                    await Assert.That(Math.Abs(jet.HeightSecond.Dot(n))).IsLessThanOrEqualTo(limit);
                }
                await Assert.That(normal).IsLessThanOrEqualTo(limit);
                continue;
            }

            var correctedA = Correct(a, jump, t, SplineKnotSide.Left);
            var correctedB = Correct(b, jump, t, SplineKnotSide.Right);
            await Assert.That(CartesianGap(correctedA, correctedB)).IsLessThanOrEqualTo(limit);
            await Assert.That(NormalJump(correctedA, correctedB)).IsLessThanOrEqualTo(limit);
            await Assert.That(Math.Abs(Curvature(correctedA) - Curvature(correctedB))).IsLessThanOrEqualTo(limit);
        }
        await Assert.That(maximumNormal).IsGreaterThan(1e-6);
        await Assert.That(maximumCurvature).IsGreaterThan(1e-6);
    }

    private readonly record struct MeasuredJet(Vector3d Position, Vector3d HeightFirst, Vector3d HeightSecond,
        Vector3d StationFirst, Vector3d Mixed, Vector3d StationSecond);

    private static MeasuredJet Read(SmoothInteriorSectionJet jet) => new(Midpoint(jet.Section.Value),
        Midpoint(jet.Section.HeightDerivative), Midpoint(jet.Section.HeightSecondDerivative), Midpoint(jet.StationFirst.Value),
        Midpoint(jet.StationFirst.HeightDerivative), Midpoint(jet.StationSecond.Value));

    private static MeasuredJet Correct(MeasuredJet jet, SmoothInteriorJumpJet jump, double t, SplineKnotSide side)
    {
        const double lambda = .15;
        var width = lambda * 4 * t * (1 - t);
        var widthFirst = lambda * 4 * (1 - 2 * t);
        const double widthSecond = -8 * lambda;
        var (g, g2) = SmoothInteriorCorrection.EvaluateKernels(0, width, side);
        var first = Midpoint(jump.First.Value);
        var firstHeight = Midpoint(jump.First.HeightDerivative);
        var firstHeightSecond = Midpoint(jump.First.HeightSecondDerivative);
        var second = Midpoint(jump.Second.Value);
        var secondHeight = Midpoint(jump.Second.HeightDerivative);
        return new(jet.Position.Subtract(first.Scale(g.Value)).Subtract(second.Scale(g2.Value)),
            jet.HeightFirst.Add(firstHeight.Scale(width).Add(first.Scale(widthFirst)).Scale(3d / 16)),
            jet.HeightSecond.Add(firstHeightSecond.Scale(width).Add(firstHeight.Scale(2 * widthFirst)).Add(first.Scale(widthSecond)).Scale(3d / 16)),
            jet.StationFirst.Subtract(first.Scale(g.FirstDerivative)).Subtract(second.Scale(g2.FirstDerivative)),
            jet.Mixed.Subtract(firstHeight.Scale(g.FirstDerivative)).Subtract(secondHeight.Scale(g2.FirstDerivative))
                .Add(second.Scale(3 * widthFirst / 32)),
            jet.StationSecond.Subtract(first.Scale(g.SecondDerivative)).Subtract(second.Scale(g2.SecondDerivative)));
    }

    private static double CartesianGap(MeasuredJet a, MeasuredJet b)
    {
        double[] gaps = [a.Position.Subtract(b.Position).Length, a.HeightFirst.Subtract(b.HeightFirst).Length,
            a.HeightSecond.Subtract(b.HeightSecond).Length, a.StationFirst.Subtract(b.StationFirst).Length,
            a.Mixed.Subtract(b.Mixed).Length, a.StationSecond.Subtract(b.StationSecond).Length];
        return gaps.Max();
    }

    private static double NormalJump(MeasuredJet a, MeasuredJet b)
    {
        var first = Normal(a);
        var second = Normal(b);
        return Math.Atan2(first.Cross(second).Length, first.Dot(second));
    }

    private static double Curvature(MeasuredJet jet) => Normal(jet).Dot(jet.StationSecond) / jet.StationFirst.Dot(jet.StationFirst);

    private static Vector3d Normal(MeasuredJet jet)
    {
        var normal = jet.StationFirst.Cross(jet.HeightFirst);
        return normal.TryNormalizeDirection(out var unit) ? unit : throw new ArithmeticException("Singular station.");
    }

    private static Vector3d Midpoint(RoundedVector3d v) => new(double.Lerp(v.X.Low, v.X.High, .5),
        double.Lerp(v.Y.Low, v.Y.High, .5), double.Lerp(v.Z.Low, v.Z.High, .5));

    internal static HighOrderRoundSurface3d CreateFixture(bool curved)
    {
        var wall = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 0, 10), new(10, 0, 0), new(10, 0, 10)], [0, 0, 1, 1], [0, 0, 1, 1]);
        double[] controlsX = [0, 10d / 6, 5, 50d / 6, 10];
        var controls = new Point3d[10];
        for (var i = 0; i < controlsX.Length; i++)
        {
            var x = controlsX[i];
            for (var j = 0; j < 2; j++)
            {
                var y = 10d * j;
                controls[2 * i + j] = new(x, y, .2 * (x - 5) + .3 * y + (curved && i == 4 ? 1 : 0));
            }
        }
        var top = new BSplineSurface(3, 1, controls, [0, 0, 0, 0, .5, 1, 1, 1, 1], [0, 0, 1, 1]);
        var a = Center(1, curved);
        var b = Center(9, curved);
        return ExactRoundBuilder.CreateHighOrderRoundSurface(new(wall, -2), new(top, 2), new LineSegment3d(a, b),
            Seed(new(a.X / 10, a.Z / 10), new(b.X / 10, b.Z / 10)),
            Seed(new(.1, Foot(1, curved).Point.Y / 10), new(.9, Foot(9, curved).Point.Y / 10)),
            2, tolerance: 1e-11);
    }

    private static BSplineCurve2d Seed(Point2d a, Point2d b) => new(1, [a, b], [0, 0, 1, 1]);

    internal static double Crossing(bool curved)
    {
        var start = Center(1, curved);
        var chord = Center(9, curved).OffsetFrom(start);
        return Center(5, curved).OffsetFrom(start).Dot(chord) / chord.Dot(chord);
    }

    private static Point3d Center(double x, bool curved)
    {
        var (point, normal) = Foot(x, curved);
        return point.Along(normal, 2);
    }

    private static (Point3d Point, Vector3d Normal) Foot(double x, bool curved)
    {
        var d = curved ? Math.Max(0, x - 5) : 0;
        var n = new Vector3d(-(.2 + .024 * d * d), -.3, 1);
        var unit = n.Divide(n.Length);
        var y = 2 - 2 * unit.Y;
        return (new(x, y, .2 * (x - 5) + .3 * y + .008 * d * d * d), unit);
    }
}
