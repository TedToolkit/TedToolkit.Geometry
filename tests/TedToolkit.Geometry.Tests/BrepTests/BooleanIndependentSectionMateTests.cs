// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class BooleanIndependentSectionMateTests
{
    /// <summary>Intersects a curved-ended bar with a round run-out prism whose two straight mates retain different clocks.</summary>
    [Test]
    public async Task Should_retime_forward_and_reversed_mates_on_a_transverse_round_intersection()
    {
        const double radius = 20;
        const double halfWidth = 5;
        const double reach = 2;
        const double height = 10;
        var end = Math.Sqrt(radius * radius - halfWidth * halfWidth);
        var angle = Math.Asin(halfWidth / radius);
        var circle = new Circle3d(Frame3d.Identity, radius);
        var bar = BrepPrimitives.CreateLinearSweep([
            Line(new(0, -halfWidth, 0), new(end, -halfWidth, 0)),
            new CircularArc3d(circle, -angle, angle).ToBSplineCurve(),
            Line(new(end, halfWidth, 0), new(0, halfWidth, 0)),
            Line(new(0, halfWidth, 0), new(0, -halfWidth, 0)),
        ], new(0, 0, 1), height);

        const double strip = reach / 10;
        var firstContact = new Point2d(reach, 0);
        var secondContact = new Point2d(0, reach);
        var behindSecond = new Point2d(-strip, reach);
        var behindCorner = new Point2d(-strip, -strip);
        var behindFirst = new Point2d(reach, -strip);
        var profile = new PlanarProfileLoop([
            new ProfileArc(new(reach, reach), reach, -Math.PI / 2, -Math.PI / 2),
            new ProfileLine(secondContact, behindSecond),
            new ProfileLine(behindSecond, behindCorner),
            new ProfileLine(behindCorner, behindFirst),
            new ProfileLine(behindFirst, firstContact),
        ]);
        if (!Frame3d.TryCreate(new(0, -halfWidth, height), new(0, 0, -1), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("Cannot construct the test frame.");

        var past = bar.GetBounds().Size.Length + end + reach;
        var prism = BrepPrimitives.CreateProfilePrism(new(profile, []), frame, -past, end + past);
        var overlap = Brep.Boolean(bar, prism, BrepBooleanOperation.Intersection);

        await Assert.That(overlap.IsManifoldSolid).IsTrue();
        await Assert.That(overlap.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(overlap.Faces.Length).IsEqualTo(5);
        await Assert.That(overlap.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(overlap.GetVolume(1e-7)).IsEqualTo(RoundOverlapVolume()).Within(1e-5);

        var witness = frame.ToWorld(new Point3d(.2, .2, end * .5));
        var inside = overlap.ClassifyPoint(witness);
        await Assert.That(inside.Region.HasValue).IsTrue();
        await Assert.That(overlap.GetRegion(inside.Region.GetValueOrDefault()).IsVoid).IsFalse();

        static BSplineCurve Line(Point3d start, Point3d finish) => new LineSegment3d(start, finish).ToBSplineCurve();

        static double RoundOverlapVolume()
        {
            // Substitute y = -3 - 2 cos(t) in the cylindrical-end width integral.
            const int steps = 512;
            var step = Math.PI / (2 * steps);
            var sum = 0d;
            for (var i = 1; i < steps; i++)
            {
                var (sin, cos) = Math.SinCos(i * step);
                var y = -3 - 2 * cos;
                sum += (i % 2 == 0 ? 2 : 4) * Math.Sqrt(400 - y * y) * 4 * sin * (1 - sin);
            }
            return sum * step / 3;
        }
    }
}
