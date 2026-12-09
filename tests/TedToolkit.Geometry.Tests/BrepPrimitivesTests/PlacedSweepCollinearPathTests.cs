// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class PlacedSweepCollinearPathTests
{
    [Test]
    public async Task Should_use_one_wall_chart_for_the_uneven_collinear_path_split()
    {
        Point3d a = default, b = new(0, 2, 0), c = new(0, 2, 1), d = new(0, 0, 1);
        ICurve3d[] profile = [new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, d), new LineSegment3d(d, a)];
        var first = Line(default, new(1, 0, 0));
        var second = Line(new(1, 0, 0), new(4, 0, 0));

        var result = BrepPrimitives.CreatePlacedSweep(profile, [first, second], SweepTransport.Translate);
        var body = result.Body;

        await Assert.That(result.Route).IsEqualTo(SweepRoute.Curve);
        await Assert.That(result.Placements.Middle.Origin.X).IsEqualTo(2d).Within(1e-12);
        await Assert.That(result.Placements.End.Origin.X).IsEqualTo(4d).Within(1e-12);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(8d).Within(1e-9);

        var walls = body.Faces.ToArray().Select(face => face.NurbsForm).Where(surface =>
        {
            var v = double.Lerp(surface.DomainV.Start, surface.DomainV.End, .5);
            return surface.Evaluate(surface.DomainU.End, v).X - surface.Evaluate(surface.DomainU.Start, v).X > 3.9;
        }).ToArray();
        await Assert.That(walls.Length).IsEqualTo(4);
        foreach (var wall in walls)
        {
            await Assert.That(wall.KnotsU.Length).IsEqualTo(4);
            var u = double.Lerp(wall.DomainU.Start, wall.DomainU.End, .25);
            var v = double.Lerp(wall.DomainV.Start, wall.DomainV.End, .5);
            await Assert.That(wall.Evaluate(u, v).X).IsEqualTo(1d).Within(1e-12);
        }
    }

    [Test]
    public async Task Should_keep_the_quadratic_after_the_pinned_four_millimeter_run()
    {
        var quadratic = new BSplineCurve(2, [new(4, 0, 0), new(5, 0, 0), new(6, 1, 0)], [0, 0, 0, 1, 1, 1]);
        var curves = BrepPrimitives.CollapsePlacedSweepPathLines(
            [Line(default, new(1, 0, 0)), Line(new(1, 0, 0), new(4, 0, 0)), quadratic], Brep.DefaultTolerance);

        await Assert.That(curves.Length).IsEqualTo(2);
        await Assert.That(curves[0].Degree).IsEqualTo(1);
        await Assert.That(curves[0].ControlPoints.Length).IsEqualTo(2);
        await Assert.That(curves[0].ControlPoints[0]).IsEqualTo(default(Point3d));
        await Assert.That(curves[0].ControlPoints[1]).IsEqualTo(new Point3d(4, 0, 0));
        await Assert.That(ReferenceEquals(curves[1], quadratic)).IsTrue();
    }

    [Test]
    public async Task Should_retain_backtracking_off_line_disconnected_rational_and_short_angled_pieces()
    {
        var rational = new BSplineCurve(1, [default, new(1, 0, 0)], [0, 0, 1, 1], [1, 2]);
        const double shortOffset = Brep.DefaultTolerance / 4;
        BSplineCurve[][] pairs =
        [
            [Line(default, new(2, 0, 0)), Line(new(2, 0, 0), new(1, 0, 0))],
            [Line(default, new(1, 2e-5, 0)), Line(new(1, 2e-5, 0), new(3, 0, 0))],
            [Line(default, new(1, 6e-6, 0)), Line(new(1, 1.5e-5, 0), new(3, 0, 0))],
            [rational, Line(new(1, 0, 0), new(3, 0, 0))],
            [Line(default, new(shortOffset, shortOffset, 0)), Line(new(shortOffset, shortOffset, 0), new(1, 0, 0))],
        ];
        foreach (var pair in pairs)
        {
            var curves = BrepPrimitives.CollapsePlacedSweepPathLines(pair, Brep.DefaultTolerance);
            await Assert.That(curves.Length).IsEqualTo(2);
            await Assert.That(ReferenceEquals(curves[0], pair[0])).IsTrue();
            await Assert.That(ReferenceEquals(curves[1], pair[1])).IsTrue();
        }
    }

    [Test]
    [Arguments(1e-5, 1.5, 0d)]
    [Arguments(1e-6, 1d, 2e-6)]
    public async Task Should_use_the_working_tolerance_when_joining_a_near_collinear_run(double tolerance, double x, double y)
    {
        var join = new Point3d(1, 2e-6, 0);
        var result = BrepPrimitives.CreatePlacedSweep([new LineSegment3d(default, new(0, 0, 1))],
            [Line(default, join), Line(join, new(3, 0, 0))], SweepTransport.Translate, capEnds: false, modelTolerance: tolerance);

        await Assert.That(result.Route).IsEqualTo(SweepRoute.Curve);
        await Assert.That(result.Placements.Middle.Origin.X).IsEqualTo(x).Within(1e-12);
        await Assert.That(result.Placements.Middle.Origin.Y).IsEqualTo(y).Within(1e-12);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
    }

    [Test]
    [Arguments(double.NaN)]
    [Arguments(double.PositiveInfinity)]
    [Arguments(double.NegativeInfinity)]
    public async Task Should_refuse_a_nonfinite_run_tolerance_even_on_an_empty_chain(double tolerance)
    {
        Action normalize = () => BrepPrimitives.CollapsePlacedSweepPathLines([], tolerance);
        await Assert.That(normalize).Throws<ArgumentOutOfRangeException>();
    }

    private static BSplineCurve Line(Point3d start, Point3d end) => new LineSegment3d(start, end).ToBSplineCurve();
}
