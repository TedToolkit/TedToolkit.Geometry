namespace TedToolkit.Geometry.Tests;

internal sealed class SelectedSurfaceSectionTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Bounds2d PlaneWindow = new(-1, -1, 2, 2);
    private static readonly BSplineSurface Plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(PlaneWindow);
    private static readonly Lazy<SectionFixture> Closed = new(CreateClosed);
    private static readonly Lazy<SectionFixture> Branches = new(CreateBranches);

    [Test]
    public async Task Should_select_each_arc_by_its_leaving_tangent_and_preserve_both_lifts()
    {
        var fixture = Closed.Value;
        var native = await ReadNative();
        var t = .2 * Math.PI;
        var start = CircleAt(t);
        var end = CircleAt(.7 * Math.PI);
        var direction = new Vector3d(-Math.Sin(t), Math.Cos(t), 0);
        var pieces = 0;
        foreach (var forward in new[] { true, false })
        {
            var path = Select(fixture, new(start, end, direction.Scale(forward ? 1 : -1)));
            pieces += path.Pieces.Length;
            await Assert.That(path.Length).IsEqualTo((forward ? .5 : 1.5) * Math.PI * .25).Within(3e-6);
            await CheckEnds(path, start, end);
            await CompareNative(fixture, path, native[forward ? "circle-positive" : "circle-negative"]);
        }
        await Assert.That(pieces).IsEqualTo(3);
        var accepted = fixture.Intersection.TrySelectPath(new(start, end, new(0, 0, 1)), out var refused, Tolerance);
        await Assert.That(accepted).IsEqualTo(native["circle-refusal"][0] == 1);
        await Assert.That(refused).IsNull();
    }

    [Test]
    [Arguments("longest")]
    [Arguments("reference")]
    [Arguments("reverse")]
    public async Task Should_match_native_candidate_ranking_and_end_clipping(string name)
    {
        var native = await ReadNative();
        var fixture = Branches.Value;
        var selection = name switch
        {
            "reference" => new SurfaceSectionSelection(ReferencePoint: new(.2, .55, .01)),
            "reverse" => new(new(.25, 1, 0), new(.25, .2, 0)),
            _ => default,
        };
        var path = Select(fixture, selection);
        await Assert.That(path.Pieces.Length).IsEqualTo(1);
        await Assert.That(path.Length).IsEqualTo(native[name][1]).Within(1e-8);
        if (selection.Start is { } start && selection.End is { } end)
            await CheckEnds(path, start, end);
        await CompareNative(fixture, path, native[name]);
    }

    [Test]
    public async Task Should_choose_the_opposite_copy_of_a_closed_contact_when_departing_in_reverse()
    {
        var fixture = Closed.Value;
        var curve = fixture.Intersection.Curves[0].Curve;
        var seam = curve.Evaluate(curve.DomainStart);
        var end = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .4));
        var heading = curve.EvaluateWithDerivative(curve.DomainEnd, SplineKnotSide.Left).Derivative.Scale(-1);
        var path = Select(fixture, new(seam, end, heading));
        await Assert.That(path.Pieces.Length).IsEqualTo(1);
        await CheckEnds(path, seam, end);
    }

    [Test]
    public async Task Should_preserve_the_native_short_tail_and_both_clipped_parameter_curves()
    {
        var native = (await ReadNative())["short-tail"];
        Point3d[] points = [default, new(1, 0, 0), new(1, 1e-5, 0), new(1, 5e-5, 0)];
        double[] knots = [0, 0, 1, 2, 3, 3];
        var curve = new BSplineCurve(1, points, knots);
        var other = new BSplineCurve(1, [new(0, .5, 0), new(1, .5, 0), new(2, .5, 0), new(3, .5, 0)], knots);
        var sleeve = new BSplineSurface(1, 1, points.SelectMany(p => new[] { p with { Z = -1 }, p with { Z = 1 } }).ToArray(),
            knots, [0, 0, 1, 1]);
        var captured = new SplineSurfaceIntersection([new(curve, curve, other, 0, 0, SplineSectionKind.Crossing)], [], [], [], null);
        var found = captured.TrySelectPath(new(new(.2, 0, 0), new(1, 4e-6, 0)), out var path, 1e-7);
        await Assert.That(found).IsTrue();
        var piece = path!.Pieces[0];
        var count = (int)native[0];
        await Assert.That(count).IsEqualTo(3);
        await Assert.That(piece.Curve.ControlPoints.Length).IsEqualTo(count);
        var knotCount = count + 2;
        for (var i = 0; i < knotCount; i++)
            await Assert.That(piece.Curve.Knots[i]).IsEqualTo(native[1 + i]).Within(1e-10);
        for (var i = 0; i < count; i++)
        {
            var index = 1 + knotCount + i * 3;
            var point = new Point3d(native[index], native[index + 1], native[index + 2]);
            await Assert.That(piece.Curve.ControlPoints[i].OffsetFrom(point).Length).IsLessThan(1e-10);
        }
        for (var i = 0; i <= 8; i++)
        {
            var parameter = double.Lerp(piece.Curve.DomainStart, piece.Curve.DomainEnd, i / 8d);
            var point = piece.Curve.Evaluate(parameter);
            var uv = piece.FirstParameters.Evaluate(parameter);
            var st = piece.SecondParameters.Evaluate(parameter);
            await Assert.That(Plane.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(1e-10);
            await Assert.That(sleeve.Evaluate(st.X, st.Y).OffsetFrom(point).Length).IsLessThan(1e-10);
        }
    }

    private static SplineSurfaceIntersectionPath Select(SectionFixture fixture, SurfaceSectionSelection selection) =>
        fixture.Intersection.TrySelectPath(selection, out var path, Tolerance) ? path :
            throw new InvalidOperationException("The requested section path must exist.");

    private static async Task CheckEnds(SplineSurfaceIntersectionPath path, Point3d start, Point3d end)
    {
        var first = path.Pieces[0].Curve;
        var last = path.Pieces[^1].Curve;
        await Assert.That(first.Evaluate(first.DomainStart).OffsetFrom(start).Length).IsLessThan(Tolerance);
        await Assert.That(last.Evaluate(last.DomainEnd).OffsetFrom(end).Length).IsLessThan(Tolerance);
    }

    private static async Task CompareNative(SectionFixture fixture, SplineSurfaceIntersectionPath path, double[] native)
    {
        await Assert.That(native[0]).IsEqualTo(1d);
        var pieces = path.Pieces.ToArray();
        for (var i = 2; i < native.Length; i += 3)
        {
            var point = new Point3d(native[i], native[i + 1], native[i + 2]);
            await Assert.That(pieces.Any(piece => piece.Curve.DropPoint(point,
                new(CurvePointQuery.Intersect, 2 * Tolerance)).Solution is { } hit && hit.Distance < 2 * Tolerance))
                .IsTrue().Because($"native sample {point}");
        }
        foreach (var piece in pieces)
        {
            var curve = piece.Curve;
            var first = piece.FirstParameters;
            var second = piece.SecondParameters;
            await Assert.That(first.DomainStart).IsEqualTo(curve.DomainStart);
            await Assert.That(first.DomainEnd).IsEqualTo(curve.DomainEnd);
            await Assert.That(second.DomainStart).IsEqualTo(curve.DomainStart);
            await Assert.That(second.DomainEnd).IsEqualTo(curve.DomainEnd);
            for (var i = 0; i <= 8; i++)
            {
                var t = double.Lerp(curve.DomainStart, curve.DomainEnd, i / 8d);
                var p = curve.Evaluate(t);
                var a = first.Evaluate(t);
                var b = second.Evaluate(t);
                await Assert.That(fixture.Surface.Evaluate(a.X, a.Y).OffsetFrom(p).Length).IsLessThan(Tolerance);
                await Assert.That(Plane.Evaluate(b.X, b.Y).OffsetFrom(p).Length).IsLessThan(Tolerance);
            }
        }
    }

    private static SectionFixture CreateClosed()
    {
        double[] squareHeight = [.25, -.25, .25];
        var controls = (from i in Enumerable.Range(0, 3) from j in Enumerable.Range(0, 3)
                        select new Point3d(i / 2d, j / 2d, squareHeight[i] + squareHeight[j] - .0625)).ToArray();
        return Create(new(2, 2, controls, [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]));
    }

    private static SectionFixture CreateBranches() => Create(new(2, 1,
        [new(0, 0, .1875), new(0, 1, .1875), new(.5, 0, -.3125), new(.5, 1.5, -.3125), new(1, 0, .1875), new(1, 2, .1875)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]));

    private static SectionFixture Create(BSplineSurface surface) =>
        new(surface, SurfaceIntersections.IntersectSplines(surface, Unit, Plane, PlaneWindow, Tolerance / 2));

    private static Point3d CircleAt(double angle) => new(.5 + .25 * Math.Cos(angle), .5 + .25 * Math.Sin(angle), 0);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("selected_surface_sections", "TEDTOOLKIT_SELECTED_SURFACE_SECTIONS_REFERENCE");

    private sealed record SectionFixture(BSplineSurface Surface, SplineSurfaceIntersection Intersection);
}
