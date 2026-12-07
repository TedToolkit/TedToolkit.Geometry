using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class RetainedSweepTests
{
    private static readonly Point3d AxisOrigin = new(1, -2, 3);
    private static readonly Vector3d Axis = new(0, 0, 2);

    [Test]
    public async Task Should_select_the_original_screw_definition_or_form_at_the_certificate_bound()
    {
        var native = await Read("screw-sweep-retained");
        var body = CreateScrew();
        var (id, uv, sweep) = FindBottomWall(body, native[0], native[1]);
        var support = new BrepFaceSurface3d(body.GetFace(id));
        var exact = support.Evaluate(uv);
        var form = support.Evaluate(uv, sweep.FormDeviationBound);

        await Assert.That(exact.OffsetFrom(ReadPoint(native, 4)).Length).IsLessThan(1e-12);
        await Assert.That(form.OffsetFrom(ReadPoint(native, 7)).Length).IsLessThan(1e-12);
        await Assert.That(support.Evaluate(uv, Math.BitDecrement(sweep.FormDeviationBound))).IsEqualTo(exact);
        await Assert.That(support.Evaluate(uv, double.PositiveInfinity)).IsEqualTo(form);
        await Assert.That(exact.OffsetFrom(form).Length).IsGreaterThan(1e-5);
        await Assert.That(exact.OffsetFrom(form).Length).IsLessThanOrEqualTo(sweep.FormDeviationBound);

        var (_, du, dv) = support.EvaluateWithDerivatives(uv);
        await Assert.That(support.TryGetNormal(uv, out var normal)).IsTrue();
        await Assert.That(normal.Cross(du.Cross(dv)).Length).IsLessThan(1e-12);
        var exactConverged = support.TryGetClosestPoint(exact, new(uv.X + .008, uv.Y - .02), out var foot);
        await Assert.That(exactConverged).IsTrue();
        await Assert.That(foot.Distance).IsLessThan(1e-12);

        var restored = BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true);
        var portable = new BrepFaceSurface3d(restored.GetFace(id));
        await Assert.That(portable.ProceduralSweep).IsNull();
        await Assert.That(portable.Evaluate(uv).OffsetFrom(form).Length).IsLessThan(1e-13);
    }

    [Test]
    public async Task Should_keep_the_sweep_chart_under_copy_cut_reverse_swap_and_uniform_motion()
    {
        var native = await Read("screw-sweep-retained");
        var body = CreateScrew();
        var (id, uv, sweep) = FindBottomWall(body, native[0], native[1]);
        var copied = body.Copy().GetFace(id).ProceduralSweep!;
        await Assert.That(copied.Evaluate(uv.X, uv.Y).OffsetFrom(ReadPoint(native, 10)).Length).IsLessThan(1e-12);
        var piece = sweep.Extract(new(0, 0, .04 * Math.Tau, 1));
        await Assert.That(piece.Evaluate(uv.X, uv.Y).OffsetFrom(ReadPoint(native, 13)).Length).IsLessThan(1e-12);
        await Assert.That(() => piece.Evaluate(.07 * Math.Tau, uv.Y)).Throws<ArgumentOutOfRangeException>();
        var reversed = sweep.ReverseU();
        var ru = .08 * Math.Tau - uv.X;
        var original = sweep.EvaluateWithDerivatives(uv.X, uv.Y);
        var reversedJet = reversed.EvaluateWithDerivatives(ru, uv.Y);
        await Assert.That(reversedJet.Point.OffsetFrom(ReadPoint(native, 16)).Length).IsLessThan(1e-12);
        await Assert.That(reversedJet.DerivativeU.Add(original.DerivativeU).Length).IsLessThan(1e-12);
        var swapped = body.GetFace(id).SwapParameterAxes().ProceduralSweep!;
        var swappedJet = swapped.EvaluateWithDerivatives(uv.Y, uv.X);
        await Assert.That(swappedJet.Point.OffsetFrom(ReadPoint(native, 19)).Length).IsLessThan(1e-12);
        await Assert.That(swappedJet.DerivativeU.Subtract(original.DerivativeV).Length).IsLessThan(1e-12);
        await Assert.That(swappedJet.DerivativeV.Subtract(original.DerivativeU).Length).IsLessThan(1e-12);

        var mapped = sweep.Reparameterize(new(3, -2, 3 + .16 * Math.Tau, 2));
        var mappedJet = mapped.EvaluateWithDerivatives(3 + 2 * uv.X, -2 + 4 * uv.Y);
        await Assert.That(mappedJet.Point.OffsetFrom(original.Point).Length).IsLessThan(1e-12);
        await Assert.That(mappedJet.DerivativeU.Scale(2).Subtract(original.DerivativeU).Length).IsLessThan(1e-12);
        await Assert.That(mappedJet.DerivativeV.Scale(4).Subtract(original.DerivativeV).Length).IsLessThan(1e-12);

        var motion = new Transform3d(new(4, -2, 5), new(0, 2, 0), new(-2, 0, 0), new(0, 0, 2));
        var moved = body.Transform(motion).GetFace(id).ProceduralSweep!;
        var movedPoint = moved.Evaluate(uv.X, uv.Y);
        await Assert.That(movedPoint.OffsetFrom(ReadPoint(native, 22)).Length).IsLessThan(2e-12);
        await Assert.That(moved.FormDeviationBound).IsEqualTo(native[3]).Within(3e-11);
        await Assert.That(movedPoint.OffsetFrom(moved.NurbsForm.Evaluate(uv.X, uv.Y)).Length)
            .IsLessThanOrEqualTo(moved.FormDeviationBound);
        var shift = new Vector3d(1, -5, 6);
        var twice = body.Transform(motion).Translate(shift).GetFace(id).ProceduralSweep!;
        await Assert.That(twice.Evaluate(uv.X, uv.Y).OffsetFrom(movedPoint.Along(shift, 1)).Length).IsLessThan(2e-12);
        await Assert.That(body.Scale(new(2, 1, 2)).GetFace(id).ProceduralSweep).IsNull();
        await Assert.That(body.Scale(new(1, -1, 1)).GetFace(id).ProceduralSweep).IsNull();
    }

    [Test]
    public async Task Should_retain_the_correct_side_of_a_path_joint_after_extraction()
    {
        var native = await Read("procedural-path-sweep-joint");
        var section = new BSplineCurve(3, [new(0, -.2, .1), new(0, .14, .28), new(0, -.08, .47), new(0, .22, .65)],
            [0, 0, 0, 0, 1, 1, 1, 1], [1, .8, 1.2, 1]);
        var path = new BSplineCurve(2, [default, new(1, 0, 0), new(2, 0, 0), new(3, 0, 0), new(3, 1, 0)],
            [0, 0, 0, .4, .4, 1, 1, 1], [1, 1, 1, Math.Sqrt(0.5), 1]);
        var placed = BrepPrimitives.CreatePlacedSweep([section], [path], capEnds: false);
        await Assert.That(placed.Route).IsEqualTo(SweepRoute.Curve);
        var sweep = placed.Body.GetFace(new(0)).ProceduralSweep!;
        await Assert.That(sweep).IsNotNull();
        var pieces = new[] { sweep.Extract(new(0, 0, .4, 1)), sweep.Extract(new(.4, 0, 1, 1)) };
        for (var i = 0; i < pieces.Length; i++)
        {
            var (position, du, dv) = pieces[i].EvaluateWithDerivatives(.4, .6);
            await Assert.That(position.OffsetFrom(ReadPoint(native, i * 9)).Length).IsLessThan(3e-12);
            await Assert.That(du.Subtract(ReadPoint(native, i * 9 + 3).OffsetFrom(default)).Length).IsLessThan(2e-9);
            await Assert.That(dv.Subtract(ReadPoint(native, i * 9 + 6).OffsetFrom(default)).Length).IsLessThan(3e-12);
        }
    }

    private static Brep CreateScrew()
    {
        Point3d a = new(3, -2, 3), b = new(4, -2, 3), c = new(4, -2, 3.5), d = new(3, -2, 3.5);
        return BrepPrimitives.CreateScrewSweep([new LineSegment3d(a, b), new LineSegment3d(b, c),
            new LineSegment3d(c, d), new LineSegment3d(d, a)], AxisOrigin, Axis, 2.8, 0.08, tolerance: 0.01);
    }

    private static (BrepFaceId Id, Point2d Uv, BrepSweepSurface3d Sweep) FindBottomWall(Brep body, double u, double v)
    {
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            if (body.GetFace(id).ProceduralSweep is not { } sweep || Math.Abs(sweep.Evaluate(0, .5).Z - 3) > 1e-12)
                continue;
            var outward = sweep.Evaluate(0, 0).X < sweep.Evaluate(0, 1).X;
            return (id, new(u, outward ? v : 1 - v), sweep);
        }
        throw new InvalidOperationException("The initial radial wall was not retained.");
    }

    private static async Task<double[]> Read(string key) => (await CurvatureSampleReference.Read())[key];

    private static Point3d ReadPoint(double[] row, int index) => new(row[index], row[index + 1], row[index + 2]);
}
