using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class CoonsCornerRefinementTests
{
    [Test]
    [Arguments("curved")]
    [Arguments("graded")]
    [Arguments("flat")]
    public async Task Should_match_native_refinement_and_certify_every_face_sided_seam(string name)
    {
        var rows = await SolidCoreReference.ReadObservations("coons_corner_refinement", "TEDTOOLKIT_COONS_CORNER_REFINEMENT_REFERENCE");
        var ordinaryRow = rows[$"{name}-ordinary"];
        var faceRow = rows[$"{name}-face-sided"];
        var sides = MakeSides(ordinaryRow[0]);
        var baseline = Create(sides, false, ordinaryRow[1]);
        var selected = Create(sides, true, ordinaryRow[1]);

        await CheckShape(baseline, ordinaryRow);
        await CheckShape(selected, faceRow);
        if (name == "flat")
        {
            await Assert.That(selected.ControlPoints.SequenceEqual(baseline.ControlPoints)).IsTrue();
            return;
        }

        var lower = 0d;
        for (var i = 0; i < sides.Length; i++)
        {
            var part = SeamContinuityQueries.GetNormalAngleLowerBound(sides[i].Boundary, new(0, 1), baseline, sides[i].Support!.Surface);
            lower = Math.Max(lower, part ?? 0);
        }
        var limit = Math.Min(ordinaryRow[1], lower);
        await Assert.That(limit).IsGreaterThan(0);
        await Assert.That(faceRow[4]).IsLessThan(1e-7);
        await Assert.That(faceRow[8]).IsLessThan(1e-7);
        for (var i = 0; i < sides.Length; i++)
        {
            var datum = sides[i];
            var whole = SeamContinuityQueries.IsNormalAngleWithin(datum.Boundary, new(0, 1), selected, datum.Support!.Surface, limit, 2048);
            await Assert.That(whole).IsTrue();
            for (var at = 0; at <= 20; at++)
            {
                var t = at / 20d;
                var (u, v) = i switch { 0 => (0d, t), 1 => (t, 0d), 2 => (1d, t), _ => (t, 1d) };
                await Assert.That(selected.Evaluate(u, v).OffsetFrom(datum.Boundary.Evaluate(t)).Length).IsLessThan(3e-12);
                if (i is 0 or 2)
                    await Assert.That(Math.Abs(selected.EvaluateWithDerivatives(u, v).DerivativeU.Z)).IsLessThan(3e-12);
            }
        }
    }

    [Test]
    public async Task Should_propagate_cancellation_and_reject_a_free_regular_side()
    {
        var s = MakeSides(.01);
        await Assert.That(() => BSplineSurface.CreateCoonsCornerPatch(s[1], s[3], s[0], s[2], cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(() => BSplineSurface.CreateCoonsCornerPatch(s[1], s[3] with { Support = null }, s[0], s[2]))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_keep_an_exact_plane_with_zero_angle_tolerance()
    {
        var sides = MakeSides(0);
        var patch = Create(sides, true, 0);
        await Assert.That(patch.ControlPointCountU).IsEqualTo(4);
        await Assert.That(patch.ControlPointCountV).IsEqualTo(4);
        await Assert.That(patch.Evaluate(.37, .52).OffsetFrom(new(.37, .52, 0)).Length).IsLessThan(2e-13);
    }

    [Test]
    [Arguments("graded")]
    [Arguments("flat")]
    public async Task Should_build_a_face_on_the_original_corner_curves(string name)
    {
        var rows = await SolidCoreReference.ReadObservations("coons_corner_refinement", "TEDTOOLKIT_COONS_CORNER_REFINEMENT_REFERENCE");
        var row = rows[$"{name}-face-sided"];
        var s = MakeSides(row[0]);
        var sheet = BrepPrimitives.CreateCoonsCornerSheet(s[1], s[3], s[0] with { IsFaceSide = true },
            s[2] with { IsFaceSide = true }, tangencyToleranceRadians: row[1]);
        var record = BrepConverter.ToRecord(sheet);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Faces.Length).IsEqualTo((int)row[24]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)row[25]);
        await Assert.That(record.Vertices.Length).IsEqualTo((int)row[26]);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        int[] ordered = [1, 2, 3, 0];
        for (var i = 0; i < ordered.Length; i++)
        {
            var edge = restored.GetEdge(new(i));
            var source = s[ordered[i]].Boundary;
            for (var j = 0; j <= 4; j++)
                await Assert.That(edge.Curve.Evaluate(j / 4d).OffsetFrom(source.Evaluate(j / 4d)).Length).IsLessThan(1e-12);
        }
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.004, maximumEdgeLength: .2));
        await Assert.That(mesh.GetFacesWithTriangles(1).Single()).IsTrue();
    }

    [Test]
    public async Task Should_close_a_prepared_four_edge_opening_using_its_authored_support_trims()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var top = box.ClassifyPoint(new(.5, .5, 1)).Boundary!.Value.Face!.Value;
        Point3d[] corners = [new(.25, .25, 1), new(.75, .25, 1), new(.75, .75, 1), new(.25, .75, 1)];
        var cuts = new ICurve3d[4];
        for (var i = 0; i < cuts.Length; i++)
            cuts[i] = new LineSegment3d(corners[i], corners[(i + 1) % 4]);
        var divided = box.SplitFaceByCurves(top, cuts)!.Value;
        var opening = divided.Regions.First(region => divided.Body.GetFaceArea(region.Face) < .5).Face;
        var retained = divided.Body.RemoveFaces([opening]);
        await Assert.That(retained.IsManifoldSolid).IsFalse();

        var sides = new PreparedCoonsCornerEdge[4];
        var count = 0;
        for (var i = 0; i < retained.Edges.Length; i++)
        {
            BrepEdgeId id = new(i);
            if (!retained.IsLaminaEdge(id))
                continue;
            count++;
            var edge = retained.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max);
            var alongU = Math.Abs(b.X - a.X) > Math.Abs(b.Y - a.Y);
            var index = alongU ? (a.Y < .5 ? 0 : 1) : (a.X < .5 ? 2 : 3);
            sides[index] = new(id, IsReversed: alongU ? b.X < a.X : b.Y < a.Y, IsFaceSide: true);
        }
        await Assert.That(count).IsEqualTo(4);
        var closed = ExactRoundBuilder.TryClosePreparedCoonsCorner(retained, sides[0], sides[1], sides[2], sides[3], out var solid);
        await Assert.That(closed).IsTrue();
        await Assert.That(solid!.IsManifoldSolid).IsTrue();
        await Assert.That(solid.GetVolume()).IsEqualTo(box.GetVolume()).Within(1e-9);
        await Assert.That(solid.Faces.Length).IsEqualTo(retained.Faces.Length + 1);
        await Assert.That(retained.IsManifoldSolid).IsFalse();
        await Assert.That(ExactRoundBuilder.TryClosePreparedCoonsCorner(retained, sides[0], sides[1], sides[2], sides[2], out _))
            .IsFalse();
        var record = BrepConverter.ToRecord(solid);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsTrue();
    }

    [Test]
    public async Task Should_retain_the_apex_and_curves_of_a_corner_with_one_collapsed_side()
    {
        var plane = Support(.5, 0);
        var left = Line(0, 0, .5, 1);
        var right = Line(1, 0, .5, 1);
        var bottom = Line(0, 0, 1, 0);
        var top = new BSplineCurve(1, [new(.5, 1, 0), new(.5, 1, 0)], [0, 0, 1, 1]);
        var patch = BSplineSurface.CreateCoonsCornerPatch(new(bottom, new(plane, bottom)), new(top, null),
            new(left, new(plane, left), IsFaceSide: true), new(right, new(plane, right)));
        for (var i = 0; i <= 12; i++)
        {
            var t = i / 12d;
            await Assert.That(patch.Evaluate(t, 1).OffsetFrom(top.ControlPoints[0]).Length).IsLessThan(3e-13);
            await Assert.That(patch.Evaluate(t, 0).OffsetFrom(bottom.Evaluate(t)).Length).IsLessThan(3e-13);
            await Assert.That(patch.Evaluate(0, t).OffsetFrom(left.Evaluate(t)).Length).IsLessThan(3e-13);
            await Assert.That(patch.Evaluate(1, t).OffsetFrom(right.Evaluate(t)).Length).IsLessThan(3e-13);
        }
        var sheet = BrepPrimitives.CreateCoonsCornerSheet(new(bottom, new(plane, bottom)), new(top, null),
            new(left, new(plane, left), IsFaceSide: true), new(right, new(plane, right)));
        var record = BrepConverter.ToRecord(sheet);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Edges.Length).IsEqualTo(3);
        await Assert.That(record.Vertices.Length).IsEqualTo(3);
        await Assert.That(record.Loops.Single().Trims.Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(1);
    }

    [Test]
    public async Task Should_preserve_a_rational_boundary_to_the_model_tolerance()
    {
        var sides = MakeSides(0);
        var lower = new BSplineCurve(2, [default, new(.5, -.1, 0), new(1, 0, 0)], [-2, -2, -2, 3, 3, 3], [1, .85, 1]);
        var parameter = new BSplineCurve(2, [new(0, .5, 0), new(.5, .4, 0), new(1, .5, 0)], [5, 5, 5, 8, 8, 8], [1, .85, 1]);
        const double tolerance = 1e-6;
        var patch = BSplineSurface.CreateCoonsCornerPatch(new(lower, new(Support(0, 0), parameter)), sides[3], sides[0], sides[2],
            approximationTolerance: tolerance);
        await Assert.That(patch.Weights.IsEmpty).IsTrue();
        for (var i = 0; i <= 40; i++)
        {
            var t = i / 40d;
            await Assert.That(patch.Evaluate(t, 0).OffsetFrom(lower.Evaluate(double.Lerp(-2, 3, t))).Length)
                .IsLessThanOrEqualTo(tolerance);
        }
        var sheet = BrepPrimitives.CreateCoonsCornerSheet(new(lower, new(Support(0, 0), parameter)), sides[3], sides[0], sides[2],
            modelTolerance: tolerance);
        var record = BrepConverter.ToRecord(sheet);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true).GetEdge(new(0));
        await Assert.That(restored.Interval).IsEqualTo(new ParameterInterval(-2, 3));
        await Assert.That(((BSplineCurve)restored.Curve).Weights.SequenceEqual(lower.Weights)).IsTrue();
    }

    private static async Task CheckShape(BSplineSurface patch, double[] row)
    {
        await Assert.That(patch.ControlPointCountU).IsEqualTo((int)row[2]);
        await Assert.That(patch.ControlPointCountV).IsEqualTo((int)row[3]);
        (double U, double V)[] sites = [(.25, .25), (.125, .875), (.5, .25), (.82, .73)];
        var index = 12;
        foreach (var (u, v) in sites)
        {
            var expected = new Point3d(row[index], row[index + 1], row[index + 2]);
            index += 3;
            await Assert.That(patch.Evaluate(u, v).OffsetFrom(expected).Length).IsLessThan(3e-7);
        }
    }

    private static BSplineSurface Create(CoonsCornerSide[] sides, bool marked, double limit) =>
        BSplineSurface.CreateCoonsCornerPatch(sides[1], sides[3], sides[0] with { IsFaceSide = marked },
            sides[2] with { IsFaceSide = marked }, tangencyToleranceRadians: limit);

    private static CoonsCornerSide[] MakeSides(double amplitude) =>
    [
        new(Line(0, 0, 0, 1), new(Support(.5, 0), Line(0, 0, 0, 1))),
        new(Line(0, 0, 1, 0), new(Support(0, amplitude), Line(0, .5, 1, .5))),
        new(Line(1, 0, 1, 1), new(Support(.5, 0), Line(1, 0, 1, 1))),
        new(Line(0, 1, 1, 1), new(Support(1, amplitude), Line(0, .5, 1, .5))),
    ];

    private static BSplineCurve Line(double ax, double ay, double bx, double by) =>
        new LineSegment3d(new(ax, ay, 0), new(bx, by, 0)).ToBSplineCurve();

    private static BSplineSurface Support(double center, double amplitude) => new(2, 1,
        [new(0, center - .5, 0), new(0, center + .5, 0),
            new(.5, center - .5, -.25 * amplitude), new(.5, center + .5, .25 * amplitude),
            new(1, center - .5, 0), new(1, center + .5, 0)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
}
