using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class BallPatchSurfaceTests
{
    private static readonly Point3d Center = new(1, 2, 3);
    private const double Radius = 2;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_offset_in_the_direction_of_the_natural_normal(bool inward)
    {
        var rows = await ReadNative();
        var row = rows[inward ? "ball-patch-inward" : "ball-patch-outward"];
        var patch = CreatePatch(inward);
        var sign = inward ? -1 : 1;
        await Assert.That(patch.WouldOffsetCollapse(-2 * sign)).IsEqualTo(row[1] == 1).And.IsTrue();
        await Assert.That(patch.WouldOffsetCollapse(-1.9 * sign, .125)).IsEqualTo(row[2] == 1).And.IsTrue();
        await Assert.That(!patch.TryOffset(-2 * sign, out _)).IsEqualTo(row[3] == 1).And.IsTrue();
        await Assert.That(patch.WouldOffsetCollapse(-1.9 * sign)).IsFalse();
        await Assert.That(patch.TryOffset(.5, out var offset)).IsTrue();
        var result = offset!;
        var expectedRadius = Radius + sign * .5;
        await Assert.That(result.Label).IsEqualTo(new BallPatchLabel(Center, expectedRadius));
        await Assert.That(result.Label.Radius).IsEqualTo(row[0]);
        await Assert.That(result.Spline.Weights.SequenceEqual(patch.Spline.Weights)).IsTrue();
        await Assert.That(result.Spline.KnotsU.SequenceEqual(patch.Spline.KnotsU)).IsTrue();
        await Assert.That(result.Spline.KnotsV.SequenceEqual(patch.Spline.KnotsV)).IsTrue();
        await AssertJet(result, row, 4);
        for (var u = 0; u <= 4; u++)
        for (var v = 0; v <= 4; v++)
        {
            var direction = result.Evaluate(u / 4d, v / 4d).OffsetFrom(Center);
            await Assert.That(Math.Abs(direction.Length - expectedRadius)).IsLessThan(1e-12);
            var source = patch.Evaluate(u / 4d, v / 4d);
            await Assert.That(result.Evaluate(u / 4d, v / 4d).OffsetFrom(source).Length).IsEqualTo(.5).Within(1e-12);
        }
    }

    [Test]
    public async Task Should_keep_the_chart_and_sphere_through_a_similarity()
    {
        var patch = CreatePatch();
        var transform = new Transform3d(new(5, -1, 3), new(0, 2, 0), new(-2, 0, 0), new(0, 0, 2));
        var native = (await ReadNative())["ball-patch-transform"];
        var moved = patch.Transform(transform);
        await Assert.That(moved.Label).IsEqualTo(new BallPatchLabel(new(1, 1, 9), 4));
        await Assert.That(moved.Label.Center).IsEqualTo(new Point3d(native[0], native[1], native[2]));
        await Assert.That(moved.Label.Radius).IsEqualTo(native[3]);
        await AssertJet(moved, native, 5);
        var independent = transform.Transform(patch.Evaluate(.31, .74));
        await Assert.That(independent.OffsetFrom(moved.Evaluate(.31, .74)).Length).IsLessThan(1e-12);
        await Assert.That(native[4]).IsEqualTo(1);
        await Assert.That(() => patch.Transform(new(default, new(2, 0, 0), new(0, 1, 0), new(0, 0, 2))))
            .Throws<ArgumentException>();

        var reflected = patch.Transform(new(default, new(-1, 0, 0), new(0, 1, 0), new(0, 0, 1)));
        await Assert.That(reflected.TryOffset(.5, out var inner)).IsTrue();
        await Assert.That(inner!.Label.Radius).IsEqualTo(1.5);
    }

    [Test]
    public async Task Should_bound_the_selected_rational_ball_patch()
    {
        var window = new Bounds2d(.5, 0, 1, 1);
        var query = new Point3d(4, 2, 3);
        var patch = CreatePatch();
        var row = (await ReadNative())["ball-patch-clipped"];
        var exact = Math.Sqrt(13 - 6 * Math.Sqrt(2));
        var clipped = patch.GetDistanceLowerBound(query, window, row[1]);
        var whole = patch.GetDistanceLowerBound(query, new(0, 0, 1, 1), .999999);
        await Assert.That(clipped).IsGreaterThanOrEqualTo(row[1]).And.IsLessThanOrEqualTo(exact + 1e-14);
        await Assert.That(row[0]).IsGreaterThanOrEqualTo(row[1]).And.IsLessThanOrEqualTo(exact + 1e-14);
        await Assert.That(whole).IsGreaterThanOrEqualTo(.999999).And.IsLessThanOrEqualTo(1);
    }

    [Test]
    public async Task Should_certify_an_offset_close_to_collapse_after_knot_insertion()
    {
        var patch = CreatePatch();
        var refined = patch.Spline.InsertKnotsU([.3, .7]);
        await Assert.That(BallPatchSurface3d.TryCreate(refined, patch.Label, out var refinedPatch)).IsTrue();
        await Assert.That(refinedPatch!.TryOffset(-1.999, out var offset)).IsTrue();
        var row = (await ReadNative())["ball-patch-near-collapse"];
        await Assert.That(offset!.Label.Radius).IsEqualTo(row[0]).And.IsEqualTo(.001).Within(1e-15);
        await Assert.That(row[1]).IsEqualTo(1);
        await AssertJet(offset, row, 2);
        await Assert.That(offset.Spline.Weights.SequenceEqual(refined.Weights)).IsTrue();
        await Assert.That(offset.Evaluate(.31, .17).OffsetFrom(Center).Length).IsEqualTo(.001).Within(1e-14);
    }

    [Test]
    public async Task Should_refuse_a_mismatched_definition_including_far_from_the_origin()
    {
        var spline = CreatePatch().Spline;
        var row = (await ReadNative())["ball-patch-refusals"];
        await Assert.That(!BallPatchSurface3d.TryCreate(spline, new(Center, Radius + 1e-9), out _)).IsEqualTo(row[0] == 1).And.IsTrue();
        await Assert.That(!BallPatchSurface3d.TryCreate(spline, new(new(1 + 1e-9, 2, 3), Radius), out _))
            .IsEqualTo(row[1] == 1).And.IsTrue();
        var far = new BallPatchLabel(new(100_001, -100_002, 200_003), Radius);
        var relocated = spline.Transform(Transform3d.Identity.Translate(far.Center.OffsetFrom(Center)));
        await Assert.That(BallPatchSurface3d.TryCreate(relocated, far, out _)).IsTrue();
        await Assert.That(BallPatchSurface3d.TryCreate(relocated, new(far.Center, Radius + 1e-7), out _)).IsFalse();
    }

    [Test]
    public async Task Should_recover_an_evaluable_ball_patch_from_the_face_and_its_record()
    {
        await Assert.That(BrepPrimitives.TryCreateBallCorner(Center, Radius, [new(0, 0, 1), new(1, 0, 0), new(0, 1, 0)],
            out var body)).IsTrue();
        var face = body!.GetFace(new(0));
        await Assert.That(face.TryGetBallPatch(out var patch)).IsTrue();
        var record = BrepConverter.ToRecord(body).Faces.Single();
        var definition = (BallPatchSurfaceRecord)record.SurfaceLabel!;
        var form = (SplineSurfaceRecord)record.Surface!;
        var imported = SurfaceConverter.ToBallPatch(definition, form);
        await Assert.That(imported.Label).IsEqualTo(patch!.Label);
        await Assert.That(imported.Evaluate(.25, .5)).IsEqualTo(face.Surface.Evaluate(.25, .5));
        await Assert.That(() => SurfaceConverter.ToBallPatch(new BallPatchSurfaceRecord(definition.Center, Radius + 1), form))
            .Throws<ArgumentException>();
        var flat = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        await Assert.That(flat.GetFace(new(0)).TryGetBallPatch(out _)).IsFalse();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_the_entire_boundary_spline_after_translation(bool far)
    {
        var center = far ? new Point3d(1e5, -7e4, 3e4) : Center;
        var patch = CreatePatch().Transform(Transform3d.Identity.Translate(center.OffsetFrom(Center)));
        var points = new[] { center.Along(new(1, 0, 0), Radius), center.Along(new(1, 1, 0), Radius),
            center.Along(new(0, 1, 0), Radius) };
        double[] knots = [0, 0, 0, 1, 1, 1];
        double[] weights = [1, Math.Sqrt(.5), 1];
        var correct = new BSplineCurve(2, points, knots, weights);
        var negative = new HomogeneousBSplineCurve(2,
            points.Select((point, index) => HomogeneousPoint3d.FromCartesian(point, -weights[index])).ToArray(), knots);
        var positive = new HomogeneousBSplineCurve(2,
            points.Select((point, index) => HomogeneousPoint3d.FromCartesian(point, weights[index])).ToArray(), knots);
        points[1] = points[1].Along(new(1, 0, 0), 1e-7);
        var perturbed = new BSplineCurve(2, points, knots, weights);
        var chord = new BSplineCurve(1, [points[0], points[2]], [0, 0, 1, 1]);
        var native = (await ReadNative())[far ? "ball-boundary-far" : "ball-boundary-near"];
        var actual = new[] { patch.IsCurveOnSphere(correct), patch.IsCurveOnSphere(perturbed),
            patch.IsCurveOnSphere(chord), patch.IsCurveOnSphere(negative) };
        await Assert.That(actual.SequenceEqual(native.Select(value => value == 1))).IsTrue();
        await Assert.That(actual.SequenceEqual([true, false, false, false])).IsTrue();
        await Assert.That(patch.IsCurveOnSphere(correct.InsertKnots([.2, .7]))).IsTrue();
        await Assert.That(patch.IsCurveOnSphere(positive)).IsTrue();
        await Assert.That(patch.IsCurveOnSphere(perturbed.InsertKnots([.2, .7]))).IsFalse();
    }

    [Test]
    [Arguments("valid", 0)]
    [Arguments("off-sphere-edge", 1)]
    [Arguments("bare-analytic-edge", 2)]
    [Arguments("wrong-radius", 3)]
    [Arguments("off-sphere-extension", 4)]
    public async Task Should_adopt_the_ball_label_only_when_the_form_and_spatial_edges_certify_it(string change, int index)
    {
        var patch = CreatePatch();
        var window = new Bounds2d(.2, .25, .8, .75);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(patch.Spline.Extract(window), patch.Label);
        var original = BrepConverter.ToRecord(sheet);
        var face = original.Faces[0] with
        {
            Surface = (SplineSurfaceRecord)SurfaceConverter.ToRecord(patch.Spline),
            ModeledDomain = new(window.Min.X, window.Min.Y, window.Max.X, window.Max.Y),
        };
        var edge = original.Edges[0];
        var form = (SplineCurveRecord)edge.Curve;
        if (change == "off-sphere-edge")
        {
            var middle = form.Controls[1];
            edge = edge with { Curve = form with { Controls = form.Controls.SetItem(1, middle with { X = middle.X + 1e-7 }) } };
        }
        else if (change == "bare-analytic-edge")
        {
            var start = sheet.Vertices[0].Point;
            var end = sheet.Vertices[1].Point;
            var latitudeCenter = new Point3d(Center.X, Center.Y, start.Z);
            var radius = start.OffsetFrom(latitudeCenter).Length;
            var x = start.OffsetFrom(latitudeCenter).Divide(radius);
            var y = new Vector3d(-x.Y, x.X, 0);
            var endDirection = end.OffsetFrom(latitudeCenter);
            edge = edge with
            {
                Curve = new CircleRecord(new(latitudeCenter.X, latitudeCenter.Y, latitudeCenter.Z),
                    new(x.X, x.Y, x.Z), new(y.X, y.Y, y.Z), radius),
                Start = 0,
                End = Math.Atan2(endDirection.Dot(y), endDirection.Dot(x)),
            };
        }
        else if (change == "wrong-radius")
        {
            face = face with { SurfaceLabel = new BallPatchSurfaceRecord(new(Center.X, Center.Y, Center.Z), Radius + 1e-7) };
        }
        else if (change == "off-sphere-extension")
        {
            var end = form.Controls[^1];
            var degree = form.Degree;
            edge = edge with
            {
                Curve = form with
                {
                    Controls = form.Controls.AddRange(Enumerable.Range(1, degree).Select(i => end with { Z = end.Z + i })),
                    Knots = form.Knots.RemoveAt(form.Knots.Length - 1).AddRange(Enumerable.Repeat(edge.End + 1, degree + 1)),
                    Weights = form.Weights.AddRange(Enumerable.Repeat(form.Weights[^1], degree)),
                },
            };
        }
        var record = original with { Faces = [face], Edges = original.Edges.SetItem(0, edge) };
        var native = (await ReadNative())["ball-boundary-adoption"];
        var row = index * 6;
        var shouldKeep = native[row] == 1;
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var restoredFace = restored.GetFace(new(0));
        await Assert.That(shouldKeep).IsEqualTo(change == "valid");
        await Assert.That(restoredFace.TryGetBallPatch(out _)).IsEqualTo(shouldKeep);
        await Assert.That(restoredFace.ModeledDomain).IsEqualTo(new Bounds2d(native[row + 2], native[row + 3],
            native[row + 4], native[row + 5]));
        await Assert.That(restoredFace.Loops.Length > 0).IsEqualTo(native[row + 1] == 1);
        await Assert.That(restoredFace.Surface.Evaluate(.5, .5).OffsetFrom(patch.Evaluate(.5, .5)).Length).IsLessThan(1e-12);
        var expected = shouldKeep ? record : record with { Faces = [face with { SurfaceLabel = null }] };
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(restored))).IsEqualTo(JsonSerializer.Serialize(expected));
    }

    internal static BallPatchSurface3d CreatePatch(bool inward = false)
    {
        var w = Math.Sqrt(.5);
        (double X, double Y, double Weight)[] curve = [(1, 0, 1), (1, 1, w), (0, 1, 1)];
        var controls = new List<Point3d>();
        var weights = new List<double>();
        foreach (var (uX, uY, uWeight) in curve)
        foreach (var (vX, vY, vWeight) in curve)
        {
            controls.Add(Center.Along(new(uX * vX, uY * vX, vY), Radius));
            weights.Add(uWeight * vWeight);
        }
        double[] knots = [0, 0, 0, 1, 1, 1];
        var spline = new BSplineSurface(2, 2, controls.ToArray(), knots, knots, weights.ToArray());
        if (!BallPatchSurface3d.TryCreate(inward ? spline.ReverseU() : spline, new(Center, Radius), out var patch))
            throw new InvalidOperationException("The authored octant must satisfy the sphere certificate.");
        return patch;
    }

    private static async Task AssertJet(BallPatchSurface3d patch, double[] native, int start)
    {
        var (point, du, dv) = patch.EvaluateWithDerivatives(.23, .41);
        double[] actual = [point.X, point.Y, point.Z, du.X, du.Y, du.Z, dv.X, dv.Y, dv.Z];
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(Math.Abs(actual[i] - native[start + i])).IsLessThan(1e-12);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("surface_distance_bounds", "TEDTOOLKIT_SURFACE_DISTANCE_BOUNDS_SOLIDCORE_REFERENCE");
}
