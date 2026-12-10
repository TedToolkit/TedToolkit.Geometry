using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplitFacesTests
{
    /// <summary>Verifies sequential face splits, closed circular sections, and unchanged geometry when a tool misses.</summary>
    [Test]
    [Arguments("plane")]
    [Arguments("two-planes")]
    [Arguments("cylinder")]
    [Arguments("miss")]
    [Arguments("single")]
    public async Task Should_match_the_pinned_face_partitions(string scenario)
    {
        var body = scenario == "single" ? BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 10, 10) :
            BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var input = BrepConverter.ToRecordWithRadialUses(body);
        var ids = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        (SurfaceRecord Surface, Bounds2d Domain)[] tools = scenario switch
        {
            "two-planes" => [PlaneAt(3), PlaneAt(7)],
            "cylinder" => [(SurfaceConverter.ToRecord(new CylinderSurface3d(Frame3d.Identity.Translate(new(5, 5, 0)), 3)),
                new(0, -1, Math.Tau, 11))],
            "miss" => [PlaneAt(20)],
            "single" => [PlaneAt(3)],
            _ => [PlaneAt(5)],
        };
        var expected = (await CurvatureSampleReference.Read())[$"split-faces-{scenario}"];
        var outcome = BrepOperations.SplitFaces(input, ids, tools);
        await Assert.That(outcome.HasValue).IsEqualTo(expected[0] > 0);
        if (outcome is not { } changed)
            return;
        var result = BrepConverter.ToKernel(changed.Body, validateTopology: true);
        double[] values = [1, result.Faces.Length, result.Edges.Length, result.Vertices.Length,
            .. changed.AdditionalFaces.Order().Select(count => (double)count)];
        await SurfaceControlNetEditTests.CheckValues(values, expected, 0);
        await Assert.That(result.GetSurfaceArea()).IsEqualTo(body.GetSurfaceArea()).Within(1e-7);
        if (body.IsManifoldSolid)
        {
            await Assert.That(result.IsManifoldSolid).IsTrue();
            await Assert.That(result.GetVolume()).IsEqualTo(1000d).Within(1e-7);
        }
        var report = result.CheckBrep(BrepValidationLevel.Full);
        if (!report.IsValid)
            throw new InvalidOperationException($"Invalid {scenario} face split. {string.Join(", ", report.Findings)}.");
        await Assert.That(BrepConverter.ToKernel(input).Faces.Length).IsEqualTo(ids.Length);
    }

    /// <summary>Verifies refusal of a duplicate face selection and observes cancellation before editing.</summary>
    [Test]
    public async Task Should_reject_duplicate_face_ids_and_observe_cancellation()
    {
        var input = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));
        await Assert.That(() => BrepOperations.SplitFaces(input, [new(0), new(0)], [PlaneAt(5)])).Throws<ArgumentException>();
        using var canceled = new CancellationTokenSource();
        canceled.Cancel();
        await Assert.That(() => BrepOperations.SplitFaces(input, [new(0)], [PlaneAt(5)], canceled.Token)).Throws<OperationCanceledException>();
    }

    /// <summary>Verifies that a meridian split covers the new endpoint shared by two planar cap trims.</summary>
    [Test]
    public async Task Should_cover_the_new_planar_cap_endpoint_when_splitting_a_toroidal_round()
    {
        // Constructs the rounded hemisphere from fillet_removal_check.rs::removes_a_split_toroidal_round_from_a_hemisphere.
        // The rounded shape is derived from the source dimensions.
        var major = Math.Sqrt(15);
        var latitude = Math.Asin(.25);
        if (!Frame3d.TryCreate(default, new(1, 0, 0), new(0, 0, 1), out var meridian))
            throw new InvalidOperationException("The radial plane frame is unavailable.");
        var torusCircle = new Circle3d(meridian.Translate(new(major, 0, 1)), 1);
        var sphereCircle = new Circle3d(meridian, 5);
        BSplineCurve[] profile = [
            new LineSegment3d(default, new(major, 0, 0)).ToBSplineCurve(),
            new CircularArc3d(torusCircle, -Math.PI / 2, latitude).ToBSplineCurve(),
            new CircularArc3d(sphereCircle, latitude, Math.PI / 2).ToBSplineCurve(),
            new LineSegment3d(new(0, 0, 5), default).ToBSplineCurve()
        ];
        var whole = BrepPrimitives.CreateRotationalSweep(profile, default, new(0, 0, 1), 360);
        var torus = new TorusSurface3d(Frame3d.Identity.Translate(new(0, 0, 1)), major, 1);
        var selected = Enumerable.Range(0, whole.Faces.Length).Select(index => new BrepFaceId(index))
            .Where(id => whole.GetFace(id) is { Plane: null } face && face.NurbsForm.LiesOnAnalyticSupport(torus)).Single();
        var cutter = new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, 1));

        var outcome = whole.SplitFaces([selected], [(cutter, new Bounds2d(-6, -1, 6, 6))]);

        if (outcome is not { } split)
            throw new InvalidOperationException("The meridian did not split the toroidal face.");
        var body = split.Body;
        await Assert.That(split.AdditionalFaces.AsSpan().SequenceEqual([1])).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((4, 7, 5));
        await Assert.That(body.Tolerance).IsEqualTo(whole.Tolerance);
        await Assert.That(body.Vertices[..whole.Vertices.Length].SequenceEqual(whole.Vertices)).IsTrue();
        for (var i = 0; i < whole.Vertices.Length; i++)
        {
            var id = new BrepVertexId(i);
            await Assert.That(body.GetVertex(id).Tolerance).IsEqualTo(whole.GetVertex(id).Tolerance);
        }
        var endpointZone = body.GetVertex(new(whole.Vertices.Length)).Tolerance;
        await Assert.That(endpointZone).IsGreaterThan(1e-15);
        await Assert.That(endpointZone).IsLessThanOrEqualTo(1e-12);
        var report = body.CheckBrep(BrepValidationLevel.Full);
        if (!report.IsValid)
            throw new InvalidOperationException($"Invalid meridian split. {string.Join(", ", report.Findings)}.");
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true)
            .GetVertex(new(whole.Vertices.Length)).Tolerance).IsEqualTo(endpointZone);
        await Assert.That(body.GetSurfaceArea(1e-9)).IsEqualTo(Math.PI * (55 + 2 * major * (Math.PI / 2 + latitude))).Within(1e-7);
        var expectedVolume = Math.PI * (LowerIntegral(1.25, major) - LowerIntegral(0, major) +
            SphereIntegral(5) - SphereIntegral(1.25));
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(expectedVolume).Within(1e-7);

        static double LowerIntegral(double z, double major)
        {
            var t = z - 1;
            return 16 * z - t * t * t / 3 + major * (t * Math.Sqrt(1 - t * t) + Math.Asin(t));
        }

        static double SphereIntegral(double z) => 25 * z - z * z * z / 3;
    }

    private static (SurfaceRecord Surface, Bounds2d Domain) PlaneAt(double x) =>
        (SurfaceConverter.ToRecord(new PlanarSurface3d(new(x, 0, 0), new(0, 1, 0), new(0, 0, 1))), new(-1, -1, 11, 11));
}
