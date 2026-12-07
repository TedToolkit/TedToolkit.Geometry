using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PlacedShallowRevolutionTests
{
    [Test]
    [Arguments(0d, 2, false)]
    [Arguments(1e-7, 3, false)]
    [Arguments(-1e-7, 3, false)]
    [Arguments(9e-7, 3, false)]
    [Arguments(2e-6, 3, true)]
    public Task A_shallow_swept_meridian_keeps_its_axial_rise_and_matching_trims(
        double rise, int edgeCount, bool namedCone) => CheckMeridian(rise, edgeCount, namedCone, 1e-6);

    [Test]
    [Arguments(-1, false)]
    [Arguments(0, true)]
    [Arguments(1, true)]
    public Task Cone_labels_begin_at_the_inclusive_axial_height_floor(int neighbor, bool namedCone)
    {
        const double floor = 1e-6;
        var rise = neighbor switch
        {
            -1 => Math.BitDecrement(floor),
            1 => Math.BitIncrement(floor),
            _ => floor
        };
        return CheckMeridian(rise, 3, namedCone, 1e-9);
    }

    [Test]
    public Task A_translated_meridian_at_the_axial_height_floor_keeps_its_cone_label() =>
        CheckMeridian(1e-6, 3, true, 1e-9, startZ: 1e-6);

    private static async Task CheckMeridian(double rise, int edgeCount, bool namedCone, double tolerance, double startZ = 0)
    {
        // Source: analytic_revolution.rs::a_cone_lower_than_the_recogniser_floor_keeps_the_surface_of_revolution.
        var endZ = startZ + rise;
        var meridian = new SegmentRecord(new(1, 0, startZ), new(1.01, 0, endZ));
        var carrier = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 1);
        var result = BrepOperations.SweepPlaced([meridian], [new(carrier, 0, Math.Tau)],
            SweepTransport.Follow, capEnds: false, modelTolerance: tolerance);

        await Assert.That(result.Route).IsEqualTo(SweepRoute.Circular);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result.Body, validateTopology: true);
        var face = body.GetFace(new(0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, edgeCount, 2));
        await Assert.That(face.NurbsForm.IsPlanar(1e-10)).IsEqualTo(rise == 0);
        await Assert.That(result.Body.Faces[0].SurfaceLabel is ConeSurfaceRecord).IsEqualTo(namedCone);
        if (!namedCone)
            await Assert.That(result.Body.Faces[0].SurfaceLabel is null).IsTrue();

        var points = face.NurbsForm.ControlPoints.ToArray();
        await Assert.That(points.Min(point => point.Z)).IsEqualTo(Math.Min(startZ, endZ)).Within(2e-13);
        await Assert.That(points.Max(point => point.Z)).IsEqualTo(Math.Max(startZ, endZ)).Within(2e-13);
        if (rise != 0)
        {
            // In this direct revolution the rational orbit is U and the authored linear
            // meridian is V. The lifted point retains both its signed height and radius.
            var form = face.NurbsForm;
            await Assert.That(points[0].Z).IsEqualTo(startZ);
            await Assert.That(points[form.ControlPointCountV - 1].Z).IsEqualTo(endZ);
            const double meridianFraction = .37;
            var point = form.Evaluate(double.Lerp(form.DomainU.Start, form.DomainU.End, .23),
                double.Lerp(form.DomainV.Start, form.DomainV.End, meridianFraction));
            await Assert.That(point.Z).IsEqualTo(startZ + rise * meridianFraction).Within(2e-13);
            await Assert.That(Math.Sqrt(point.X * point.X + point.Y * point.Y))
                .IsEqualTo(1 + .01 * meridianFraction).Within(2e-12);
        }

        var (useCounts, maximumGap) = MeasureBoundaryLifts(body, face);
        await Assert.That(useCounts.Order().SequenceEqual(rise == 0 ? [1, 1] : [1, 1, 2])).IsTrue();
        await Assert.That(maximumGap).IsLessThan(2e-12);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    private static (int[] Uses, double MaximumGap) MeasureBoundaryLifts(Brep body, BrepFace face)
    {
        var faceUse = new BrepFaceUse(new(0), false);
        var uses = new int[body.Edges.Length];
        var maximumGap = 0d;
        foreach (var loop in face.Loops)
            for (var i = 0; i < body.GetLoop(loop).TrimCount; i++)
            {
                var trim = body.GetLoopTrim(faceUse, loop, i);
                if (trim.Edge is not { } edge)
                    continue;
                uses[edge.Index]++;
                var use = new BrepEdgeUse(edge, trim.IsReversed, trim.ParameterCurve);
                foreach (var fraction in new[] { 0d, .23, .68, 1d })
                {
                    var uv = body.EvaluateParameterTrim(trim, fraction);
                    var spatial = body.EvaluateEdgeUse(use, fraction);
                    var lifted = face.Surface.Evaluate(uv.X, uv.Y);
                    maximumGap = Math.Max(maximumGap, lifted.OffsetFrom(spatial).Length);
                }
            }
        return (uses, maximumGap);
    }
}
