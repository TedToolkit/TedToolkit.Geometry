using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class SphericalSheetThickeningTests
{
    /// <summary>Reports the source radius and signed distance at collapse for either chart orientation.</summary>
    [Test]
    [Arguments(false, -5d)]
    [Arguments(true, 5d)]
    public async Task Should_report_spherical_collapse_without_changing_the_source(bool transpose, double distance)
    {
        var sheet = CreateHemisphere(transpose);
        sheet.ValidateTopology(requireMatchingTrimParameters: true);
        var before = JsonSerializer.Serialize(sheet);

        var failure = await Assert.That(() => BrepOperations.ThickenSheet(sheet, distance))
            .Throws<BrepOffsetRadiusCollapseException>();

        await Assert.That(failure!.Face).IsEqualTo(new BrepFaceId(0));
        await Assert.That(failure.Distance).IsEqualTo(distance);
        await Assert.That(failure.Radius).IsEqualTo(5).Within(1e-10);
        await Assert.That(JsonSerializer.Serialize(sheet)).IsEqualTo(before);
    }

    /// <summary>Checks the inward radius-four cap and the closed planar rim of the native hemisphere control.</summary>
    [Test]
    public async Task Should_thicken_the_hemisphere_to_a_closed_half_shell()
    {
        var sheet = CreateHemisphere();

        var record = BrepOperations.ThickenSheet(sheet, -1);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(122d * Math.PI / 3).Within(1e-6);
        await Assert.That(body.Faces.Length).IsEqualTo(3);
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var face = body.Faces[i];
            var midpoint = face.Surface.ActiveSurfaceBounds.Midpoint;
            var sample = face.Surface.Evaluate(midpoint.X, midpoint.Y);
            if (i < 2)
            {
                await Assert.That(sample.OffsetFrom(default).Length).IsEqualTo(5d - i).Within(1e-9);
                await Assert.That(sample.Z).IsGreaterThan(0);
            }
            else
            {
                await Assert.That(face.Plane).IsNotNull();
                await Assert.That(sample.Z).IsEqualTo(0).Within(1e-9);
            }
            await Assert.That(body.CheckFaceLoops(new(i), checkIntersections: true)).IsEmpty();
            foreach (var loop in face.Loops.ToArray())
            foreach (var trim in body.GetLoop(loop).Edges.ToArray())
            {
                var edge = body.GetEdge(trim.Edge);
                foreach (var fraction in new[] { 0d, .37, .72, 1d })
                {
                    var parameter = edge.Interval.Evaluate(fraction);
                    var uv = trim.ParameterCurve.Evaluate(parameter);
                    var lifted = face.Surface.Evaluate(uv.X, uv.Y);
                    await Assert.That(lifted.OffsetFrom(edge.Curve.Evaluate(parameter)).Length).IsLessThan(1e-7);
                }
            }
        }
    }

    /// <summary>Preserves the argument error when the tolerance is invalid, before computing a spherical offset.</summary>
    [Test]
    public async Task Should_validate_tolerance_before_reporting_spherical_collapse()
    {
        var sheet = CreateHemisphere();

        var failure = await Assert.That(() => BrepOperations.ThickenSheet(sheet, -5, tolerance: 0))
            .Throws<ArgumentOutOfRangeException>();

        await Assert.That(failure!.ParamName).IsEqualTo("tolerance");
    }

    /// <summary>Preserves the existing radius error for symmetric thickening and for a sheet with no open rim.</summary>
    [Test]
    [Arguments(false, true, -10d)]
    [Arguments(true, false, -5d)]
    public async Task Should_keep_the_existing_radius_error_outside_one_sided_open_sheet_thickening(bool closed, bool symmetric,
        double distance)
    {
        var sheet = closed
            ? BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSurfaceSheet(
                SurfaceOfRevolution3d.CreateSphere(Frame3d.Identity, 5).ToBSplineSurface()))
            : CreateHemisphere();

        var failure = await Assert.That(() => BrepOperations.ThickenSheet(sheet, distance, symmetric))
            .Throws<InvalidOperationException>();

        await Assert.That(failure).IsTypeOf<InvalidOperationException>();
        await Assert.That(failure!.Message).IsEqualTo("The offset would collapse or invert the face radius.");
    }

    private static BrepRecord CreateHemisphere(bool transpose = false)
    {
        // Adapt solidcore-ops/src/offset/tests.rs::half_sphere_sheet for the #13704 regression.
        if (!Frame3d.TryCreateFromStep(default, new(0, -1, 0), new(1, 0, 0), out var meridian))
            throw new InvalidOperationException("The native meridian frame is invalid.");
        var profile = new CircularArc3d(new(meridian, 5), 0, Math.PI / 2).ToBSplineCurve();
        var sheet = BrepPrimitives.CreateRotationalSweep([profile], default, new(0, 0, 1), 360);
        if (transpose)
            sheet = BrepPrimitives.CreateSurfaceSheet(sheet.Faces[0].Surface.SwapUV());
        return BrepConverter.ToRecordWithRadialUses(sheet);
    }
}
