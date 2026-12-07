using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class ShellTests
{
    /// <summary>Verifies the original rim and the closed cavity on either side of the slot ceiling's disappearance.</summary>
    [Test]
    [Arguments(.1d, true, 10, 18, 12)]
    [Arguments(1d, false, 9, 15, 10)]
    public async Task Should_shell_the_slotted_frustum_through_ceiling_loss(double wall, bool retainsLens, int faces, int edges, int vertices)
    {
        var source = CreateSlottedFrustum();
        var before = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(stock.GetVolume(1e-8)).IsEqualTo(SlottedFrustumVolume(0)).Within(1e-6);

        var result = BrepOperations.Shell(source, -wall);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        var report = body.CheckBrep(BrepValidationLevel.Full);

        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((faces, edges, vertices));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(SlottedFrustumVolume(0) - SlottedFrustumVolume(wall)).Within(1e-6);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);

        var cavity = body.Regions.ToArray().Single(region => !region.IsExterior && region.IsVoid);
        var innerFaces = body.GetShell(cavity.Shells[0]).Faces.ToArray();
        await Assert.That(innerFaces.Any(use => IsCeilingLens(use.Face, 10 + wall))).IsEqualTo(retainsLens);
        await Assert.That(Enumerable.Range(0, body.Faces.Length).Any(i => IsCeilingLens(new(i), 10))).IsTrue();

        await AssertRegion(new(0, 0, 5), isExterior: false, isVoid: true);
        await AssertRegion(new(0, 0, wall / 2), isExterior: false, isVoid: false);
        await AssertRegion(new(0, 6.8 - wall / 2, 2), isExterior: false, isVoid: false);
        await AssertRegion(new(0, 7.5, 2), isExterior: true, isVoid: true);

        bool IsCeilingLens(BrepFaceId face, double station) =>
            body.GetFace(face).Plane is { } plane && plane.AxisU.Z == 0 && plane.AxisV.Z == 0 &&
            Math.Abs(plane.Origin.Z - station) <= 1e-9 && body.GetOffsetLens(face).HasValue;

        async Task AssertRegion(Point3d point, bool isExterior, bool isVoid)
        {
            var hit = body.ClassifyPoint(point, includeBoundary: false);
            await Assert.That(hit.Region.HasValue).IsTrue().Because($"The probe at {point} must be inside a region.");
            var region = body.GetRegion(hit.Region.GetValueOrDefault());
            await Assert.That((region.IsExterior, region.IsVoid)).IsEqualTo((isExterior, isVoid));
        }
    }

    /// <summary>Keeps the previous unsupported result when the moved ceiling is tangent to the cone at the slot wall.</summary>
    [Test]
    public async Task Should_refuse_shelling_with_a_tangent_displaced_slot_ceiling()
    {
        var source = CreateSlottedFrustum();
        var distance = .2 / (.3 + Math.Sqrt(1.09) - 1);

        await Assert.That(() => BrepOperations.Shell(source, -distance)).Throws<NotSupportedException>();
    }

    private static BrepRecord CreateSlottedFrustum()
    {
        // Exact source dimensions from solidcore-ops/src/offset/tests.rs::slotted_frustum.
        var cone = BrepPrimitives.CreateCone(Frame3d.Identity, 10, 4, 20);
        var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-20, 6.8, -1)), 40, 20, 11);
        return BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(cone), BrepConverter.ToRecordWithRadialUses(box),
            BrepBooleanOperation.Difference);
    }

    private static double SlottedFrustumVolume(double wall)
    {
        var side = 6.8 - wall;
        var radialShift = wall * Math.Sqrt(1.09);
        var stop = Math.Min(10 + wall, (10 - radialShift - side) / .3);
        var low = Radius(wall);
        var high = Radius(20 - wall);
        const int count = 4096;
        var step = (stop - wall) / count;
        var segmentIntegral = Segment(wall) + Segment(stop);
        for (var i = 1; i < count; i++)
            segmentIntegral += (i % 2 == 0 ? 2 : 4) * Segment(wall + i * step);
        return Math.PI * (20 - 2 * wall) * (low * low + low * high + high * high) / 3 - segmentIntegral * step / 3;

        double Radius(double z) => 10 - .3 * z - radialShift;

        double Segment(double z)
        {
            var radius = Radius(z);
            return radius <= side ? 0 : radius * radius * Math.Acos(side / radius) - side * Math.Sqrt((radius - side) * (radius + side));
        }
    }
}
