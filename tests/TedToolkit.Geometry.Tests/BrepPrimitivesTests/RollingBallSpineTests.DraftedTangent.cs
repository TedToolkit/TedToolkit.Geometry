using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    /// <summary>Checks the original 5-degree draft and its rigidly placed copy.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_insert_the_native_round_at_a_drafted_tangent_seam(bool rotated)
    {
        var (body, frame) = await ReadTangentEndBody(rotated, "drafted-tangent-source.stp");
        const double draft = 5 * Math.PI / 180;
        var slope = Math.Tan(draft);
        var offset = 10 * slope;
        var selected = FindTangentEndEdge(body, frame, new(offset, offset, 10), new(40, offset, 10));
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, selected, 2, out var rounded, out var inserted)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, selected, 11, out var consumed, out _)).IsFalse();
        await Assert.That(consumed).IsNull();

        var record = BrepConverter.ToRecordWithRadialUses(rounded!);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        var native = await SolidCoreReference.ReadObservations("drafted_tangent_round", "TEDTOOLKIT_DRAFTED_TANGENT_ROUND_REFERENCE");
        var expected = native["drafted-measures"];
        const double measurementTolerance = 1e-11;
        var measures = BrepOperations.Measure(record, measurementTolerance);
        var areaChange = measures.SurfaceArea - body.GetSurfaceArea(measurementTolerance);
        var volumeChange = measures.Volume - body.GetVolume(measurementTolerance);
        await Assert.That(restored.Faces.Length - body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(areaChange).IsEqualTo(expected[1]).Within(2e-5);
        await Assert.That(volumeChange).IsEqualTo(expected[2]).Within(3e-6);
        var integral = MeasureDraftedRound(draft);
        await Assert.That(areaChange).IsEqualTo(integral.Area).Within(5e-8);
        await Assert.That(volumeChange).IsEqualTo(integral.Volume).Within(3e-8);
        var round = restored.GetFace(inserted);
        await Assert.That(round.SurfaceLabel).IsTypeOf<CylinderFaceLabel>();
        var uses = restored.GetLoop(round.Loops[0]).Edges.ToArray();
        await Assert.That(uses.Length).IsEqualTo(4);
        foreach (var use in uses)
            await CheckTangentRoundLifts(restored, use.Edge);
        var ribUse = uses.Single(use => restored.GetRadialEdgeUses(use.Edge).ToArray().Any(side =>
            side.Face != inserted && restored.GetFace(side.Face).SurfaceLabel is ConeFaceLabel));
        var rib = (BSplineCurve)restored.GetEdge(ribUse.Edge).Curve;
        var nativeRib = native["drafted-rib"];
        var centerY = 8 * slope + 2 / Math.Cos(draft);
        for (var i = 0; i < nativeRib.Length; i += 3)
        {
            var sample = frame.ToWorld(new Point3d(nativeRib[i], nativeRib[i + 1], nativeRib[i + 2]));
            var hit = rib.SolvePoint(sample, new(SingleResult: true)).Single();
            await Assert.That(hit.Distance).IsLessThan(2e-7);
            var local = frame.ToLocal(hit.Point);
            await Assert.That(Math.Abs(double.Hypot(local.Y - centerY, local.Z - 8) - 2)).IsLessThan(1e-8);
            await Assert.That(Math.Abs(double.Hypot(local.X - 40, local.Y - 8) - (8 - slope * local.Z))).IsLessThan(1e-8);
        }
        var tangentAt = frame.ToLocal(rib.ControlPoints[0]).X > frame.ToLocal(rib.ControlPoints[^1]).X ? rib.DomainStart : rib.DomainEnd;
        var (point, derivative) = rib.EvaluateWithDerivative(tangentAt);
        var tangent = frame.ToLocal(derivative);
        var tangentHeight = frame.ToLocal(point).Z;
        var expectedSlope = -Math.Sqrt((8 - slope * tangentHeight) / (2 * Math.Cos(draft))) / Math.Cos(draft);
        await Assert.That(Math.Abs(tangent.Z)).IsGreaterThan(1e-8);
        await Assert.That(tangent.X / tangent.Z).IsEqualTo(expectedSlope).Within(2e-3);
        await Assert.That(tangent.Y / tangent.Z).IsEqualTo(slope).Within(2e-3);

        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
    }

    private static (double Area, double Volume) MeasureDraftedRound(double draft)
    {
        const int intervals = 2048;
        const double radius = 2;
        var slope = Math.Tan(draft);
        var cosine = Math.Cos(draft);
        var step = (Math.PI / 2 - draft) / intervals;
        var area = 0d;
        var volume = 0d;
        var top = 0d;
        for (var i = 0; i <= intervals; i++)
        {
            var angle = i * step;
            var half = Math.Sin(angle / 2);
            var inset = 2 * radius * half * half / cosine;
            var z = 8 + radius * Math.Sin(draft + angle);
            var dz = radius * Math.Cos(draft + angle);
            var coneRadius = 8 - slope * z;
            var coneAngle = 2 * Math.Asin(Math.Sqrt(inset / (2 * coneRadius)));
            var width = 40 - slope * z;
            var reach = Math.Sin(coneAngle) * coneRadius;
            var coneSegment = .5 * coneRadius * (coneRadius * coneAngle - reach * Math.Cos(coneAngle));
            var slice = width * inset - coneSegment;
            var weight = (i == 0 || i == intervals ? 1 : i % 2 == 0 ? 2 : 4) * step / 3;
            area += weight * (radius * (width - reach) + dz * (coneRadius * coneAngle - inset - width) / cosine);
            volume += weight * slice * dz;
            top = slice;
        }
        return (area - top, -volume);
    }
}
