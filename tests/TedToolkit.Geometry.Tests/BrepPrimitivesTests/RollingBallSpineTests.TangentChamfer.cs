using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    [Test]
    [Arguments("front", false)]
    [Arguments("front", true)]
    [Arguments("concave", false)]
    [Arguments("concave", true)]
    public async Task Should_insert_the_native_tangent_end_chamfers(string key, bool rotated)
    {
        var (body, frame) = await ReadTangentEndBody(rotated);
        var circular = key == "concave";
        var selected = FindTangentEndEdge(body, frame, circular ? new(40, 16, 10) : new(0, 0, 10), new(40, 0, 10));
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(body, selected, 2, out var chamfered, out var faceId)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(body, selected, 11, out var consumed, out _)).IsFalse();
        await Assert.That(consumed).IsNull();
        var record = BrepConverter.ToRecordWithRadialUses(chamfered!);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        var face = restored.GetFace(faceId);
        if (circular)
            await Assert.That(face.SurfaceLabel).IsTypeOf<ConeFaceLabel>();
        else
            await Assert.That(AffineSurfaceChart.TryCreate(face.Surface, out _)).IsTrue();

        var native = await SolidCoreReference.ReadObservations("tangent_end_chamfer", "TEDTOOLKIT_TANGENT_END_CHAMFER_SOLIDCORE_REFERENCE");
        var expected = native[$"{key}-measures"];
        var measure = BrepOperations.Measure(record, 1e-9);
        var areaChange = measure.SurfaceArea - body.GetSurfaceArea(1e-9);
        var volumeChange = measure.Volume - body.GetVolume(1e-9);
        await Assert.That(restored.Faces.Length - body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(areaChange).IsEqualTo(expected[1]).Within(5e-6);
        await Assert.That(volumeChange).IsEqualTo(expected[2]).Within(3e-6);
        var integral = MeasureTangentChamfer(circular);
        await Assert.That(areaChange).IsEqualTo(integral.Area).Within(3e-8);
        await Assert.That(volumeChange).IsEqualTo(integral.Volume).Within(3e-8);

        var uses = restored.GetLoop(face.Loops[0]).Edges.ToArray();
        await Assert.That(uses.Length).IsEqualTo(4);
        foreach (var use in uses)
            await CheckTangentRoundLifts(restored, use.Edge);
        var ribKeys = circular ? new[] { "concave-front-rib", "concave-back-rib" } : ["front-rib"];
        foreach (var ribKey in ribKeys)
        {
            var row = native[ribKey];
            var first = frame.ToWorld(new Point3d(row[0], row[1], row[2]));
            var last = frame.ToWorld(new Point3d(row[^3], row[^2], row[^1]));
            var rib = (BSplineCurve)uses.Select(use => restored.GetEdge(use.Edge).Curve).Single(curve =>
                Matches(curve.Evaluate(curve.DomainStart), curve.Evaluate(curve.DomainEnd)) ||
                Matches(curve.Evaluate(curve.DomainEnd), curve.Evaluate(curve.DomainStart)));
            var tangentAt = rib.ControlPoints[0].OffsetFrom(first).Length < 1e-7 ? rib.DomainStart : rib.DomainEnd;
            var tangent = frame.ToLocal(rib.EvaluateWithDerivative(tangentAt).Derivative);
            await Assert.That(Math.Abs(tangent.X)).IsGreaterThan(1e-8);
            await Assert.That(double.Hypot(tangent.Y, tangent.Z) / Math.Abs(tangent.X)).IsLessThan(3e-3);
            for (var i = 0; i < row.Length; i += 3)
            {
                var point = frame.ToWorld(new Point3d(row[i], row[i + 1], row[i + 2]));
                var drop = rib.SolvePoint(point, new(SingleResult: true)).Single();
                // The native fitted ribs deviate from the exact sections by up to 7.8e-6 and 2.7e-6 respectively.
                await Assert.That(drop.Distance).IsLessThan(circular ? 3.2e-6 : 8e-6);
                var local = frame.ToLocal(drop.Point);
                var sectionError = circular ? double.Hypot(local.X - 40, local.Y - 8) + local.Z - 20 :
                    local.Z - local.Y - 8;
                var capError = circular ? local.Y - frame.ToLocal(first).Y : double.Hypot(local.X - 40, local.Y - 8) - 8;
                await Assert.That(Math.Abs(sectionError)).IsLessThan(1e-8);
                await Assert.That(Math.Abs(capError)).IsLessThan(1e-8);
            }

            bool Matches(Point3d a, Point3d b) => a.OffsetFrom(first).Length < 1e-7 && b.OffsetFrom(last).Length < 1e-7;
        }
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
    }

    [Test]
    public async Task Should_measure_equal_setbacks_in_an_acute_planar_corner()
    {
        const double angle = Math.PI / 3;
        const double size = 2;
        var (body, selected) = CreateRoundPrism(angle, new(0, 0, 1), 8);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(body, selected, size, out var chamfered, out var face)).IsTrue();
        await Assert.That(chamfered!.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-9) - chamfered!.GetVolume(1e-9))
            .IsEqualTo(4 * .5 * size * size * Math.Sin(angle)).Within(1e-8);
        await Assert.That(chamfered.GetFaceArea(face, 1e-9)).IsEqualTo(4 * 2 * size * Math.Sin(angle / 2)).Within(1e-8);
    }

    private static (double Area, double Volume) MeasureTangentChamfer(bool concave)
    {
        const int slices = 2048;
        const double radius = 8;
        const double setback = 2;
        var area = 0d;
        var volume = 0d;
        // A squared integration coordinate resolves the square-root turn at the seam.
        for (var i = 0; i <= slices; i++)
        {
            var fraction = i / (double)slices;
            var setbackAt = setback * fraction * fraction;
            var rule = (i == 0 || i == slices ? 1 : i % 2 == 0 ? 2 : 4) / (3d * slices);
            var weight = rule * (2 * setback * fraction);
            if (concave)
            {
                var outer = radius + setbackAt;
                var chord = Math.Sqrt(setbackAt * (outer + radius));
                var sweep = Math.PI - 2 * Math.Atan2(chord, radius);
                area += weight * (Math.Sqrt(2) * outer * sweep + 2 * chord);
                volume += weight * AreaBetweenArcs(outer, chord);
            }
            else
            {
                var reach = 40 - Math.Sqrt(setbackAt * (2 * radius - setbackAt));
                var capSpeed = 2 * radius * Math.Sqrt(setback / (2 * radius - setbackAt));
                area += weight * (Math.Sqrt(2) - 1) * reach + rule * (setback - setbackAt) * capSpeed;
                volume -= weight * reach * (setback - setbackAt);
            }
        }
        var top = radius + setback;
        var removedArea = concave
            ? Math.PI * radius * setback + AreaBetweenArcs(top, Math.Sqrt(setback * (top + radius)))
            : 40 * setback + .5 * setback * setback;
        return (area - removedArea, volume);

        static double AreaBetweenArcs(double outer, double chord) =>
            radius * chord + outer * outer * Math.Atan2(radius, chord) - Math.PI * radius * radius / 2;
    }
}
