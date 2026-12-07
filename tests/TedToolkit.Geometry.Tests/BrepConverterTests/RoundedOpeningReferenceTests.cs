using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class RoundedOpeningReferenceTests
{
    private const string Fixture = "rounded_opening_shells";
    private const string Override = "TEDTOOLKIT_ROUNDED_OPENING_SHELLS_REFERENCE";

    /// <summary>Preserves the native round and accepts the representational difference between its contact offsets.</summary>
    [Test]
    [Arguments("round-crossing")]
    [Arguments("round-clear")]
    public async Task Should_import_a_native_exact_round_with_independently_rounded_contact_offsets(string scenario)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, scenario + "-input");
        var record = BrepConverter.FromSolidCoreRecord(raw);
        var definition = record.Faces.Select(face => face.SurfaceLabel).OfType<ExactRoundSurfaceRecord>().Single();
        var offsets = raw.GetProperty("faces")[0].GetProperty("surface").GetProperty("definition")
            .GetProperty("exact_round").GetProperty("inputs").GetProperty("offsets");
        var first = offsets[0].GetDouble();
        var second = offsets[1].GetDouble();
        await Assert.That(Math.Abs(first)).IsNotEqualTo(Math.Abs(second));
        await Assert.That(definition.Class).IsEqualTo(ExactRoundClassRecord.Circle);
        await Assert.That(definition.First.CenterOffset).IsEqualTo(Math.CopySign(definition.Radius, first));
        await Assert.That(definition.Second.CenterOffset).IsEqualTo(Math.CopySign(definition.Radius, second));

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var measured = BrepOperations.Measure(record, 1e-7);
        var native = observations["input-" + scenario];
        await Assert.That(measured.Volume).IsEqualTo(native[0]).Within(1e-7);
        await Assert.That(measured.SurfaceArea).IsEqualTo(native[1]).Within(1e-7);
    }

    /// <summary>Refuses an unequal round definition even when its offset discrepancy fits the model tolerance.</summary>
    [Test]
    public async Task Should_refuse_a_contact_offset_difference_beyond_roundoff()
    {
        var (raw, _) = await SolidCoreReference.ReadRecord(Fixture, Override, "round-crossing-input");
        var altered = JsonNode.Parse(raw.GetRawText())!;
        altered["faces"]![0]!["surface"]!["definition"]!["exact_round"]!["inputs"]!["offsets"]![0] = 1.2 + 1e-9;
        var record = JsonSerializer.SerializeToElement(altered);
        await Assert.That(() => BrepConverter.FromSolidCoreRecord(record)).Throws<InvalidDataException>();
    }

    /// <summary>Matches the real shell section on the displaced round and base wall, including the clipping latitude.</summary>
    [Test]
    [Arguments("round-crossing", 2.5)]
    [Arguments("round-clear", 1.5)]
    public async Task Should_match_the_curved_wall_section_of_the_native_inset(string scenario, double offset)
    {
        var (_, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, scenario + "-input");
        var torus = new TorusSurface3d(Frame3d.Identity.Translate(new(offset, 0, 1.2)), 2.4, 1.7, Math.PI);
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 4.5);
        const double tolerance = 1e-7;
        var hit = SurfaceIntersections.IntersectTorusCylinder(torus, new(0, 0, Math.Tau, Math.PI / 2), cylinder,
            new(0, -.5, Math.Tau, 1.2), tolerance);
        var native = observations["section-" + scenario];
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length * 6).IsEqualTo(native.Length);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var remaining = curves.ToList();
        for (var i = 0; i < native.Length; i += 6)
        {
            Point3d a = new(native[i], native[i + 1], native[i + 2]);
            Point3d b = new(native[i + 3], native[i + 4], native[i + 5]);
            var match = remaining.Single(section => Matches(section.Curve, a, b));
            remaining.Remove(match);
            await Assert.That(match.IsTangent).IsFalse();
            await Assert.That(match.LiftDeviationBound).IsLessThanOrEqualTo(tolerance);
            for (var sample = 0; sample <= 12; sample++)
            {
                var t = match.Curve.DomainStart + (match.Curve.DomainEnd - match.Curve.DomainStart) * sample / 12;
                var point = match.Curve.Evaluate(t);
                var rho = double.Hypot(point.X - offset, point.Y);
                await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(4.5).Within(tolerance);
                await Assert.That(double.Hypot(rho - 2.4, point.Z - 1.2)).IsEqualTo(1.7).Within(tolerance);
                await Assert.That(point.Z).IsGreaterThanOrEqualTo(-.5 - tolerance);
            }
        }

        static bool Matches(BSplineCurve curve, Point3d a, Point3d b)
        {
            var start = curve.Evaluate(curve.DomainStart);
            var end = curve.Evaluate(curve.DomainEnd);
            return (Near(start, a) && Near(end, b)) || (Near(start, b) && Near(end, a));
        }

        static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= tolerance;
    }
}
