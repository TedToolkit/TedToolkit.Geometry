using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepPlanarWeldBeadTests
{
    [Test]
    [Arguments("unequal-legs-floor-first")]
    [Arguments("unequal-legs-wall-first")]
    [Arguments("concave-fitted-legs")]
    [Arguments("leg-past-floor")]
    [Arguments("leg-past-wall")]
    [Arguments("toe-fails-before-sagitta")]
    [Arguments("legal-legs-sagitta-refused")]
    public async Task Should_match_the_native_trimmed_toes_and_leave_the_source_body_untouched(string key)
    {
        var input = (await SolidCoreReference.ReadRecord("weld_bead_planar_attachments", "TEDTOOLKIT_WELD_BEAD_PLANAR_ATTACHMENTS_REFERENCE", key)).Record;
        var source = LSupport();
        var edge = FindJoint(source);
        var first = FindSupport(source, edge, input.GetProperty("floorFirst").GetBoolean());
        var legs = input.GetProperty("legs");
        var size = ChamferSize.FromSetbacks(legs[0].GetDouble(), legs[1].GetDouble());
        var sagitta = input.GetProperty("sagitta").GetDouble();
        var before = JsonSerializer.Serialize(BrepConverter.ToRecord(source));
        var accepted = source.TryCreatePlanarWeldBeads(edge, size, sagitta, [], out var beads, out var failure, first);
        var expected = input.GetProperty("result");
        var unchanged = before == JsonSerializer.Serialize(BrepConverter.ToRecord(source));
        await Assert.That(unchanged).IsEqualTo(input.GetProperty("sourceUnchanged").GetBoolean()).Because(key);
        await Assert.That(accepted).IsEqualTo(!expected.TryGetProperty("refusal", out var reason)).Because($"{key}: {failure}");
        if (accepted)
        {
            await Assert.That(beads.Length).IsEqualTo(1);
            await Assert.That(beads[0].IsManifoldSolid).IsEqualTo(expected.GetProperty("closed").GetBoolean());
            await Compare(beads[0].GetVolume(1e-8), expected.GetProperty("volume"), 1e-7);
            await Compare(beads[0].GetSurfaceArea(1e-8), expected.GetProperty("area"), 1e-7);
        }
        else
        {
            await Assert.That(beads.IsEmpty).IsTrue();
            if (reason.GetString() == "LegPastFace")
            {
                await Assert.That(failure.Reason).IsEqualTo(BrepPlanarWeldRefusal.LegPastFace);
                await Assert.That(failure.Face).IsEqualTo(first);
                await Compare(failure.SuggestedLeg.GetValueOrDefault(), expected.GetProperty("fit"), 2e-6);
                var fits = ChamferSize.FromSetbacks(failure.SuggestedLeg.GetValueOrDefault(), legs[1].GetDouble());
                await Assert.That(source.TryCreatePlanarWeldBeads(edge, fits, 0, [], out _, out _, first)).IsTrue();
            }
            else
            {
                await Assert.That(failure.Reason).IsEqualTo(BrepPlanarWeldRefusal.Construction);
                await Assert.That(failure.Construction.Reason).IsEqualTo(StraightWeldBeadRefusal.Section);
                await Compare(failure.Construction.SectionFailure.SuggestedMagnitude.GetValueOrDefault(), expected.GetProperty("fit"), 1e-12);
            }
        }
    }

    private static async Task Compare(double actual, JsonElement expected, double relative)
    {
        var value = expected.GetDouble();
        await Assert.That(actual).IsEqualTo(value).Within(relative * (1 + Math.Abs(value)));
    }

    internal static Brep LSupport()
    {
        Point3d[] section = [new(0, 0, 0), new(0, 20, 0), new(0, 20, 10), new(0, 3, 10), new(0, 3, 20), new(0, 0, 20)];
        var contour = section.Select((p, i) => new LineSegment3d(p, section[(i + 1) % section.Length]).ToBSplineCurve()).ToArray();
        return BrepPrimitives.CreateLinearSweep(contour, new(1, 0, 0), 40);
    }

    internal static BrepEdgeId FindJoint(Brep body)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            var start = edge.Curve.EvaluateJet(edge.Interval.Min, SplineKnotSide.Right).Position;
            var end = edge.Curve.EvaluateJet(edge.Interval.Max, SplineKnotSide.Left).Position;
            if (Math.Abs(start.Y - 3) < 1e-8 && Math.Abs(end.Y - 3) < 1e-8 && Math.Abs(start.Z - 10) < 1e-8 &&
                Math.Abs(end.Z - 10) < 1e-8 && Math.Abs(end.X - start.X) > 1e-8)
                return new(i);
        }
        throw new InvalidOperationException("The L-shaped support has no inside edge.");
    }

    private static BrepFaceId FindSupport(Brep body, BrepEdgeId edge, bool floor)
    {
        foreach (var use in body.GetRadialEdgeUses(edge))
        {
            var face = body.GetFace(use.Face);
            var midpoint = face.Surface.ActiveSurfaceBounds.Midpoint;
            var sample = face.Surface.Evaluate(midpoint.X, midpoint.Y);
            if (floor ? Math.Abs(sample.Z - 10) < 1e-8 : Math.Abs(sample.Y - 3) < 1e-8)
                return use.Face;
        }
        throw new InvalidOperationException("The welded joint's selected support cannot be identified.");
    }
}
