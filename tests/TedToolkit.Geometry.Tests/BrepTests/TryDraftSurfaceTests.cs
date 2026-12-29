using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class TryDraftSurfaceTests
{
    private const string Fixture = "draft_surface";
    private const string Reference = "TEDTOOLKIT_DRAFT_SURFACE_REFERENCE";

    /// <summary>Compares planar and radial drafts with the source chart and drafted points from SolidCore.</summary>
    [Test]
    [Arguments("side", "box")]
    [Arguments("oblique", "box")]
    [Arguments("pin", "pin")]
    [Arguments("back-pull", "pin")]
    [Arguments("cone", "cone")]
    [Arguments("hole", "hole")]
    public async Task Should_keep_the_native_surface_chart_when_drafting(string name, string sourceName)
    {
        var (body, row) = await Read(name, sourceName);
        var face = new BrepFaceId((int)row[0]);
        var draft = ReadDraft(row);
        var succeeded = body.TryDraftSurface(face, draft, out var drafted, out var refusal);
        await Assert.That(succeeded).IsTrue().Because(refusal.ToString());
        await Assert.That((int)refusal).IsEqualTo((int)row[11]);
        var result = drafted!;
        await Assert.That(result.Draft).IsEqualTo(draft);
        await Assert.That(result.OriginalForm).IsEqualTo(body.GetFace(face).NurbsForm);
        await Assert.That(result.Form.ActiveSurfaceBounds).IsEqualTo(result.OriginalForm.ActiveSurfaceBounds);
        await Assert.That(result.Form.KnotsU.ToArray()).IsEquivalentTo(result.OriginalForm.KnotsU.ToArray());
        await Assert.That(result.Form.KnotsV.ToArray()).IsEquivalentTo(result.OriginalForm.KnotsV.ToArray());
        await Assert.That(result.Form.Weights.ToArray()).IsEquivalentTo(result.OriginalForm.Weights.ToArray());
        for (var i = 12; i < row.Length; i += 8)
        {
            var u = row[i];
            var v = row[i + 1];
            var original = new Point3d(row[i + 2], row[i + 3], row[i + 4]);
            var expected = new Point3d(row[i + 5], row[i + 6], row[i + 7]);
            await Assert.That(result.OriginalForm.Evaluate(u, v).OffsetFrom(original).Length).IsLessThan(1e-9);
            var point = result.Form.Evaluate(u, v);
            await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(1e-9).Because($"UV ({u}, {v})");
            if (result.Support is PlanarSurface3d plane)
                await Assert.That(Math.Abs(point.OffsetFrom(plane.Origin).Dot(plane.Normal))).IsLessThan(1e-9);
            else if (result.Support is ConeSurface3d cone)
            {
                var local = cone.Frame.ToLocal(point);
                var radius = cone.RadiusAtOrigin + local.Z * Math.Tan(cone.HalfAngleRadians);
                await Assert.That(double.Hypot(local.X, local.Y)).IsEqualTo(radius).Within(1e-9);
            }
            else
                throw new InvalidOperationException("The sample requires a plane or a cone.");
        }
        if (name == "hole")
            await Assert.That(((ConeSurface3d)result.Support).HalfAngleRadians).IsGreaterThan(0);
        if (name == "pin")
            await Assert.That(((ConeSurface3d)result.Support).HalfAngleRadians).IsLessThan(0);
    }

    /// <summary>Preserves the pinned refusal when the surface, pull, hinge, or drafted radius is invalid.</summary>
    [Test]
    [Arguments("top-refused", "box")]
    [Arguments("pull-in-plane", "box")]
    [Arguments("parallel", "box")]
    [Arguments("beyond-hinge", "box")]
    [Arguments("axis-mismatch", "pin")]
    [Arguments("axis-in-plane", "pin")]
    [Arguments("closes", "pin")]
    [Arguments("sphere-refused", "sphere")]
    public async Task Should_report_the_native_reason_when_drafting_is_refused(string name, string sourceName)
    {
        var (body, row) = await Read(name, sourceName);
        var succeeded = body.TryDraftSurface(new((int)row[0]), ReadDraft(row), out var result, out var refusal);
        await Assert.That(succeeded).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That((int)refusal).IsEqualTo((int)row[11]);
    }

    // Pinned solidcore-offset/src/offset/draft.rs tests for a neutral plane past the apex and closure within a cylinder.
    [Test]
    [Arguments(true, 21d, 5d, DraftSurfaceRefusal.NeutralPlanePastApex)]
    [Arguments(true, 25d, 5d, DraftSurfaceRefusal.NeutralPlanePastApex)]
    [Arguments(true, 15d, 5d, DraftSurfaceRefusal.None)]
    [Arguments(false, 0d, 6d, DraftSurfaceRefusal.ConeCloses)]
    [Arguments(false, 0d, 5d, DraftSurfaceRefusal.None)]
    public async Task Should_distinguish_a_missing_cone_hinge_from_closure_within_the_wall(bool conical, double neutralHeight,
        double degrees, DraftSurfaceRefusal expected)
    {
        var body = conical ? BrepPrimitives.CreateCone(Frame3d.Identity, 10, 5, 10) :
            BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 100);
        var face = Enumerable.Range(0, body.Faces.Length).Select(index => new BrepFaceId(index))
            .Single(id => body.GetFace(id).SurfaceLabel is ConeFaceLabel or CylinderFaceLabel);
        var pull = new Vector3d(0, 0, 1);
        var draft = new SurfaceDraft(new(new(0, 0, neutralHeight), pull), pull, degrees * Math.PI / 180);

        var succeeded = body.TryDraftSurface(face, draft, out var surface, out var refusal);
        var portable = BrepOperations.TryDraftSurface(BrepConverter.ToRecordWithRadialUses(body), face,
            SurfaceConverter.ToRecord(draft), out var record, out var portableRefusal);
        await Assert.That(refusal).IsEqualTo(expected);
        await Assert.That(portableRefusal).IsEqualTo(expected);
        await Assert.That(succeeded).IsEqualTo(expected == DraftSurfaceRefusal.None);
        await Assert.That(portable).IsEqualTo(succeeded);
        if (expected != DraftSurfaceRefusal.None)
        {
            await Assert.That(surface).IsNull();
            await Assert.That(record).IsNull();
        }
    }

    /// <summary>Returns a certified replacement surface directly from a portable body and portable draft parameters.</summary>
    [Test]
    public async Task Should_draft_the_face_from_a_portable_body()
    {
        var (raw, cases) = await SolidCoreReference.ReadRecord(Fixture, Reference, "pin-record");
        var row = cases["pin"];
        var result = BrepOperations.TryDraftSurface(BrepConverter.FromSolidCoreRecord(raw), new((int)row[0]),
            SurfaceConverter.ToRecord(ReadDraft(row)), out var record, out var refusal);
        await Assert.That(result).IsTrue();
        await Assert.That(refusal).IsEqualTo(DraftSurfaceRefusal.None);
        var surface = SurfaceConverter.ToKernel(record!);
        for (var i = 12; i < row.Length; i += 8)
        {
            var expected = new Point3d(row[i + 5], row[i + 6], row[i + 7]);
            await Assert.That(surface.Evaluate(row[i], row[i + 1]).OffsetFrom(expected).Length).IsLessThan(1e-9);
        }
    }

    private static SurfaceDraft ReadDraft(double[] row) => new(new(new(row[1], row[2], row[3]), new(row[4], row[5], row[6])),
        new(row[7], row[8], row[9]), row[10]);

    private static async Task<(Brep Body, double[] Row)> Read(string name, string sourceName)
    {
        var (raw, reference) = await SolidCoreReference.ReadRecord(Fixture, Reference, sourceName + "-record");
        return (BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(raw), validateTopology: true), reference[name]);
    }
}
