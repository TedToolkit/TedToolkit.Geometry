using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.SurfaceConverterTests;

internal sealed class ConvertDraftedSurfaceTests
{
    /// <summary>Rebuilds native draft definitions and preserves the source and net through managed JSON.</summary>
    [Test]
    [Arguments("side")]
    [Arguments("oblique")]
    [Arguments("pin")]
    [Arguments("back-pull")]
    [Arguments("cone")]
    [Arguments("hole")]
    public async Task Should_preserve_the_authored_form_and_derived_surface_through_record(string name)
    {
        var (raw, rows) = await SolidCoreReference.ReadRecord("draft_surface", "TEDTOOLKIT_DRAFT_SURFACE_REFERENCE", name + "-definition");
        var record = SurfaceConverter.FromSolidCoreDraftRecord(raw);
        var json = JsonSerializer.Serialize<SurfaceRecord>(record);
        var restored = (DraftedFaceSurface)SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(restored))).IsEqualTo(json);

        var row = rows[name];
        for (var i = 12; i < row.Length; i += 8)
        {
            var source = new Point3d(row[i + 2], row[i + 3], row[i + 4]);
            var result = new Point3d(row[i + 5], row[i + 6], row[i + 7]);
            await Assert.That(restored.OriginalForm.Evaluate(row[i], row[i + 1]).OffsetFrom(source).Length).IsLessThan(1e-9);
            await Assert.That(restored.Evaluate(row[i], row[i + 1]).OffsetFrom(result).Length).IsLessThan(1e-9);
        }
    }

    /// <summary>Rejects a stored net whose angle or analytic label was changed independently of its form.</summary>
    [Test]
    public async Task Should_refuse_a_mismatched_definition_and_label()
    {
        var (raw, _) = await SolidCoreReference.ReadRecord("draft_surface", "TEDTOOLKIT_DRAFT_SURFACE_REFERENCE", "pin-definition");
        var record = SurfaceConverter.FromSolidCoreDraftRecord(raw);
        var changedAngle = record with { Draft = record.Draft with { AngleRadians = 2 * record.Draft.AngleRadians } };
        await Assert.That(() => SurfaceConverter.ToKernel(changedAngle)).Throws<ArgumentException>();

        var cone = (ConeSurfaceRecord)record.Net.Support;
        var wrongLabel = record with { Net = record.Net with { Support = cone with { RadiusAtOrigin = cone.RadiusAtOrigin + .01 } } };
        await Assert.That(() => SurfaceConverter.ToKernel(wrongLabel)).Throws<ArgumentException>();

        var wrongPull = record with { Draft = record.Draft with { PullDirection = new(0, 0, 2) } };
        await Assert.That(() => SurfaceConverter.ToKernel(wrongPull)).Throws<ArgumentException>();
    }

    /// <summary>Refuses a collapsed net on the drafted plane because it cannot keep a surface chart.</summary>
    [Test]
    public async Task Should_refuse_a_collapsed_planar_chart()
    {
        var (raw, _) = await SolidCoreReference.ReadRecord("draft_surface", "TEDTOOLKIT_DRAFT_SURFACE_REFERENCE", "side-definition");
        var record = SurfaceConverter.FromSolidCoreDraftRecord(raw);
        var form = record.Net.Form;
        var collapsed = form with { Controls = [.. Enumerable.Repeat(form.Controls[0], form.Controls.Length)] };
        var invalid = record with { Net = record.Net with { Form = collapsed } };
        await Assert.That(() => SurfaceConverter.ToKernel(invalid)).Throws<ArgumentException>();
    }
}
