using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class ContinuedBlendFaceTests
{
    private static readonly BrepFaceId Face = new(0);

    [Test]
    [Arguments("face-g2-fixed", 2, false, SurfaceBoundarySides.MaximumV, .16)]
    [Arguments("face-g3-equal-area", 3, true, SurfaceBoundarySides.MinimumV, .1)]
    [Arguments("face-g2-varying-equal-area", 2, true, SurfaceBoundarySides.MaximumV, .012)]
    [Arguments("face-spine-new-station", 1, false, SurfaceBoundarySides.MaximumU, 3)]
    public async Task Should_recertify_a_continued_face_against_its_record_and_match_solidcore(
        string name, int order, bool equalArea, SurfaceBoundarySides side, double distance)
    {
        var native = (await SolidCoreReference.ReadObservations("blend_section_extension",
            "TEDTOOLKIT_BLEND_SECTION_EXTENSION_REFERENCE"))[name];
        var spine = side == SurfaceBoundarySides.MaximumU;
        var varying = name == "face-g2-varying-equal-area";
        var source = CreateSource(order, equalArea, varying);
        var extension = source.ExtendBoundaryByCertifiedDistance(source.Domain, distance, side);
        await Assert.That(extension.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var continued = (ProceduralBlendSurface3d)extension.Surface!;
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(continued.NurbsForm, null);
        var adopted = sheet.WithProceduralBlend(Face, continued);
        await Assert.That(ReferenceEquals(adopted.GetFace(Face).NurbsForm, sheet.GetFace(Face).NurbsForm)).IsTrue();
        var record = BrepConverter.ToRecord(adopted);
        var face = record.Faces[0];
        var label = face.ProceduralBlend!;
        await Assert.That(label.HasSectionContinuation).IsEqualTo(!spine);
        var json = JsonSerializer.Serialize(record);
        var restored = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(restored))).IsEqualTo(json);
        var blend = restored.GetFace(Face).ProceduralBlend!;
        await Assert.That(blend.HasSectionContinuation).IsEqualTo(!spine);
        for (var i = 0; i < native.Length - 1; i += 11)
        {
            var u = native[i];
            var v = native[i + 1];
            var (point, du, dv) = blend.EvaluateWithDerivatives(u, v);
            await Assert.That(point.OffsetFrom(new(native[i + 2], native[i + 3], native[i + 4])).Length).IsLessThan(2e-8);
            await Assert.That(du.Subtract(new(native[i + 5], native[i + 6], native[i + 7])).Length).IsLessThan(2e-7);
            await Assert.That(dv.Subtract(new(native[i + 8], native[i + 9], native[i + 10])).Length).IsLessThan(2e-7);
            await Assert.That(blend.NurbsForm.Evaluate(u, v).OffsetFrom(point).Length).IsLessThan(blend.FormDeviationBound);
        }

        var changed = label.Map with { Offset = new(label.Map.Offset.X, label.Map.Offset.Y + .2) };
        var forged = face with { ProceduralBlend = label with { Map = changed, FormDeviationBound = 1e-9 } };
        await Assert.That(native[^1]).IsEqualTo(1);
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, forged) }))
            .Throws<ArgumentException>();
        if (!spine)
        {
            var missing = face with { ProceduralBlend = label with { HasSectionContinuation = false } };
            await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, missing) }))
                .Throws<ArgumentException>();
            var swapped = restored.GetFace(Face).SwapParameterAxes().ProceduralBlend!;
            var v = side == SurfaceBoundarySides.MinimumV ? blend.Domain.V.Min : blend.Domain.V.Max;
            await Assert.That(swapped.HasSectionContinuation).IsTrue();
            await Assert.That(swapped.Evaluate(v, .5)).IsEqualTo(blend.Evaluate(.5, v));
        }
        else
        {
            await Assert.That(restored.GetFaceArea(Face)).IsEqualTo(13 * Math.PI).Within(1e-5);
            var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02));
            await Assert.That(mesh.Triangles.Length).IsGreaterThan(2);
            await Assert.That(mesh.Vertices.Max(static p => p.X)).IsEqualTo(13).Within(1e-7);
        }
    }

    [Test]
    public async Task Should_check_the_actual_face_form_and_preserve_a_continuation_through_reflection()
    {
        var source = CreateSource(2, equalArea: false, varying: false);
        var extension = source.ExtendBoundaryByCertifiedDistance(source.Domain, .16, SurfaceBoundarySides.MaximumV);
        await Assert.That(extension.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var blend = (ProceduralBlendSurface3d)extension.Surface!;
        var net = blend.NurbsForm;
        var points = net.ControlPoints.ToArray();
        for (var u = 0; u < net.ControlPointCountU; u++)
        {
            var i = (u + 1) * net.ControlPointCountV - 1;
            points[i] = points[i] with { Z = points[i].Z + 1 };
        }
        var foreign = new BSplineSurface(net.DegreeU, net.DegreeV, points, net.KnotsU, net.KnotsV, net.Weights);
        await Assert.That(foreign.Evaluate(.35, .81)).IsEqualTo(net.Evaluate(.35, .81));
        var unfit = BrepPrimitives.CreateRectangularSplineSheet(foreign, null);
        await Assert.That(() => unfit.WithProceduralBlend(Face, blend)).Throws<ArgumentException>();

        var body = BrepPrimitives.CreateRectangularSplineSheet(net, null).WithProceduralBlend(Face, blend);
        var record = BrepConverter.ToRecord(body);
        var face = record.Faces[0];
        var label = face.ProceduralBlend!;
        await Assert.That(blend.Domain.V.Max).IsGreaterThan(1 / .99);
        var pole = label with { Definition = label.Definition with { Thumbweight = .99 }, FormDeviationBound = 100 };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, face with { ProceduralBlend = pole }) }))
            .Throws<ArgumentException>();

        var reflection = new Transform3d(new(4, -5, 1), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 2));
        var reflected = BrepConverter.ToKernel(BrepConverter.ToRecord(body.Transform(reflection)), validateTopology: true);
        var restored = reflected.GetFace(Face).ProceduralBlend!;
        await Assert.That(restored.HasSectionContinuation).IsTrue();
        var v = blend.Domain.V.Max;
        await Assert.That(restored.Evaluate(.35, v).OffsetFrom(reflection.Transform(blend.Evaluate(.35, v))).Length).IsLessThan(1e-11);
    }

    private static ProceduralBlendSurface3d CreateSource(int order, bool equalArea, bool varying)
    {
        if (order == 1)
        {
            var definition = CertifiedBlendSpineExtensionTests.CreateDefinition(order);
            return new(definition, CertifiedBlendSpineExtensionTests.CreateForm(definition), 1e-7);
        }
        var round = varying ? CertifiedBlendFaceTests.CreateHighOrderSplineSupportRound("polynomial", order, null)
            : CertifiedHighOrderSectionExtensionTests.CreatePlanarDefinition(order, equalArea ? null : .3);
        var interval = varying ? new ParameterInterval(.2, .8) : round.Domain.U;
        return round.TryCreateSplineForm(interval, varying ? 2e-5 : 1e-8, out var built)
            ? built : throw new InvalidOperationException("The prescribed source form did not certify.");
    }
}
