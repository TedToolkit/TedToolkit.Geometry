using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class SplineChamferTests
{
    private const double Bound = 2e-6;
    private static readonly BrepFaceId Face = new(0);

    [Test]
    [Arguments("polynomial")]
    [Arguments("curved-leader")]
    public async Task Should_certify_and_import_a_curved_chamfer_like_solidcore(string fixture)
    {
        var definition = CreateChamfer(fixture);
        await Assert.That(Math.Abs(definition.First.SignedOffset)).IsNotEqualTo(Math.Abs(definition.Second.SignedOffset));
        await Assert.That(definition.TryCreateStraightSplineForm(Bound, out _)).IsFalse();
        var blend = BuildForm(definition, new(.12, .91));
        await Assert.That(blend.NurbsForm.DegreeU).IsEqualTo(3);
        await Assert.That(blend.NurbsForm.DegreeV).IsEqualTo(1);
        await Assert.That(blend.Domain).IsEqualTo(new Bounds2d(.12, 0, .91, 1));

        var record = WriteFace(blend);
        var restored = ReadFace(record);
        var row = (await ReadNative())[fixture];
        await CompareDefinition(restored, row, 0);
        foreach (var u in new[] { .19, .47, .57, .74 })
        {
            var start = restored.Evaluate(u, 0);
            var end = restored.Evaluate(u, 1);
            var actual = restored.EvaluateWithDerivatives(u, .37);
            var chord = end.OffsetFrom(start);
            await Assert.That(actual.Point.OffsetFrom(start.Along(chord, .37)).Length).IsLessThan(1e-12);
            await Assert.That(actual.DerivativeV.Subtract(chord).Length).IsLessThan(1e-12);
        }

        var changed = record.Faces[0];
        var authored = changed.ProceduralBlend!;
        var wrongMap = authored.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var forged = changed with { ProceduralBlend = authored with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, forged) }))
            .Throws<ArgumentException>();
    }

    [Test]
    [Arguments("across", SurfaceBoundarySides.MaximumV, .045)]
    [Arguments("along", SurfaceBoundarySides.MaximumU, .055)]
    public async Task Should_extend_and_read_back_the_curved_chamfer_like_solidcore(string fixture,
        SurfaceBoundarySides side, double distance)
    {
        var along = side == SurfaceBoundarySides.MaximumU;
        var definition = CreateChamfer("polynomial");
        var source = BuildForm(definition, along ? new(.48, .6) : new(.2, .8));
        var result = source.ExtendBoundaryByCertifiedDistance(source.Domain, distance, side, CertifiedSurfaceContinuation.Ruled);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(result.MaximumSourceError).IsEqualTo(0);
        await Assert.That(result.Length!.Value.Lower).IsEqualTo(distance).Within(1e-8);
        await Assert.That(result.Length.Value.Upper).IsEqualTo(distance).Within(1e-8);
        var continued = (ProceduralBlendSurface3d)result.Surface!;
        await Assert.That(ReferenceEquals(continued.Definition, definition)).IsTrue();
        await Assert.That(continued.HasSectionContinuation).IsEqualTo(!along);
        var native = (await ReadNative())[fixture];
        var newEdge = along ? continued.Domain.U.Max : continued.Domain.V.Max;
        await Assert.That(newEdge).IsEqualTo(native[0]).Within(8e-6);
        await CompareDefinition(ReadFace(WriteFace(continued)), native, 1);
        for (var u = 0; u < source.NurbsForm.ControlPointCountU; u++)
        for (var v = 0; v < source.NurbsForm.ControlPointCountV; v++)
        {
            var original = u * source.NurbsForm.ControlPointCountV + v;
            var grown = u * continued.NurbsForm.ControlPointCountV + v;
            await Assert.That(continued.NurbsForm.ControlPoints[grown]).IsEqualTo(source.NurbsForm.ControlPoints[original]);
        }
    }

    private static ChamferSurface3d CreateChamfer(string fixture)
    {
        var supports = CertifiedBlendFaceTests.CreateSplineSupportRound(fixture);
        var definition = ExactRoundBuilder.CreateChamferSurface(supports.First.Surface, supports.Second.Surface,
            supports.Leader, supports.FirstSeed, supports.SecondSeed, new SetbackChamfer(.31, .20, Math.PI / 2));
        var knots = new double[11];
        var first = new Point2d[9];
        var second = new Point2d[9];
        for (var i = 0; i < first.Length; i++)
        {
            var station = i / 8d;
            if (!ExactRoundBuilder.TryFindCertificateContacts(definition, station, SplineKnotSide.Right, out first[i], out second[i]))
                throw new InvalidOperationException("The chamfer fixture's seed station did not solve.");
            knots[i + 1] = station;
        }
        knots[^1] = 1;
        return ExactRoundBuilder.CreateChamferSurface(definition.First.Surface, definition.Second.Surface, definition.Leader,
            new BSplineCurve2d(1, first, knots), new BSplineCurve2d(1, second, knots), definition.Sizes);
    }

    private static ProceduralBlendSurface3d BuildForm(ChamferSurface3d definition, ParameterInterval stations) =>
        definition.TryCreateSplineForm(stations, Bound, out var spline) ? spline :
            throw new InvalidOperationException("The spline-supported chamfer fixture did not certify.");

    private static BrepRecord WriteFace(ProceduralBlendSurface3d surface) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateRectangularSplineSheet(surface.NurbsForm, null).WithProceduralBlend(Face, surface));

    private static ProceduralBlendSurface3d ReadFace(BrepRecord record) =>
        BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!, validateTopology: true)
            .GetFace(Face).ProceduralBlend!;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("spline_chamfer", "TEDTOOLKIT_SPLINE_CHAMFER_REFERENCE");

    private static async Task CompareDefinition(ProceduralBlendSurface3d surface, double[] row, int offset)
    {
        for (var i = offset; i < row.Length; i += 11)
        {
            var u = row[i];
            var v = row[i + 1];
            var (point, du, dv) = surface.EvaluateWithDerivatives(u, v);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(2e-8);
            await Assert.That(du.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(2e-7);
            await Assert.That(dv.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(2e-7);
            await Assert.That(point.OffsetFrom(surface.NurbsForm.Evaluate(u, v)).Length).IsLessThan(surface.FormDeviationBound);
        }
    }
}
