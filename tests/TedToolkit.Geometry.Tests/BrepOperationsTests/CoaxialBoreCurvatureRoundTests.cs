using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CoaxialBoreCurvatureRoundTests
{
    /// <summary>Matches the native R1 equal-area round and retains its certified definition through portable JSON.</summary>
    [Test]
    public async Task Should_insert_the_native_order_two_equal_area_round_at_the_bore_opening()
    {
        var stock = ReadStock();
        var saved = JsonSerializer.Serialize(stock);
        var selected = new BrepEdgeId(4);
        if (!BrepOperations.TryRoundEdgeWithCurvatureContinuity(stock, selected, 1, out var record, out var face))
            throw new InvalidOperationException("The archived curvature-continuous bore round should fit.");
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(saved);
        await Assert.That(face).IsEqualTo(new BrepFaceId(7));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var authoredFace = record.Faces[face.Index];
        if (authoredFace.ProceduralBlend is not { } published || authoredFace.Surface is not { } publishedForm)
            throw new InvalidOperationException("The ordinary operation must publish the certified definition beside the modeled form.");
        await Assert.That(published.Definition.SectionOrder).IsEqualTo(2);
        await Assert.That(published.Definition.Thumbweight).IsNull();
        await Assert.That(Math.Abs(published.Definition.First.SignedOffset)).IsEqualTo(1d).Within(1e-12);
        await Assert.That(Math.Abs(published.Definition.Second.SignedOffset)).IsEqualTo(1d).Within(1e-12);
        await Assert.That(published.FormDeviationBound).IsGreaterThan(0d);
        await Assert.That(published.FormDeviationBound).IsLessThanOrEqualTo(2.5e-9);
        await Assert.That(published.HasSectionContinuation).IsFalse();

        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))
            ?? throw new InvalidOperationException("The rounded B-rep JSON must reconstruct a record.");
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((8, 17, 11));

        var restored = result.GetFace(face);
        if (restored.ProceduralBlend is not { Definition: HighOrderRoundSurface3d definition } blend)
            throw new InvalidOperationException("Strict Record import must re-certify the high-order definition.");
        await Assert.That(definition.Order).IsEqualTo(2);
        await Assert.That(definition.Thumbweight).IsNull();
        await Assert.That(definition.First.SignedOffset).IsEqualTo(published.Definition.First.SignedOffset);
        await Assert.That(definition.Second.SignedOffset).IsEqualTo(published.Definition.Second.SignedOffset);
        await Assert.That(blend.FormDeviationBound).IsEqualTo(published.FormDeviationBound);
        await Assert.That(blend.ParameterMap).IsEqualTo(new ProceduralBlendParameterMap(
            new(published.Map.Offset.X, published.Map.Offset.Y), new(published.Map.Scale.X, published.Map.Scale.Y), published.Map.SwapAxes));

        var form = restored.NurbsForm;
        await Assert.That((form.DegreeU, form.DegreeV)).IsEqualTo((2, 7));
        await Assert.That(blend.Domain).IsEqualTo(new Bounds2d(0, 0, 1, 1));
        await Assert.That(form.KnotsU.SequenceEqual(publishedForm.KnotsU.AsSpan())).IsTrue();
        await Assert.That(form.KnotsV.SequenceEqual(publishedForm.KnotsV.AsSpan())).IsTrue();
        foreach (var (u, v) in new[] { (.075, .17), (.36, .48), (.69, .78), (.93, .91) })
        {
            var analytic = blend.Evaluate(u, v);
            await Assert.That(analytic.TryGetDistance(form.Evaluate(u, v), out var distance)).IsTrue();
            await Assert.That(distance.Value + distance.ErrorBound).IsLessThanOrEqualTo(blend.FormDeviationBound);
        }
        var meridian = form.CreateIsoCurveAtU(form.DomainU.Start);
        var cap = meridian.EvaluateJet(meridian.DomainStart, SplineKnotSide.Right);
        var wall = meridian.EvaluateJet(meridian.DomainEnd, SplineKnotSide.Left);
        var opening = (Circle3d)result.GetEdge(selected).CurveLabel!;
        var axis = opening.Frame.ZAxis;
        var wallOffset = wall.Position.OffsetFrom(opening.Center);
        var wallRadial = wallOffset.Subtract(axis.Scale(wallOffset.Dot(axis)));
        if (!wallRadial.TryGetLengthAndDirection(out _, out var wallNormal))
            throw new InvalidOperationException("The wall contact must have a radial normal.");
        await Assert.That(cap.Position.Z).IsEqualTo(10d).Within(1e-10);
        await Assert.That(wall.Position.Z).IsEqualTo(9d).Within(1e-10);
        await Assert.That(cap.FirstDerivative.Z).IsEqualTo(0d).Within(1e-9);
        await Assert.That(cap.SecondDerivative.Z).IsEqualTo(0d).Within(1e-9);
        await Assert.That(wall.FirstDerivative.Dot(wallNormal)).IsEqualTo(0d).Within(1e-9);
        await Assert.That(wall.SecondDerivative.Dot(wallNormal)).IsEqualTo(0d).Within(1e-9);
        await VerifyProceduralDerivatives(blend, opening);

        var seamId = new BrepEdgeId(16);
        var seam = result.GetEdge(seamId);
        await Assert.That(seam.Interval).IsEqualTo(new ParameterInterval(0, 1));
        await Assert.That(seam.Curve.Evaluate(seam.Interval.Min, SplineKnotSide.Right))
            .IsEqualTo(result.GetVertex(seam.StartVertex!.Value).Point);
        await Assert.That(seam.Curve.Evaluate(seam.Interval.Max, SplineKnotSide.Left))
            .IsEqualTo(result.GetVertex(seam.EndVertex!.Value).Point);
        foreach (var edge in result.GetFaceEdgeIds(face))
            await Assert.That(result.TryBoundEdgeTrimGap(edge, 1e-8, out _)).IsTrue();

        // Pinned measurements from every-hole-top-rim-r1-curvature.json.
        var measured = BrepOperations.Measure(portable, 1e-9);
        await Assert.That(measured.SurfaceArea).IsEqualTo(4944.103243973055).Within(1e-4);
        await Assert.That(measured.Volume).IsEqualTo(15207.561761177327).Within(1e-4);

        await VerifyDisplacedInteriorRefused(portable, face, form.ControlPointCountV + 3);
    }

    /// <summary>Refuses an unrelated straight edge and a radius that consumes the bore instead of retaining its wall.</summary>
    [Test]
    [Arguments(0, 1d)]
    [Arguments(4, 10d)]
    public async Task Should_refuse_selections_outside_the_retained_coaxial_bore(int edge, double radius)
    {
        var stock = ReadStock();
        await Assert.That(BrepOperations.TryRoundEdgeWithCurvatureContinuity(stock, new(edge), radius, out _, out _)).IsFalse();
    }

    private static async Task VerifyProceduralDerivatives(ProceduralBlendSurface3d blend, Circle3d opening)
    {
        const double u = .36;
        const double v = .48;
        const double tolerance = 1e-9;
        if (!blend.TryEvaluateJet(u, v, out var interior) ||
            !blend.TryEvaluateJet(u, 0, out var cap) ||
            !blend.TryEvaluateJet(u, 1, out var wall))
            throw new InvalidOperationException("The retained procedural round must provide analytic jets at its section and both contacts.");

        var (point, du, dv) = blend.EvaluateWithDerivatives(u, v);
        await Assert.That(interior.Position.TryGetDistance(point, out var distance)).IsTrue();
        await Assert.That(distance.Value + distance.ErrorBound).IsLessThanOrEqualTo(tolerance);
        await Assert.That(interior.DerivativeU.Subtract(du).Length).IsLessThanOrEqualTo(tolerance);
        await Assert.That(interior.DerivativeV.Subtract(dv).Length).IsLessThanOrEqualTo(tolerance);

        var axis = opening.Frame.ZAxis;
        var offset = wall.Position.OffsetFrom(opening.Center);
        var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
        if (!radial.TryGetLengthAndDirection(out _, out var normal))
            throw new InvalidOperationException("The procedural wall contact must have a radial normal.");
        await Assert.That(cap.Position.Z).IsEqualTo(10d).Within(tolerance);
        await Assert.That(wall.Position.Z).IsEqualTo(9d).Within(tolerance);
        await Assert.That(cap.DerivativeV.Dot(axis)).IsEqualTo(0d).Within(tolerance);
        await Assert.That(cap.DerivativeVV.Dot(axis)).IsEqualTo(0d).Within(tolerance);
        await Assert.That(wall.DerivativeV.Dot(normal)).IsEqualTo(0d).Within(tolerance);
        await Assert.That(wall.DerivativeVV.Dot(normal)).IsEqualTo(0d).Within(tolerance);
    }

    private static async Task VerifyDisplacedInteriorRefused(BrepRecord record, BrepFaceId face, int controlIndex)
    {
        var authored = record.Faces[face.Index];
        var form = authored.Surface!;
        var point = form.Controls[controlIndex];
        var moved = form with { Controls = form.Controls.SetItem(controlIndex, point with { Z = point.Z + .05 }) };
        var changed = record with { Faces = record.Faces.SetItem(face.Index, authored with { Surface = moved }) };
        // The surface edit leaves the edge and trim tables valid, so the definition must reject the changed form.
        changed.ValidateTopology(requireMatchingTrimParameters: true);
        var error = await Assert.That(() => BrepConverter.ToKernel(changed, validateTopology: true)).Throws<ArgumentException>();
        await Assert.That(error?.ParamName).IsEqualTo("face");
        await Assert.That(error?.Message.Contains("procedural definition", StringComparison.Ordinal)).IsTrue();
    }

    private static BrepRecord ReadStock()
    {
        // The R1 curvature case carries the same b12 archive as the included full-depth round fixture.
        const string filename = "every-hole-top-rim-r10-as-deep-as-plate.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", filename));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var source = JsonDocument.Parse(gzip);
        return BrepConverter.FromSolidCoreRecord(source.RootElement.GetProperty("b12"));
    }
}
