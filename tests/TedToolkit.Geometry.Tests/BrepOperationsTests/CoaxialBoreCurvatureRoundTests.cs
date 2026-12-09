using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CoaxialBoreCurvatureRoundTests
{
    /// <summary>Matches the native R1 equal-area curvature operation with a valid round, held rails and closed seam.</summary>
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
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((8, 17, 11));

        var form = result.GetFace(face).NurbsForm;
        await Assert.That((form.DegreeU, form.DegreeV)).IsEqualTo((2, 7));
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
        var measured = BrepOperations.Measure(record, 1e-9);
        await Assert.That(measured.SurfaceArea).IsEqualTo(4944.103243973055).Within(1e-4);
        await Assert.That(measured.Volume).IsEqualTo(15207.561761177327).Within(1e-4);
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
