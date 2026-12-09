using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class ConsumedThroughBoreChamferTests
{
    /// <summary>Replaces the archived cylindrical bore wall with the full-depth conical chamfer at its original edge clocks.</summary>
    [Test]
    public async Task Should_chamfer_to_the_opposite_through_bore_rim()
    {
        var stock = ReadArchivedPlate();
        var snapshot = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var top = new BrepEdgeId(4);
        var bottom = new BrepEdgeId(13);
        var seam = new BrepEdgeId(14);
        var size = ChamferSize.FromSetbacks(10, 10);
        if (!ExactRoundBuilder.TryInsertCircularChamfer(stock, top, new(0), size, out var edited, out var face))
            throw new InvalidOperationException("The full-depth chamfer should consume the cylindrical bore wall.");
        await Assert.That(face).IsEqualTo(new BrepFaceId(6));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(snapshot);
        var record = BrepConverter.ToRecordWithRadialUses(edited);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((7, 15, 10));
        var wall = result.GetFace(face);
        var cone = (ConeFaceLabel)wall.SurfaceLabel!;
        await Assert.That(cone.RadiusAtOrigin).IsEqualTo(5d);
        await Assert.That(cone.HalfAngleRadians).IsEqualTo(Math.PI / 4);
        var middle = cone.Frame.ToLocal(wall.Surface.Evaluate(wall.Surface.ActiveSurfaceBounds.U.Midpoint, 5));
        await Assert.That(double.Hypot(middle.X, middle.Y)).IsEqualTo(10d).Within(1e-10);
        await Assert.That(middle.Z).IsEqualTo(5d).Within(1e-10);
        var blend = wall.ProceduralBlend!;
        var parametric = (ChamferSurface3d)blend.Definition;
        await Assert.That(parametric.Sizes.GetSetbacks()).IsEqualTo((10d, 10d));
        var chart = wall.Surface.ActiveSurfaceBounds;
        var u = chart.U.Evaluate(.37);
        var v = chart.V.Evaluate(.4);
        var procedural = blend.EvaluateWithDerivatives(u, v);
        var spline = wall.Surface.EvaluateWithDerivatives(u, v);
        await Assert.That(procedural.Point.OffsetFrom(spline.Point).Length).IsLessThanOrEqualTo(1e-6);
        await Assert.That(procedural.DerivativeU.Subtract(spline.DerivativeU).Length).IsLessThanOrEqualTo(1e-6);
        await Assert.That(procedural.DerivativeV.Subtract(spline.DerivativeV).Length).IsLessThanOrEqualTo(1e-6);

        await Assert.That(((Circle3d)result.GetEdge(top).CurveLabel!).Radius).IsEqualTo(15d);
        await Assert.That(((Circle3d)result.GetEdge(bottom).CurveLabel!).Radius).IsEqualTo(5d);
        (BrepEdgeId Edge, ParameterInterval Clock)[] clocks = [(top, new(0, 1)), (bottom, new(0, 1)), (seam, new(1, 11))];
        foreach (var (edge, clock) in clocks)
        {
            await Assert.That(result.GetEdge(edge).Interval).IsEqualTo(clock);
            await Assert.That(result.TryBoundEdgeTrimGap(edge, 1e-6, out _)).IsTrue();
            await Assert.That(result.GetRadialEdgeUses(edge).Length).IsEqualTo(2);
        }
        var far = result.GetEdge(bottom).Curve.Evaluate(.37);
        await Assert.That(far.OffsetFrom(stock.GetEdge(bottom).Curve.Evaluate(.37)).Length).IsLessThanOrEqualTo(1e-10);
        for (var i = 0; i < 6; i++)
        {
            var retained = result.GetFace(new(i)).Plane!;
            var original = stock.GetFace(new(i)).Plane!;
            await Assert.That((retained.Origin, retained.AxisU, retained.AxisV))
                .IsEqualTo((original.Origin, original.AxisU, original.AxisV));
        }
        var measured = BrepOperations.Measure(record, 1e-9);
        await Assert.That(measured.SurfaceArea).IsEqualTo(4903.17842422993).Within(1e-5);
        await Assert.That(measured.Volume).IsEqualTo(12596.60795858996).Within(1e-5);
        await Assert.That(measured.SurfaceArea).IsEqualTo(4800 - 250 * Math.PI + 200 * Math.PI * Math.Sqrt(2)).Within(1e-5);
        await Assert.That(measured.Volume).IsEqualTo(16000 - 3250 * Math.PI / 3).Within(1e-5);
    }

    /// <summary>Keeps the 0.1 mm cylindrical strip and its bottom rim when the archived 9.9 mm chamfer fits.</summary>
    [Test]
    public async Task Should_retain_the_bottom_bore_wall_when_the_chamfer_stops_short()
    {
        var stock = ReadArchivedPlate();
        var top = new BrepEdgeId(4);
        var bottom = new BrepEdgeId(13);
        var originalRim = stock.GetEdge(bottom).Curve.Evaluate(.37);
        var size = ChamferSize.FromSetbacks(9.9, 9.9);
        if (!ExactRoundBuilder.TryInsertCircularChamfer(stock, top, new(0), size, out var edited, out _))
            throw new InvalidOperationException("The 9.9 mm chamfer should fit with a cylindrical strip below it.");

        var record = BrepConverter.ToRecordWithRadialUses(edited);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((8, 17, 11));

        var wall = result.GetFace(new(6));
        await Assert.That(wall.SurfaceLabel is CylinderFaceLabel { Radius: 5d }).IsTrue();
        var bounds = wall.Surface.ActiveSurfaceBounds;
        var u = bounds.U.Evaluate(.37);
        var firstWallEnd = wall.Surface.Evaluate(u, bounds.V.Min);
        var secondWallEnd = wall.Surface.Evaluate(u, bounds.V.Max);
        await Assert.That(Math.Min(firstWallEnd.Z, secondWallEnd.Z)).IsEqualTo(0d).Within(1e-6);
        await Assert.That(Math.Max(firstWallEnd.Z, secondWallEnd.Z)).IsEqualTo(.1).Within(1e-6);
        var retainedRim = result.GetEdge(bottom).Curve.Evaluate(.37);
        await Assert.That(retainedRim.OffsetFrom(originalRim).Length).IsLessThanOrEqualTo(1e-10);

        // The native every-hole-top-rim-chamfer-9-9-fits rig reports these measures for b16.
        var measured = BrepOperations.Measure(record, 1e-9);
        await Assert.That(measured.SurfaceArea).IsEqualTo(4902.429158932609).Within(1e-5);
        await Assert.That(measured.Volume).IsEqualTo(12658.969619961252).Within(1e-5);
    }

    private static Brep ReadArchivedPlate()
    {
        // The two native chamfer cases share the b12 bytes already linked by the full-depth round fixture.
        const string fixture = "every-hole-top-rim-r10-as-deep-as-plate.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var archive = JsonDocument.Parse(gzip);
        var input = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b12"));
        return BrepConverter.ToKernel(input, validateTopology: true);
    }
}
