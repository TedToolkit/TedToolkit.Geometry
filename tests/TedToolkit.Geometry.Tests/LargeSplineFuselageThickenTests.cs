using System.Diagnostics;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class LargeSplineFuselageThickenTests
{
    private const int CountU = 300;
    private const int CountV = 240;
    private const double Thickness = 1.2;
    private const double ModelTolerance = 1e-7;
    private const double ThicknessTolerance = 1e-3;

    // SolidCore's offset_surface.rs::a_fuselage_loft_whose_offset_net_is_past_the_old_cap_thickens_inward_by_its_exact_offset.
    [Test]
    public async Task Should_thicken_the_full_fuselage_loft_inward_by_its_certified_offset(CancellationToken cancellationToken)
    {
        var surface = CreateFuselageSurface();
        await Assert.That(surface.ControlPointCountU).IsEqualTo(CountU);
        await Assert.That(surface.ControlPointCountV).IsEqualTo(CountV);
        var sheet = BrepPrimitives.CreateSurfaceSheet(surface, tolerance: ModelTolerance);
        var source = BrepConverter.ToRecord(sheet);
        // The native net_sheet record assigns 1e-7 to each vertex and edge as well as to the body.
        source = source with
        {
            Vertices = [.. source.Vertices.Select(vertex => vertex with { Tolerance = ModelTolerance })],
            Edges = [.. source.Edges.Select(edge => edge with { Tolerance = ModelTolerance })],
        };
        sheet = BrepConverter.ToKernel(source, validateTopology: true);
        var started = Stopwatch.StartNew();
        await AssertValid(sheet, cancellationToken);
        Console.WriteLine($"Fuselage source validation took {started.Elapsed}.");

        started.Restart();
        var thickened = BrepOperations.ThickenSheet(source, -Thickness, symmetric: false, cancellationToken: cancellationToken);
        var elapsedThickening = started.Elapsed;
        Console.WriteLine($"Fuselage thickening took {elapsedThickening}.");
        var solid = BrepConverter.ToKernel(thickened, validateTopology: true);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        started.Restart();
        await AssertValid(solid, cancellationToken);
        Console.WriteLine($"Fuselage result validation took {started.Elapsed}.");

        var basis = new BrepFaceSurface3d(sheet.GetFace(new(0)));
        var innerId = -1;
        var farthestMinimum = double.NegativeInfinity;
        // As in the native test, select the skin with the largest minimum distance over its 3 by 3 UV grid.
        for (var i = 0; i < solid.Faces.Length; i++)
        {
            var candidate = new BrepFaceSurface3d(solid.GetFace(new(i)));
            var distance = ReadDistances(basis, candidate, 2, cancellationToken).Least;
            if (distance >= farthestMinimum)
            {
                farthestMinimum = distance;
                innerId = i;
            }
        }
        if (innerId < 0)
            throw new InvalidOperationException("No inner fuselage skin was found.");
        var inner = solid.GetFace(new(innerId));
        await Assert.That(inner.NurbsForm.ControlPoints.Length).IsGreaterThan(1 << 18);

        // Compare the seeded nearest distance at every vertex of the native 100 by 100 parameter grid.
        var (least, largest, mean) = ReadDistances(basis, new BrepFaceSurface3d(inner), 100, cancellationToken);
        Console.WriteLine(FormattableString.Invariant(
            $"Fuselage thickness least {least:F9}, largest {largest:F9}, mean {mean:F9} mm; thickened in {elapsedThickening}."));
        await Assert.That(Math.Abs(least - Thickness)).IsLessThanOrEqualTo(ThicknessTolerance);
        await Assert.That(Math.Abs(largest - Thickness)).IsLessThanOrEqualTo(ThicknessTolerance);
    }

    private static async Task AssertValid(Brep body, CancellationToken cancellationToken)
    {
        var report = body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        var details = $"Topology: {string.Join(", ", report.TopologyIssues)}; vertices: {string.Join(", ", report.VertexToleranceIssues)}; findings: {string.Join(", ", report.Findings)}";
        await Assert.That(report.IsValid).IsTrue().Because(details);
    }

    private static (double Least, double Largest, double Mean) ReadDistances(BrepFaceSurface3d basis,
        BrepFaceSurface3d skin, int intervals, CancellationToken cancellationToken)
    {
        var bounds = skin.Domain;
        var least = double.PositiveInfinity;
        var largest = 0d;
        var sum = 0d;
        for (var i = 0; i <= intervals; i++)
        for (var j = 0; j <= intervals; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var s = (double)i / intervals;
            var t = (double)j / intervals;
            var uv = new Point2d(bounds.Min.X + (bounds.Max.X - bounds.Min.X) * s,
                bounds.Min.Y + (bounds.Max.Y - bounds.Min.Y) * t);
            var point = skin.Evaluate(uv);
            if (!basis.TryGetClosestPoint(point, uv, out var nearest) || !double.IsFinite(nearest.Distance))
                throw new InvalidOperationException(FormattableString.Invariant($"Nearest-point search failed at ({uv.X:R}, {uv.Y:R})."));
            least = Math.Min(least, nearest.Distance);
            largest = Math.Max(largest, nearest.Distance);
            sum += nearest.Distance;
        }
        return (least, largest, sum / ((intervals + 1) * (intervals + 1)));
    }

    private static BSplineSurface CreateFuselageSurface()
    {
        var uKnots = ClampedKnots(CountU);
        var vKnots = ClampedKnots(CountV);
        var controls = new Point3d[CountU * CountV];
        for (var i = 0; i < CountU; i++)
        for (var j = 0; j < CountV; j++)
        {
            var u = (uKnots[i + 1] + uKnots[i + 2] + uKnots[i + 3]) / 3;
            var v = (vKnots[j + 1] + vKnots[j + 2] + vKnots[j + 3]) / 3;
            var theta = -1.3 + 2.6 * v;
            var a = 1800 + 400 * Math.Sin(Math.PI * u);
            var b = 1600 + 300 * Math.Sin(Math.PI * u);
            var c = 200 * Math.Sin(2 * Math.PI * u);
            controls[i * CountV + j] = new(12000 * u, a * Math.Sin(theta), b * Math.Cos(theta) + c);
        }
        return new(3, 3, controls, uKnots, vKnots);
    }

    private static double[] ClampedKnots(int count)
    {
        var spans = count - 3;
        var knots = new double[count + 4];
        for (var i = 1; i < spans; i++)
            knots[3 + i] = (double)i / spans;
        knots.AsSpan(count).Fill(1);
        return knots;
    }
}
