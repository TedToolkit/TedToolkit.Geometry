using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class PrimitiveBoundaryCaseTests
{
    /// <summary>Compares the two chart boundaries of a circular seam used to start a cross-body blend.</summary>
    [Test]
    [Arguments("seam-inward-negative", -1)]
    [Arguments("seam-inward-positive", 1)]
    public async Task Should_keep_the_selected_seam_occurrence_in_the_portable_blend(string key, int sign)
    {
        var first = BrepPrimitives.CreateCylinder(Frame3d.Identity, 1, 2);
        var second = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(1, 3, 0)), 1, 2);
        var start = SeamUse(first, new(1, 0, 1), sign);
        var end = SeamUse(second, new(2, 3, 1), -1);
        var a = BrepConverter.ToRecordWithRadialUses(first);
        var b = BrepConverter.ToRecordWithRadialUses(second);
        var options = new BoundaryBlendOptions(BoundaryBlendContinuity.G1);
        SurfaceRecord result = BrepOperations.CreateBoundaryBlendSurface(a, start, b, end, options);
        var restored = JsonSerializer.Deserialize<SurfaceRecord>(JsonSerializer.Serialize(result))!;
        var surface = (BSplineSurface)SurfaceConverter.ToKernel(restored);
        var chart = surface.ActiveSurfaceBounds;
        var native = (await Reference())[key];
        var index = 0;
        foreach (var (u, v) in new[] { (0d, 0d), (.37, .2), (.5, .5), (.79, .85), (1d, 1d) })
        {
            var value = surface.Evaluate(chart.U.Evaluate(u), chart.V.Evaluate(v));
            await Assert.That(value.OffsetFrom(new(native[index], native[index + 1], native[index + 2])).Length).IsLessThan(2e-7);
            index += 3;
        }
        foreach (var v in new[] { chart.Min.Y, chart.Max.Y })
        {
            var (_, _, direction) = surface.EvaluateWithDerivatives(chart.U.Evaluate(.37), v);
            await Assert.That(direction.Subtract(new(native[index], native[index + 1], native[index + 2])).Length).IsLessThan(2e-7);
            index += 3;
        }
    }

    /// <summary>Checks loss of material, a surviving outside loop, and disconnected offset regions.</summary>
    [Test]
    [Arguments("before-collapse", 2.75d, CurveOffsetSide.Left, false)]
    [Arguments("point-line-collapse", 3d, CurveOffsetSide.Left, false)]
    [Arguments("after-collapse", 3.25d, CurveOffsetSide.Left, false)]
    [Arguments("after-collapse-shell", 3.25d, CurveOffsetSide.Left, true)]
    [Arguments("other-side-survives", 3.25d, CurveOffsetSide.Both, true)]
    [Arguments("island-disappears", 1d, CurveOffsetSide.Left, false)]
    [Arguments("neck-splits", .75d, CurveOffsetSide.Left, false)]
    public async Task Should_match_the_native_closed_profile_offset_outcomes(string key, double distance, CurveOffsetSide side, bool shell)
    {
        var rectangle = Polygon([new(0, 0, 0), new(8, 0, 0), new(8, 6, 0), new(0, 6, 0)]);
        var profile = key switch
        {
            "island-disappears" => [.. rectangle, .. Polygon([new(12, 0, 0), new(13, 0, 0), new(13, 1, 0), new(12, 1, 0)])],
            "neck-splits" => Polygon([new(0, 0, 0), new(4, 0, 0), new(4, 1.5, 0), new(8, 1.5, 0), new(8, 0, 0),
                new(12, 0, 0), new(12, 4, 0), new(8, 4, 0), new(8, 2.5, 0), new(4, 2.5, 0), new(4, 4, 0), new(0, 4, 0)]),
            _ => rectangle,
        };
        var native = (await Reference())[key];
        if (native[0] == 0)
        {
            await Assert.That(() => BrepOperations.CreateOffsetProfile(profile, distance, side, shellRegion: shell))
                .Throws<ArithmeticException>();
            return;
        }

        var output = BrepOperations.CreateOffsetProfile(profile, distance, side, shellRegion: shell);
        var restored = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(output))!;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(restored.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(restored.Faces.Sum(face => face.Loops.Length)).IsEqualTo((int)native[2]);
        await Assert.That(BrepOperations.Measure(restored).SurfaceArea).IsEqualTo(native[3]).Within(2e-5);
        var mesh = BrepTessellator.TessellateAll(restored);
        await Assert.That(mesh.GetFacesWithTriangles(restored.Faces.Length).All(covered => covered)).IsTrue();
    }

    private static BrepEdgeUseReference SeamUse(Brep body, Point3d middle, int sign)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            if (edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(middle).Length >= 1e-8)
                continue;
            foreach (var use in body.GetRadialEdgeUses(new(i)))
                if (body.TryGetEdgeUseBinormal(use, edge.Interval.Midpoint, new(use.Face, false), out var frame) &&
                    frame.Binormal.Y * sign > .9)
                    return use;
        }
        throw new InvalidOperationException("The required seam occurrence was not found.");
    }

    private static CurveRecord[] Polygon(Point3d[] points) => Enumerable.Range(0, points.Length)
        .Select(i => CurveConverter.ToRecord(new LineSegment3d(points[i], points[(i + 1) % points.Length]))).ToArray();

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("primitive_boundary_cases", "TEDTOOLKIT_PRIMITIVE_BOUNDARY_CASES_REFERENCE");
}
