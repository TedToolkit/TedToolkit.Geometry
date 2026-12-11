using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class AuthoredCylinderBoundaryTests
{
    private const double Zone = 5e-6;

    [Test]
    public async Task The_archived_axial_boundary_uses_its_spatial_clock_and_two_registered_cylinder_traces()
    {
        var body = await Load("body");
        var kept = await Load("kept");
        var edge = kept.GetEdge(new(3));
        var source = (BSplineCurve)edge.Curve;
        var knots = source.Knots.ToArray().Distinct().ToArray();
        var skin = body.GetFace(new(4)).Surface;
        var owner = kept.GetFace(new(0)).Surface;
        foreach (var swap in new[] { false, true })
        {
            var hit = swap ? kept.IntersectBoundary(new(0), body, new(4), Zone) : body.IntersectBoundary(new(4), kept, new(0), Zone);
            var axial = hit.Curves.ToArray().Where(c => SameSpatialEdge(c.Curve, source)).OrderBy(c => c.Interval.Min).ToArray();
            await Assert.That(axial.Select(c => c.Interval).SequenceEqual(
                knots.Zip(knots.Skip(1), (a, b) => new ParameterInterval(a, b)))).IsTrue();
            foreach (var arc in axial)
            {
                var sourceUv = swap ? arc.FirstParameters : arc.SecondParameters;
                var targetUv = swap ? arc.SecondParameters : arc.FirstParameters;
                await Assert.That(arc.IsCoincidentBoundary).IsTrue();
                await Assert.That(arc.Curve.TryBoundLiftGap((ICurve3d)sourceUv, owner, out var firstGap,
                    arc.Interval, Zone / 8, Zone) && firstGap <= Zone).IsTrue();
                await Assert.That(arc.Curve.TryBoundLiftGap((ICurve3d)targetUv, skin, out var secondGap,
                    arc.Interval, Zone / 8, Zone) && secondGap <= Zone).IsTrue();
                await Assert.That(body.ClassifyFaceUv(new(4), targetUv.Evaluate(arc.Interval.Midpoint), Zone).Location)
                    .IsEqualTo(BrepFacePointLocation.Interior);
            }
            var entry = swap ? axial[0].SecondParameters : axial[0].FirstParameters;
            var exit = swap ? axial[^1].SecondParameters : axial[^1].FirstParameters;
            await Assert.That(body.ClassifyFaceUv(new(4), entry.Evaluate(edge.Interval.Min), Zone).Edge).IsEqualTo(new BrepEdgeId(1));
            await Assert.That(body.ClassifyFaceUv(new(4), exit.Evaluate(edge.Interval.Max), Zone).Edge).IsEqualTo(new BrepEdgeId(16));
            await Assert.That(hit.Points.Length).IsEqualTo(0);
        }
    }

    [Test]
    public async Task Shortening_the_other_cylinder_restricts_the_axial_edge_to_the_two_cut_planes()
    {
        var body = await Load("body");
        var kept = await Load("kept");
        var wall = body.GetFace(new(4));
        var patch = BrepPrimitives.CreateSurfaceSheet(wall.Surface, new(65, 6, 75, 18), Zone);
        var label = BrepConverter.ToRecordWithRadialUses(body).Faces[4].SurfaceLabel;
        var record = BrepConverter.ToRecordWithRadialUses(patch);
        patch = BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, record.Faces[0] with { SurfaceLabel = label }) }, true);
        var edge = kept.GetEdge(new(3));
        var reference = edge.Curve.Evaluate(edge.Interval.Midpoint);
        var hit = patch.IntersectBoundary(new(0), kept, new(0), Zone);
        var heights = new List<ParameterInterval>();
        foreach (var part in hit.Curves.ToArray())
        {
            var middle = part.Curve.Evaluate(part.Interval.Midpoint);
            if (double.Hypot(middle.X - reference.X, middle.Y - reference.Y) > Zone)
                continue;
            var from = part.Curve.Evaluate(part.Interval.Min).Z;
            var to = part.Curve.Evaluate(part.Interval.Max).Z;
            heights.Add(new(Math.Min(from, to), Math.Max(from, to)));
        }
        var ordered = heights.OrderBy(h => h.Min).ToArray();
        await Assert.That(ordered.Length).IsGreaterThan(0);
        await Assert.That(Math.Abs(ordered[0].Min + 18)).IsLessThan(Zone);
        await Assert.That(Math.Abs(ordered[^1].Max + 6)).IsLessThan(Zone);
        for (var i = 1; i < ordered.Length; i++)
            await Assert.That(Math.Abs(ordered[i - 1].Max - ordered[i].Min)).IsLessThan(Zone);
    }

    private static bool SameSpatialEdge(ICurve3d candidate, BSplineCurve source) =>
        candidate is BSplineCurve spline && spline.Degree == source.Degree && spline.Knots.SequenceEqual(source.Knots) &&
        spline.ControlPoints.SequenceEqual(source.ControlPoints) && spline.Weights.SequenceEqual(source.Weights);

    private static async Task<Brep> Load(string part) => LegacyBrepFileReader.Read(
        await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", $"curved_strip_join_{part}.smb")),
        LegacyDatabaseEncoding.BinaryLittleEndian);
}
