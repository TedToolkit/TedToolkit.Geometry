using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class AuthoredCylinderBoundaryTests
{
    private const double Zone = 5e-6;

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task The_archived_cylinder_face_pair_matches_the_pinned_natural_sections(bool reverse, bool nativeWithUv)
    {
        var body = await Load("body");
        var kept = await Load("kept");
        var (first, firstFace, second, secondFace) = reverse
            ? (kept, new BrepFaceId(0), body, new BrepFaceId(4))
            : (body, new BrepFaceId(4), kept, new BrepFaceId(0));
        var expected = await SolidCoreReference.ReadObservations("archived_cylinder_baseline",
            "TEDTOOLKIT_ARCHIVED_CYLINDER_BASELINE_SOLIDCORE_REFERENCE");
        var key = "archived-cylinder-pair" + (reverse ? "-reversed" : "") + (nativeWithUv ? "-uv" : "");
        var result = first.IntersectBoundary(firstFace, second, secondFace, Zone);
        var curves = result.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo((int)expected[key][0]);
        await Assert.That(result.Points.Length).IsEqualTo((int)expected[key][1]);
        if (nativeWithUv)
        {
            await Assert.That(expected[$"{key}-body-uv-count"][0]).IsEqualTo(0);
            await Assert.That(expected[$"{key}-kept-uv-count"][0]).IsEqualTo(0);
        }

        var a = first.GetFace(firstFace).Surface;
        var b = second.GetFace(secondFace).Surface;
        for (var i = 0; i < curves.Length; i++)
        {
            var section = curves[i];
            var native = expected[$"{key}-curve-{i:00}-xyz"];
            await Assert.That(section.FirstFace).IsEqualTo(firstFace);
            await Assert.That(section.SecondFace).IsEqualTo(secondFace);
            await Assert.That(section.IsCoincidentBoundary).IsTrue();
            await Assert.That(Math.Abs(section.Interval.Min - native[0])).IsLessThan(1e-9);
            await Assert.That(Math.Abs(section.Interval.Max - native[1])).IsLessThan(1e-9);
            for (var station = 0; station < 9; station++)
            {
                var parameter = section.Interval.Evaluate(station / 8d);
                var point = section.Curve.Evaluate(parameter);
                var offset = 2 + 3 * station;
                var expectedPoint = new Point3d(native[offset], native[offset + 1], native[offset + 2]);
                await Assert.That(point.OffsetFrom(expectedPoint).Length).IsLessThan(Zone);

                // The managed result always provides paired lifts. The native cone path omits them.
                var uvA = section.FirstParameters.Evaluate(parameter);
                var uvB = section.SecondParameters.Evaluate(parameter);
                await Assert.That(point.OffsetFrom(a.Evaluate(uvA.X, uvA.Y)).Length).IsLessThan(Zone);
                await Assert.That(point.OffsetFrom(b.Evaluate(uvB.X, uvB.Y)).Length).IsLessThan(Zone);
            }
        }
    }

    [Test]
    public async Task The_forced_coincident_boundary_uses_the_authored_axial_clock_and_two_registered_cylinder_traces()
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
            var curves = new List<BrepBoundaryCurve>();
            var points = new List<BrepFacePairPoint>();
            if (swap)
                ProtoTopologyManager.CollectFacePairGeometry(kept, new(0), body, new(4), Zone, curves, points, default,
                    preferAuthoredCoincidentBoundaries: true);
            else
                ProtoTopologyManager.CollectFacePairGeometry(body, new(4), kept, new(0), Zone, curves, points, default,
                    preferAuthoredCoincidentBoundaries: true);
            var axial = curves.Where(c => SameSpatialEdge(c.Curve, source)).OrderBy(c => c.Interval.Min).ToArray();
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
            await Assert.That(points.Count).IsEqualTo(0);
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
