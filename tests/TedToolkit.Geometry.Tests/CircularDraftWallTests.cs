using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class CircularDraftWallTests
{
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("half-disc-extend", 10d, -3d, CurveOffsetCorner.CurveExtension, false, true, true)]
    [Arguments("half-disc-tangent", 10d, -3d, CurveOffsetCorner.LinearExtension, false, true, false)]
    [Arguments("half-disc-inward", 10d, 10d, CurveOffsetCorner.LinearExtension, false, true, true)]
    [Arguments("half-disc-down", 10d, -3d, CurveOffsetCorner.CurveExtension, true, true, true)]
    [Arguments("half-disc-open", 10d, -3d, CurveOffsetCorner.CurveExtension, false, false, true)]
    [Arguments("tangent-bar", 10d, 5d, CurveOffsetCorner.CurveExtension, false, true, false)]
    [Arguments("major-arc-20", 10d, 20d, CurveOffsetCorner.CurveExtension, false, true, true)]
    [Arguments("major-arc-30", 10d, 30d, CurveOffsetCorner.CurveExtension, false, true, true)]
    [Arguments("quarter-arc", 3d, 30d, CurveOffsetCorner.CurveExtension, false, true, true)]
    public async Task Should_match_the_continued_circular_wall_and_its_shared_seams(string key, double height, double angle,
        CurveOffsetCorner rule, bool down, bool cap, bool curvedSeams)
    {
        var body = BrepPrimitives.CreateExtrusion(Profile(key), down ? Z.Scale(-1) : Z, height, new(angle, rule), cap);
        await DirectionalExtrusionTests.Compare(body, key, meshFaces: false);
        await CheckTopologyAndTrims(body, curvedSeams, crossesQuarter: key == "major-arc-30");
        if (cap)
        {
            var volume = IntegrateArea(key, height, angle);
            await Assert.That(body.GetVolume(1e-9)).IsEqualTo(volume).Within(volume * 2e-8);
        }
    }

    /// <summary>Checks the authored conical wall trims and their exact shared clocks through strict exchange.</summary>
    [Test]
    [Arguments(CurveOffsetCorner.CurveExtension)]
    [Arguments(CurveOffsetCorner.LinearExtension)]
    public async Task Should_keep_exact_seam_pcurves_on_a_contracting_half_disc(CurveOffsetCorner corner)
    {
        // SolidCore issue_2405_blend_follow_ups::a_draft_cone_wall_keeps_its_exact_seam_pcurves.
        var body = BrepPrimitives.CreateExtrusion(Profile("half-disc-inward"), Z, 10, new(10, corner), capEnds: true);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Check(body);
        await Check(BrepConverter.ToKernel(record, validateTopology: true));

        static async Task Check(Brep candidate)
        {
            await Assert.That(candidate.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(candidate.CheckOutwardSolid().IsOutward).IsTrue();
            await Assert.That(candidate.Faces.Length).IsEqualTo(4);
            await Assert.That(candidate.Edges.Length).IsEqualTo(6);
            await Assert.That(candidate.Vertices.Length).IsEqualTo(4);

            var cone = candidate.Faces.ToArray().Single(face => face.SurfaceLabel is ConeFaceLabel);
            var uses = candidate.GetLoop(cone.Loops[0]).Edges.ToArray();
            await Assert.That(uses.Length).IsEqualTo(4);
            var radius = 20d;
            var angle = Math.PI / 18;
            var slope = Math.Tan(angle);
            var normalScale = Math.Cos(angle);
            var coneGap = 0d;
            var liftGap = 0d;
            var curvedSeams = 0;
            foreach (var use in uses)
            {
                var edge = candidate.GetEdge(use.Edge);
                var trim = use.ParameterCurve!;
                await Assert.That(trim.DomainStart).IsEqualTo(edge.Interval.Min);
                await Assert.That(trim.DomainEnd).IsEqualTo(edge.Interval.Max);
                if (trim is BSplineCurve { Degree: 3 } seam && !seam.Weights.IsEmpty)
                    curvedSeams++;
                for (var i = 0; i <= 32; i++)
                {
                    var t = edge.Interval.Evaluate(i / 32d);
                    var xyz = edge.Curve.Evaluate(t);
                    var uv = trim.Evaluate(t);
                    var distance = Math.Abs((double.Hypot(xyz.X, xyz.Y) - (radius - slope * xyz.Z)) * normalScale);
                    coneGap = Math.Max(coneGap, distance);
                    liftGap = Math.Max(liftGap, cone.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(xyz).Length);
                }
            }
            await Assert.That(curvedSeams).IsEqualTo(2);
            await Assert.That(coneGap).IsLessThanOrEqualTo(1e-13);
            await Assert.That(liftGap).IsLessThanOrEqualTo(1e-12);
        }
    }

    [Test]
    [Arguments("quarter-apex-tangent", 10d, 90d, 6d, CurveOffsetCorner.LinearExtension, false, true)]
    [Arguments("quarter-apex-extend", 10d, 90d, 6d, CurveOffsetCorner.CurveExtension, false, true)]
    [Arguments("quarter-apex-down", 10d, 90d, 6d, CurveOffsetCorner.CurveExtension, true, true)]
    [Arguments("quarter-apex-sheet", 10d, 90d, 6d, CurveOffsetCorner.CurveExtension, false, false)]
    [Arguments("acute-sector-apex", 12d, 60d, 6d, CurveOffsetCorner.LinearExtension, false, true)]
    [Arguments("obtuse-sector-apex", 12d, 120d, 7d, CurveOffsetCorner.CurveExtension, false, true)]
    [Arguments("clipped-sector-apex", 10d, 90d, 6d, CurveOffsetCorner.CurveExtension, false, true)]
    public async Task Should_end_all_sector_walls_at_one_shared_apex(string key, double radius, double sweep, double height,
        CurveOffsetCorner rule, bool down, bool cap)
    {
        var half = double.DegreesToRadians(sweep) / 2;
        var (sin, cos) = Math.SinCos(half);
        var inset = radius * sin / (1 + sin);
        var profile = Sector(radius, sweep);
        var bevel = key == "clipped-sector-apex" ? inset * (2 - Math.Sqrt(2)) : 0;
        if (bevel > 0)
        {
            var begin = new Point3d(bevel, 0, 0);
            var end = new Point3d(0, bevel, 0);
            profile =
            [
                new LineSegment3d(begin, new(radius, 0, 0)),
                profile[1],
                new LineSegment3d(new(0, radius, 0), end),
                new LineSegment3d(end, begin),
            ];
        }
        var body = BrepPrimitives.CreateExtrusion(profile, down ? Z.Scale(-1) : Z, height, new(45, rule), cap);
        await DirectionalExtrusionTests.Compare(body, key, meshFaces: false);
        var point = new Point3d((radius - inset) * cos, (radius - inset) * sin, down ? -inset : inset);
        var vertices = body.Vertices.ToArray();
        var apex = new BrepVertexId(Array.FindIndex(vertices, vertex => vertex.Point.OffsetFrom(point).Length <= 2e-10));
        await Assert.That(apex.Index).IsGreaterThanOrEqualTo(0);
        var incident = body.Edges.ToArray().Select((edge, i) => (edge, i))
            .Where(entry => entry.edge.StartVertex == apex || entry.edge.EndVertex == apex)
            .Select(entry => entry.i).ToArray();
        await Assert.That(incident.Length).IsEqualTo(profile.Length);
        var mesh = await CheckTopologyAndTrims(body, curvedSeams: true, crossesQuarter: false, coneEdgeCount: 3);
        var apexSample = mesh.TopologicalVertices[apex.Index];
        await Assert.That(apexSample.HasValue).IsTrue();
        await Assert.That(incident.All(edge => mesh.EdgeVertices[edge].Contains(apexSample!.Value))).IsTrue();
        if (cap)
        {
            var volume = IntegrateContractingSector(radius, half, inset) - bevel * bevel * inset / 6;
            await Assert.That(body.GetVolume(1e-9)).IsEqualTo(volume).Within(volume * 5e-9);
        }
    }

    [Test]
    [Arguments("quarter-apex-at-far-end", ExtrusionCornerRefusal.WallCloses)]
    [Arguments("half-disc-apart", ExtrusionCornerRefusal.Apart)]
    public async Task Should_report_the_pinned_refusal_for_a_pinched_end_or_lost_crossing(string key, ExtrusionCornerRefusal reason)
    {
        var atFar = reason == ExtrusionCornerRefusal.WallCloses;
        var profile = atFar ? Sector(10, 90) : Profile("half-disc-inward");
        var height = atFar ? 10 / (1 + Math.Sqrt(2)) : 14;
        var native = (await DirectionalExtrusionTests.ReadNative())["extrusion-" + key];
        await Assert.That(native[0]).IsEqualTo(-1d);
        await Assert.That(native[1]).IsEqualTo(atFar ? 3d : 1d);
        try
        {
            _ = BrepPrimitives.CreateExtrusion(profile, Z, height, new(45, CurveOffsetCorner.LinearExtension));
            throw new InvalidOperationException("The draft should have refused the terminal section.");
        }
        catch (ExtrusionCornerException refusal)
        {
            await Assert.That(refusal.Reason).IsEqualTo(reason);
            await Assert.That(refusal.Corner.OffsetFrom(new(native[2], native[3], native[4])).Length).IsLessThanOrEqualTo(1e-11);
        }
    }

    [Test]
    public async Task Should_refuse_a_circular_wall_that_shrinks_past_its_axis()
    {
        var native = (await DirectionalExtrusionTests.ReadNative())["extrusion-circular-wall-closes"];
        await Assert.That(native[0]).IsEqualTo(-1d);
        await Assert.That(native[1]).IsEqualTo(3d);
        try
        {
            _ = BrepPrimitives.CreateExtrusion(Profile("half-disc-inward"), Z, 25, new(45, CurveOffsetCorner.CurveExtension));
            throw new InvalidOperationException("The circular wall should have closed below the far end.");
        }
        catch (ExtrusionCornerException refusal)
        {
            await Assert.That(refusal.Reason).IsEqualTo(ExtrusionCornerRefusal.WallCloses);
            await Assert.That(refusal.Corner.OffsetFrom(new(native[2], native[3], native[4])).Length).IsLessThanOrEqualTo(1e-12);
        }
    }

    private static ICurve3d[] Profile(string key)
    {
        var zero = default(Point3d);
        return key switch
        {
            "tangent-bar" =>
            [
                new LineSegment3d(zero, new(40, 0, 0)),
                Arc(new(40, 8, 0), 8, -Math.PI / 2, Math.PI),
                new LineSegment3d(new(40, 16, 0), new(0, 16, 0)),
                new LineSegment3d(new(0, 16, 0), zero),
            ],
            "major-arc-20" or "major-arc-30" =>
            [
                Arc(zero, 8, -Math.PI / 2, Math.PI * 4 / 3),
                new LineSegment3d(new(-4 * Math.Sqrt(3), 4, 0), new(0, -8, 0)),
            ],
            "quarter-arc" => Sector(10, 90),
            _ => [new LineSegment3d(new(-20, 0, 0), new(20, 0, 0)), Arc(zero, 20, 0, Math.PI)],
        };
    }

    private static CircularArc3d Arc(Point3d center, double radius, double start, double sweep) =>
        new(new(Frame3d.Identity.Translate(center.OffsetFrom(default)), radius), start, start + sweep);

    private static ICurve3d[] Sector(double radius, double sweep)
    {
        var angle = double.DegreesToRadians(sweep);
        var (sin, cos) = Math.SinCos(angle);
        return
        [
            new LineSegment3d(default, new(radius, 0, 0)),
            Arc(default, radius, 0, angle),
            new LineSegment3d(new(radius * cos, radius * sin, 0), default),
        ];
    }

    private static async Task<BrepMesh> CheckTopologyAndTrims(Brep body, bool curvedSeams, bool crossesQuarter, int coneEdgeCount = 4)
    {
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
        var cone = rebuilt.Faces.ToArray().Single(face => face.SurfaceLabel is ConeFaceLabel);
        var coneId = new BrepFaceId(Array.IndexOf(rebuilt.Faces.ToArray(), cone));
        var curved = 0;
        var foundQuarterCut = false;
        var grid = cone.Surface.KnotsU.ToArray().Where(knot => knot > cone.Surface.DomainU.Start && knot < cone.Surface.DomainU.End).ToArray();
        foreach (var use in rebuilt.GetLoop(cone.Loops[0]).Edges.ToArray())
        {
            var edge = rebuilt.GetEdge(use.Edge);
            var trim = use.ParameterCurve!;
            await Assert.That(trim.DomainStart).IsEqualTo(edge.Interval.Min);
            await Assert.That(trim.DomainEnd).IsEqualTo(edge.Interval.Max);
            var startHeight = trim.Evaluate(trim.DomainStart).Y;
            var endHeight = trim.Evaluate(trim.DomainEnd).Y;
            if (startHeight != endHeight && trim is BSplineCurve { Degree: 3 } seamTrim && !seamTrim.Weights.IsEmpty)
            {
                curved++;
                foreach (var knot in seamTrim.Knots.ToArray())
                    if (seamTrim.DomainStart < knot && knot < seamTrim.DomainEnd)
                        foundQuarterCut |= grid.Any(quarter => Math.Abs(quarter - seamTrim.Evaluate(knot).X) <= 1e-11);
            }
            foreach (var ratio in new[] { 0d, .13, .38, .61, .86, 1d })
            {
                var t = edge.Interval.Evaluate(ratio);
                var uv = trim.Evaluate(t);
                var point = cone.Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(point.OffsetFrom(edge.Curve.Evaluate(t)).Length).IsLessThanOrEqualTo(2e-10);
            }
        }
        await Assert.That(curved).IsEqualTo(curvedSeams ? 2 : 0);
        if (crossesQuarter)
            await Assert.That(foundQuarterCut).IsTrue();
        var options = new BrepTessellationOptions(chordTolerance: .015);
        var mesh = BrepTessellator.TessellateAll(record, options);
        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(face => face)).IsTrue();
        var coneEdges = mesh.GetFaceEdges(coneId.Index);
        await Assert.That(coneEdges.Length).IsEqualTo(coneEdgeCount);
        await Assert.That(coneEdges.All(edge => mesh.EdgeVertices[edge].Length >= 2)).IsTrue();
        return mesh;
    }

    private static double IntegrateContractingSector(double radius, double half, double apexHeight)
    {
        const int steps = 1024;
        var (sin, cos) = Math.SinCos(half);
        var spacing = apexHeight / steps;
        var sum = radius * radius * half;
        for (var i = 1; i < steps; i++)
        {
            var z = i * spacing;
            var r = radius - z;
            var vertex = z / sin;
            var reach = Math.Sqrt(r * r - z * z) - vertex * cos;
            var y = reach * sin;
            var angle = Math.Atan2(y, vertex + reach * cos);
            sum += (i % 2 == 0 ? 2 : 4) * (r * r * angle - vertex * y);
        }
        return sum * spacing / 3;
    }

    private static double IntegrateArea(string key, double height, double angle)
    {
        const int steps = 1024;
        var spacing = height / steps;
        var tangent = Math.Tan(double.DegreesToRadians(angle));
        var sum = Section(0) + Section(height);
        for (var i = 1; i < steps; i++)
            sum += (i % 2 == 0 ? 2 : 4) * Section(i * spacing);
        return sum * spacing / 3;

        double Section(double z)
        {
            var inset = z * tangent;
            return key switch
            {
                "half-disc-tangent" => Math.PI * Math.Pow(20 - inset, 2) / 2 - 2 * (20 - inset) * inset,
                "tangent-bar" => (40 - inset) * (16 - 2 * inset) + Math.PI * Math.Pow(8 - inset, 2) / 2,
                "major-arc-20" or "major-arc-30" => Segment(8 - inset, -4 + inset),
                "quarter-arc" => QuarterSegment(10 - inset, inset),
                _ => Segment(20 - inset, inset),
            };
        }

        static double Segment(double radius, double distance) =>
            radius * radius * Math.Acos(distance / radius) - distance * Math.Sqrt(radius * radius - distance * distance);

        static double QuarterSegment(double radius, double inset)
        {
            var end = Math.Sqrt(radius * radius - inset * inset);
            return Primitive(end) - Primitive(inset) - inset * (end - inset);

            double Primitive(double x) => (x * Math.Sqrt(radius * radius - x * x) +
                radius * radius * Math.Asin(x / radius)) / 2;
        }
    }
}
