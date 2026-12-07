using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tests.BrepConverterTests;
using TedToolkit.Geometry.Tests.BrepPrimitivesTests;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PortableEdgeTrimGapBoundTests
{
    /// <summary>Bounds the peak between the endpoints and midpoint in the native cubic regression.</summary>
    [Test]
    [Arguments(.9, true)]
    [Arguments(1.1, false)]
    public async Task Should_compare_the_entire_paired_trim_with_the_limit(double peakRatio, bool accepted)
    {
        // solidcore/src/blend/blend_corner/proved_trim.rs::a_trim_s_gap_is_its_largest_distance_and_is_not_proved_past_the_tolerance.
        // The native trim at v = 0.5 is translated to the rectangle's lower boundary at v = 0.
        const double within = 1e-5;
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var sheet = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 1, 1));
        var edges = sheet.Edges.ToArray();
        var peak = peakRatio * within;
        var curve = new BSplineCurve(3, [new(0, 0, 0), new(1d / 3, 0, 2.25 * peak), new(2d / 3, 0, 0), new(1, 0, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        edges[0] = edges[0] with { Curve = curve };
        var body = new Brep(sheet.Vertices.ToArray(), edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray());
        var record = BrepConverter.ToRecordWithRadialUses(body);

        await Assert.That(curve.Evaluate(.5).Z).IsLessThan(within);
        await Assert.That(curve.Evaluate(1d / 3).Z).IsEqualTo(peak).Within(1e-14);
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(record, new(0), within, out var gap)).IsEqualTo(accepted);
        if (accepted)
        {
            await Assert.That(gap).IsGreaterThanOrEqualTo(peak - 1e-14);
            await Assert.That(gap).IsLessThanOrEqualTo(within);
        }
        else
        {
            await Assert.That(gap).IsEqualTo(0d);
        }
    }

    /// <summary>Requires the stored parameter correspondence on both sides of a shared edge.</summary>
    [Test]
    public async Task Should_keep_intrinsic_direction_and_check_the_worst_occurrence()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var id = new BrepEdgeId(0);
        var edge = box.GetEdge(id);
        var uses = box.GetRadialEdgeUses(id).ToArray();
        var changed = uses[1];
        var face = box.GetFace(changed.Face);
        var loop = face.Loops[changed.LoopIndex];
        var original = box.GetLoopTrim(new(changed.Face, false), loop, changed.TrimIndex).ParameterCurve;
        var start = original.Evaluate(original.DomainStart);
        var end = original.Evaluate(original.DomainEnd);
        var (first, last) = (edge.Interval.Min, edge.Interval.Max);
        var source = BrepConverter.ToRecordWithRadialUses(box);

        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(uses.Count(use => use.IsUpper)).IsEqualTo(1);
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(source, id, 1e-6, out var exact)).IsTrue();
        await Assert.That(exact).IsLessThanOrEqualTo(1e-6);

        var a = new Coordinate3(start.X, start.Y, 0);
        var b = new Coordinate3(end.X, end.Y, 0);
        var uneven = start.Along(end.OffsetFrom(start), .7);
        var paced = new SplineCurveRecord(2, [a, new(uneven.X, uneven.Y, 0), b],
            [first, first, first, last, last, last], []);
        var slowed = WithTrim(paced);

        await Assert.That(BrepOperations.TryBoundEdgeTrimImageGap(slowed, changed.Face, changed.LoopIndex,
            changed.TrimIndex, out var image, sufficientBound: 1e-5)).IsTrue();
        await Assert.That(image).IsLessThanOrEqualTo(1e-5);
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(slowed, id, .01, out _)).IsFalse();
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(slowed, id, .101, out var gap)).IsTrue();
        await Assert.That(gap).IsGreaterThanOrEqualTo(.1 - 1e-14);
        await Assert.That(gap).IsLessThanOrEqualTo(.101);

        var shifted = new SplineCurveRecord(1, [a, b], [20, 20, 40, 40], []);
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(WithTrim(shifted), id, 1e-5, out _)).IsFalse();

        BrepRecord WithTrim(CurveRecord parameters)
        {
            var oldLoop = source.Loops[loop.Index];
            var trim = oldLoop.Trims[changed.TrimIndex] with { ParameterCurve = parameters, ParameterInterval = null };
            return source with { Loops = source.Loops.SetItem(loop.Index, oldLoop with
            {
                Trims = oldLoop.Trims.SetItem(changed.TrimIndex, trim),
            }) };
        }
    }

    /// <summary>Reserves the stored deviation certificate before enclosing a trim on the round's net.</summary>
    [Test]
    public async Task Should_include_the_adopted_rounds_definition_to_net_deviation()
    {
        const double bound = 1e-7;
        const double within = 1e-5;
        var definition = CertifiedBlendFaceTests.CreateSplineSupportRound("polynomial");
        await Assert.That(definition.TryCreateSplineForm(bound, out var certified)).IsTrue();
        var form = BrepPrimitives.CreateRectangularSplineSheet(certified!.NurbsForm, null);
        var withBlend = form.WithProceduralBlend(new(0), definition, bound);
        var exact = BrepConverter.ToRecordWithRadialUses(form);
        var retained = BrepConverter.ToRecordWithRadialUses(withBlend);
        await Assert.That(retained.Faces[0].ProceduralBlend!.FormDeviationBound).IsEqualTo(bound);

        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(exact, new(0), bound, out var netGap)).IsTrue();
        await Assert.That(netGap).IsLessThan(bound);
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(retained, new(0), bound, out _)).IsFalse();
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(retained, new(0), within, out var gap)).IsTrue();
        await Assert.That(gap).IsGreaterThanOrEqualTo(bound);
        await Assert.That(gap).IsLessThanOrEqualTo(within);

        var surface = BrepOperations.GetFaceSurface(retained, new(0));
        var edge = withBlend.GetEdge(new(0));
        var face = withBlend.GetFace(new(0));
        var trim = withBlend.GetLoopTrim(new(new(0), false), face.Loops[0], 0).ParameterCurve;
        foreach (var fraction in new[] { 0d, .17, .43, .75, 1d })
        {
            var t = edge.Interval.Evaluate(fraction);
            var uv = trim.Evaluate(t);
            var lifted = surface.Evaluate(new Point2d(uv.X, uv.Y));
            await Assert.That(lifted.OffsetFrom(edge.Curve.Evaluate(t)).Length).IsLessThanOrEqualTo(gap);
        }
    }

    /// <summary>Keeps the authored point and trim certificate after adopting a screw wall label.</summary>
    [Test]
    public async Task Should_certify_the_same_authored_net_with_or_without_a_screw_wall_label()
    {
        // The saved screw-sweep-retained observations distinguish the live point from its spline approximation.
        var native = (await CurvatureSampleReference.Read())["screw-sweep-retained"];
        Point3d a = new(3, -2, 3), b = new(4, -2, 3), c = new(4, -2, 3.5), d = new(3, -2, 3.5);
        var solid = BrepPrimitives.CreateScrewSweep([new LineSegment3d(a, b), new LineSegment3d(b, c),
            new LineSegment3d(c, d), new LineSegment3d(d, a)], new(1, -2, 3), new(0, 0, 2), 2.8, .08, tolerance: .01);
        var wallIndex = Array.FindIndex(solid.Faces.ToArray(), face => face.ProceduralSweep is { } sweep &&
            Math.Abs(sweep.Evaluate(0, .5).Z - 3) < 1e-12);
        await Assert.That(wallIndex).IsGreaterThanOrEqualTo(0);
        var wall = solid.GetFace(new(wallIndex));
        var liveSweep = wall.ProceduralSweep!;
        var liveTrim = solid.GetLoop(wall.Loops[0]).GetTrim(3);
        await Assert.That(liveTrim.Edge.HasValue && liveTrim.ParameterCurve is not null).IsTrue();
        await Assert.That(solid.TryBoundEdgeTrimGap(liveTrim.Edge.GetValueOrDefault(), .01, out var refused)).IsFalse();
        await Assert.That(refused).IsEqualTo(0d);

        // The cropped sheet's left edge is a constant-U isocurve within the authored knot rectangle.
        var authored = wall.NurbsForm;
        var crop = new Bounds2d(0, .125, authored.ActiveSurfaceBounds.U.Midpoint, .875);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(authored.Extract(crop), null);
        var plain = WithAuthoredSurface(sheet, authored, crop);
        var faceId = new BrepFaceId(0);
        var left = new BrepEdgeId(3);
        var label = BrepConverter.ToRecord(solid).Faces[wallIndex].ScrewSweep!;
        var adopted = BrepOperations.AdoptScrewSweepDefinitions(plain, [(faceId, label)]);
        var face = BrepConverter.ToKernel(adopted, validateTopology: true).GetFace(faceId);
        await Assert.That(face.ScrewSweepDefinition).IsNotNull();
        await Assert.That(face.ProceduralSweep).IsNull();
        await Assert.That(adopted.Faces[0].Surface).IsEqualTo(plain.Faces[0].Surface);
        await Assert.That(face.NurbsForm.ActiveSurfaceBounds).IsEqualTo(authored.ActiveSurfaceBounds);
        await Assert.That(face.ModeledDomain).IsEqualTo((Bounds2d?)crop);

        const double within = 1e-7;
        await Assert.That(face.ScrewSweepDefinition!.FormDeviationBound).IsGreaterThan(within);
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(plain, left, within, out var plainGap)).IsTrue();
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(adopted, left, within, out var adoptedGap)).IsTrue();
        await Assert.That(adoptedGap).IsEqualTo(plainGap);
        await Assert.That(adoptedGap).IsLessThanOrEqualTo(within);

        var forward = liveSweep.Evaluate(0, 0).X < liveSweep.Evaluate(0, 1).X;
        var uv = new Point2d(native[0], forward ? native[1] : 1 - native[1]);
        var support = BrepOperations.GetFaceSurface(adopted, faceId);
        var point = support.Evaluate(uv);
        await Assert.That(point.OffsetFrom(new(native[7], native[8], native[9])).Length).IsLessThan(1e-12);
        await Assert.That(liveSweep.Evaluate(uv.X, uv.Y).OffsetFrom(new(native[4], native[5], native[6])).Length)
            .IsLessThan(1e-12);
        await Assert.That(point.OffsetFrom(liveSweep.Evaluate(uv.X, uv.Y)).Length).IsGreaterThan(1e-5);
    }

    /// <summary>Proves the authored spline lift inside a crop and rejects the same trim outside the modeled window.</summary>
    [Test]
    public async Task Should_use_the_authored_spline_with_the_modeled_uv_window()
    {
        var authored = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var trimmed = BrepPrimitives.CreateRectangularSplineSheet(authored.Extract(new(.25, .25, .75, .75)), null);
        var input = WithAuthoredSurface(trimmed, authored, new(.125, .125, .875, .875));
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(input, validateTopology: true);
        var face = restored.GetFace(new(0));
        await Assert.That(ReferenceEquals(face.Surface, face.NurbsForm)).IsFalse();
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(input, new(0), 1e-7, out var gap)).IsTrue();
        await Assert.That(gap).IsLessThanOrEqualTo(1e-7);

        // The lift at v = .25 remains on the original support but is below the narrower face chart.
        var outside = input with { Faces = [input.Faces[0] with { ModeledDomain = new(.125, .375, .875, .875) }] };
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(outside, new(0), 1e-7, out _)).IsFalse();
    }

    /// <summary>Refuses an edge on the rounded extracted net when it is outside tolerance on the authored spline.</summary>
    [Test]
    public async Task Should_refuse_a_false_lift_caused_by_rounding_the_extracted_net()
    {
        const double scale = 1e20;
        var authored = new BSplineSurface(1, 1, [new(0, 0, scale), new(0, 1, scale), new(1, 0, -scale), new(1, 1, -scale)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var u = Math.BitIncrement(.5);
        var domain = new Bounds2d(u, 0, .75, 1);
        var rounded = BrepPrimitives.CreateRectangularSplineSheet(authored.Extract(domain), null);
        var left = new BrepEdgeId(3);
        var edge = rounded.GetEdge(left);
        var exactHeight = -2 * (u - .5) * scale;
        await Assert.That(Math.Abs(edge.Curve.Evaluate(edge.Interval.Midpoint).Z - exactHeight)).IsGreaterThan(1d);

        var input = WithAuthoredSurface(rounded, authored, domain);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(input, left, 1, out var gap)).IsFalse();
        await Assert.That(gap).IsEqualTo(0d);
    }

    /// <summary>Returns zero for a wire edge and checks query admission and cancellation.</summary>
    [Test]
    public async Task Should_return_zero_when_an_edge_has_no_stored_trims()
    {
        var line = new LineSegment3d(default, new(2, 0, 0)).ToBSplineCurve();
        var wire = BrepTestTopology.CreateWire(line, new(0, 1));
        var record = BrepConverter.ToRecordWithRadialUses(wire);
        await Assert.That(wire.TryBoundEdgeTrimGap(new(0), 0, out var kernel)).IsTrue();
        await Assert.That(kernel).IsEqualTo(0d);
        await Assert.That(BrepOperations.TryBoundEdgeTrimGap(record, new(0), 1e-5, out var portable)).IsTrue();
        await Assert.That(portable).IsEqualTo(0d);
        await Assert.That(() => BrepOperations.TryBoundEdgeTrimGap(record, new(1), 1e-5, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.TryBoundEdgeTrimGap(record, new(0), double.NaN, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.TryBoundEdgeTrimGap(record, new(0), 1e-5, out _, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static BrepRecord WithAuthoredSurface(Brep sheet, BSplineSurface authored, Bounds2d domain)
    {
        var record = BrepConverter.ToRecordWithRadialUses(sheet);
        return record with
        {
            Faces = [record.Faces[0] with
            {
                Surface = (SplineSurfaceRecord)SurfaceConverter.ToRecord(authored),
                ModeledDomain = new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y),
            }],
        };
    }
}
