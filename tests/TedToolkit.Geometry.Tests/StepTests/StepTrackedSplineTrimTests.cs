using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepTrackedSplineTrimTests
{
    [Test]
    public async Task Should_follow_a_spatial_arc_across_the_spline_seam_from_adjacent_anchors()
    {
        var form = SurfaceSplineForm.Create(new CylinderFaceLabel(default, 2), new(0, 0, Math.Tau, 3));
        var surface = new PeriodicSplineSurface3d(form.Spline);
        var first = new Point2d(surface.DomainU.Max - .4, 1);
        var last = new Point2d(surface.DomainU.Min + .33, 1);
        var origin = Frame3d.Identity.Translate(new(0, 0, 1));
        var circle = new Circle3d(origin, 2);
        var range = new ParameterInterval(Angle(first), Angle(last));
        var edge = new SurfaceBoundaryEdge(new CircularArc3d(circle, range.Min, range.Max), range);
        const double tolerance = 1e-6;
        var worked = SurfaceParameterCurves.TryTrackSplineTrim(surface, edge, first, last, tolerance, out var fitted);
        await Assert.That(worked).IsTrue();
        await Assert.That(fitted!.Evaluate(range.Min)).IsEqualTo(first);
        await Assert.That(fitted.Evaluate(range.Max, SplineKnotSide.Left).X).IsEqualTo(last.X + surface.DomainU.Length).Within(1e-12);
        for (var i = 0; i <= 128; i++)
        {
            var t = range.Evaluate(i / 128d);
            var uv = fitted.Evaluate(t);
            await Assert.That(surface.Evaluate(uv.X, uv.Y).OffsetFrom(circle.Evaluate(t)).Length).IsLessThanOrEqualTo(tolerance);
        }
        await Assert.That(SurfaceParameterCurves.TryTrackSplineTrim(surface, edge, first, new(last.X, 1.01), tolerance, out _)).IsFalse();

        double Angle(Point2d uv)
        {
            var point = surface.Evaluate(uv.X, uv.Y);
            return Math.Atan2(point.Y, point.X);
        }
    }

    [Test]
    public async Task Should_move_the_following_seam_use_to_the_reconstructed_turn()
    {
        var uses = Topology([false, false, false, false, true]);
        ICurve2d[] curves =
        [
            Line(new(0, 0), new(1, 0)), Line(new(1, 0), new(1, .5)),
            Line(new(1, .5), new(.75, .8)), Line(new(.25, .6), new(1, .5)),
            Line(new(1, 0), new(1, .5)),
        ];
        var updated = SurfaceParameterCurves.TryInstallTrackedTrim(curves, uses, 3, Line(new(1.75, .8), new(1, .5)),
            new(1, 0), out var installed);
        await Assert.That(updated).IsTrue();
        await Assert.That(installed![3].Evaluate(0)).IsEqualTo(new Point2d(.75, .8));
        await Assert.That(installed[3].Evaluate(1)).IsEqualTo(new Point2d(0, .5));
        await Assert.That(installed[4].Evaluate(0)).IsEqualTo(default(Point2d));
        await Assert.That(installed[1]).IsEqualTo(curves[1]);
    }

    [Test]
    public async Task Should_refuse_a_new_seam_jump_and_keep_the_original_uses()
    {
        var uses = Topology([false, false]);
        ICurve2d[] curves = [Line(default, new(.25, 1)), Line(new(.25, 1), default)];
        var updated = SurfaceParameterCurves.TryInstallTrackedTrim(curves, uses, 0, Line(default, new(-.75, 1)),
            new(1, 0), out var installed);
        await Assert.That(updated).IsFalse();
        await Assert.That(installed).IsNull();
        await Assert.That(curves[0].Evaluate(1)).IsEqualTo(new Point2d(.25, 1));
        await Assert.That(curves[1].Evaluate(0)).IsEqualTo(new Point2d(.25, 1));
    }

    /// <summary>Repairs a STEP rim from whichever authored end still lies on its spatial edge.</summary>
    [Test]
    [Arguments("0.", "0.")]
    [Arguments("0.3", "0.")]
    [Arguments("0.", "0.3")]
    public async Task Should_replace_a_distant_authored_rim_from_either_anchored_end(string startV, string endV)
    {
        var source = WithBowedRim(startV, "0.5", endV);
        var reader = ReadSeamFixture(source);
        var face = reader.ReadSplineFace(86);
        face.ValidateTopology(requireMatchingTrimParameters: true);

        var spatial = reader.ReadEdge(65);
        var trim = UvCurveConverter.ToKernel(BottomRim(face));
        await Assert.That(((BSplineCurve2d)trim).Degree).IsEqualTo(3);
        var support = new PeriodicSplineSurface3d((BSplineSurface)SurfaceConverter.ToKernel(face.Faces[0].Surface!));
        for (var i = 0; i <= 128; i++)
        {
            var t = spatial.Interval.Evaluate(i / 128d);
            var side = i == 128 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var uv = trim.Evaluate(t, side);
            var lifted = support.Evaluate(uv.X, uv.Y);
            await Assert.That(lifted.OffsetFrom(spatial.Curve.Evaluate(t, side)).Length).IsLessThanOrEqualTo(1e-7);
        }
    }

    /// <summary>Repairs both distant rim uses against the original two valid seam branches in one periodic loop.</summary>
    [Test]
    public async Task Should_retrack_two_independent_distant_rims_in_one_step_loop()
    {
        var source = WithBowedRim("0.", "0.5", "0.").Replace(
            "#132=B_SPLINE_CURVE_WITH_KNOTS('',1,(#130,#131),.UNSPECIFIED.,.F.,.F.,(2,2),(7.,11.),.UNSPECIFIED.);",
            """
            #903=CARTESIAN_POINT('',(2.,1.5));
            #132=B_SPLINE_CURVE_WITH_KNOTS('',2,(#130,#903,#131),.UNSPECIFIED.,.F.,.F.,(3,3),(7.,11.),.UNSPECIFIED.);
            """, StringComparison.Ordinal);
        var reader = ReadSeamFixture(source);
        await Assert.That(reader.ReadParameterCurve(104).Evaluate(9).Y).IsEqualTo(.25).Within(1e-12);
        await Assert.That(reader.ReadParameterCurve(134).Evaluate(9).Y).IsEqualTo(1.75).Within(1e-12);

        var record = reader.ReadSplineFace(86);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var baseline = ReadSeamFixture(SeamFixture()).ReadSplineFace(86);
        var trims = record.Loops[record.Faces[0].Loops.Single()].Trims;
        var originalTrims = baseline.Loops[baseline.Faces[0].Loops.Single()].Trims;
        await Assert.That(trims.Length).IsEqualTo(4);
        var support = new PeriodicSplineSurface3d((BSplineSurface)SurfaceConverter.ToKernel(record.Faces[0].Surface!));
        var curves = trims.Select(trim => UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve)).ToArray();
        var seamStarts = new List<double>();
        var rimCount = 0;
        for (var i = 0; i < trims.Length; i++)
        {
            var trim = trims[i];
            var prior = (i + trims.Length - 1) % trims.Length;
            var start = SurfaceParameterCurves.TrackUseEnd(curves[i], trim.IsReversed, end: false);
            var previousEnd = SurfaceParameterCurves.TrackUseEnd(curves[prior], trims[prior].IsReversed, end: true);
            await Assert.That(start.DistanceTo(previousEnd)).IsLessThanOrEqualTo(1e-9);
            await Assert.That(trim.Edge).IsEqualTo(originalTrims[i].Edge);
            await Assert.That(trim.IsReversed).IsEqualTo(originalTrims[i].IsReversed);
            var specification = record.Edges[trim.Edge!.Value];
            if (specification.StartVertex != specification.EndVertex)
            {
                seamStarts.Add(start.X);
                await Assert.That(JsonSerializer.Serialize(trim)).IsEqualTo(JsonSerializer.Serialize(originalTrims[i]));
                continue;
            }

            rimCount++;
            await Assert.That(((BSplineCurve2d)curves[i]).Degree).IsEqualTo(3);
            var spatial = CurveConverter.ToKernel(specification.Curve);
            var interval = new ParameterInterval(specification.Start, specification.End);
            for (var j = 0; j <= 32; j++)
            {
                var t = interval.Evaluate(j / 32d);
                var side = j == 32 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var uv = curves[i].Evaluate(t, side);
                await Assert.That(support.Evaluate(uv.X, uv.Y).OffsetFrom(spatial.Evaluate(t, side)).Length).IsLessThanOrEqualTo(1e-7);
            }
        }
        await Assert.That(rimCount).IsEqualTo(2);
        await Assert.That(seamStarts.Count).IsEqualTo(2);
        await Assert.That(Math.Abs(seamStarts[0] - seamStarts[1])).IsEqualTo(4d).Within(1e-9);
    }

    /// <summary>Repairs three authored occurrences while retaining all three alternating anchors.</summary>
    [Test]
    public async Task Should_retrack_three_independent_uses_in_one_periodic_step_loop()
    {
        const double tolerance = 1e-7;
        var reader = ReadSeamFixture(WithSplitBottomRim(bowed: true));
        foreach (var id in new[] { 916UL, 956UL, 134UL })
        {
            var authored = reader.ReadParameterCurve(id);
            var start = authored.Evaluate(7);
            var middle = authored.Evaluate(9);
            await Assert.That(Math.Abs(middle.Y - start.Y)).IsEqualTo(.25).Within(1e-12);
        }

        var record = reader.ReadSplineFace(86);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var baseline = ReadSeamFixture(WithSplitBottomRim(bowed: false)).ReadSplineFace(86);
        var trims = record.Loops[record.Faces[0].Loops.Single()].Trims;
        var original = baseline.Loops[baseline.Faces[0].Loops.Single()].Trims;
        await Assert.That(trims.Length).IsEqualTo(6);
        await Assert.That(original.Length).IsEqualTo(trims.Length);
        var support = new PeriodicSplineSurface3d((BSplineSurface)SurfaceConverter.ToKernel(record.Faces[0].Surface!));
        var curves = trims.Select(trim => UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve)).ToArray();
        for (var i = 0; i < trims.Length; i++)
        {
            var trim = trims[i];
            var previous = (i + trims.Length - 1) % trims.Length;
            var start = SurfaceParameterCurves.TrackUseEnd(curves[i], trim.IsReversed, end: false);
            var previousEnd = SurfaceParameterCurves.TrackUseEnd(curves[previous], trims[previous].IsReversed, end: true);
            await Assert.That(start.DistanceTo(previousEnd)).IsLessThanOrEqualTo(1e-9);
            await Assert.That(trim.Edge).IsEqualTo(original[i].Edge);
            await Assert.That(trim.IsReversed).IsEqualTo(original[i].IsReversed);
            if ((i & 1) != 0)
            {
                await Assert.That(JsonSerializer.Serialize(trim)).IsEqualTo(JsonSerializer.Serialize(original[i]));
                continue;
            }

            await Assert.That(((BSplineCurve2d)curves[i]).Degree).IsEqualTo(3);
            var edge = record.Edges[trim.Edge!.Value];
            var spatial = CurveConverter.ToKernel(edge.Curve);
            var range = new ParameterInterval(edge.Start, edge.End);
            for (var j = 0; j <= 32; j++)
            {
                var t = range.Evaluate(j / 32d);
                var side = j == 32 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var uv = curves[i].Evaluate(t, side);
                await Assert.That(support.Evaluate(uv.X, uv.Y).OffsetFrom(spatial.Evaluate(t, side)).Length)
                    .IsLessThanOrEqualTo(tolerance);
            }
        }
        await Assert.That(trims[3].Edge).IsEqualTo(trims[5].Edge);
        var seamStart = SurfaceParameterCurves.TrackUseEnd(curves[3], trims[3].IsReversed, end: false);
        var otherSeamStart = SurfaceParameterCurves.TrackUseEnd(curves[5], trims[5].IsReversed, end: false);
        await Assert.That(Math.Abs(seamStart.X - otherSeamStart.X)).IsEqualTo(4d).Within(1e-9);
    }

    /// <summary>Refuses the STEP face and discards two partial repairs when the third edge leaves its support.</summary>
    [Test]
    public async Task Should_roll_back_three_periodic_step_repairs_when_the_last_edge_leaves_the_support()
    {
        const double tolerance = 1e-7;
        var baseline = ReadSeamFixture(WithSplitBottomRim(bowed: false)).ReadSplineFace(86);
        var reader = ReadSeamFixture(WithSplitBottomRim(bowed: true, topOffSupport: true));
        var support = new PeriodicSplineSurface3d((BSplineSurface)SurfaceConverter.ToKernel(baseline.Faces[0].Surface!));
        var loop = baseline.Loops[baseline.Faces[0].Loops.Single()];
        var uses = loop.Trims.Select(trim => new ParameterLoopUse(trim.Edge!.Value, trim.IsReversed,
            (UvCurveRecord)trim.ParameterCurve)).ToArray();
        var edges = baseline.Edges.ToArray();
        var top = reader.ReadEdge(67);
        var topIndex = uses[4].Edge;
        await Assert.That(top.Curve.Evaluate(top.Interval.Evaluate(.125)).Z).IsGreaterThan(2.2);
        edges[topIndex] = edges[topIndex] with { Curve = CurveConverter.ToRecord(top.Curve) };

        int[] slots = [0, 2, 4];
        ulong[] pcurves = [916, 956, 134];
        for (var i = 0; i < slots.Length; i++)
        {
            var slot = slots[i];
            var edge = edges[uses[slot].Edge];
            var interval = new ParameterInterval(edge.Start, edge.End);
            var stepCurve = reader.ReadParameterCurve(pcurves[i]);
            var seed = StepParameterCurve.WriteSpline(stepCurve.GetSpline(new(stepCurve.DomainStart, stepCurve.DomainEnd))
                .Reparameterize(interval));
            uses[slot] = uses[slot] with { AuthoredCurve = seed };
            var uv = UvCurveConverter.ToKernel(seed);
            var spatial = new SurfaceBoundaryEdge(CurveConverter.ToKernel(edge.Curve), interval);
            await Assert.That(SurfaceParameterCurves.TryOrientDistantSplineTrim(support, spatial, uv, uv, tolerance, out _))
                .IsTrue();
        }

        var original = uses.ToArray();
        var prefix = BrepConverter.TryReplaceDistantSplineParameterTrims(support, edges, uses, slots.AsSpan(0, 2), tolerance,
            out var repairedPrefix);
        await Assert.That(prefix).IsTrue();
        await Assert.That(((SplineCurve2dRecord)repairedPrefix![0].AuthoredCurve!).Degree).IsEqualTo(3);
        await Assert.That(((SplineCurve2dRecord)repairedPrefix[2].AuthoredCurve!).Degree).IsEqualTo(3);
        var repairedAll = BrepConverter.TryReplaceDistantSplineParameterTrims(support, edges, uses, slots, tolerance,
            out var repaired);
        await Assert.That(repairedAll).IsFalse();
        await Assert.That(repaired).IsNull();
        await Assert.That(uses.SequenceEqual(original)).IsTrue();

        Action read = () => reader.ReadSplineFace(86);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*#918*support #20*");
    }

    /// <summary>Refuses invalid or unordered repair slots before resolving edges or publishing changes.</summary>
    [Test]
    [Arguments(int.MaxValue, null)]
    [Arguments(-1, null)]
    [Arguments(0, 0)]
    [Arguments(2, 0)]
    public async Task Should_refuse_malformed_periodic_repair_indices_before_resolving_edges(int first, int? second)
    {
        const double tolerance = 1e-7;
        var record = ReadSeamFixture(SeamFixture()).ReadSplineFace(86);
        var support = new PeriodicSplineSurface3d((BSplineSurface)SurfaceConverter.ToKernel(record.Faces[0].Surface!));
        var loop = record.Loops[record.Faces[0].Loops.Single()];
        var uses = loop.Trims.Select(trim => new ParameterLoopUse(trim.Edge!.Value, trim.IsReversed,
            (UvCurveRecord)trim.ParameterCurve)).ToArray();
        var original = uses.ToArray();
        int[] indices = second is { } last ? [first, last] : [first];

        var accepted = BrepConverter.TryReplaceDistantSplineParameterTrims(support, record.Edges, uses, indices, tolerance,
            out var repaired);
        await Assert.That(accepted).IsFalse();
        await Assert.That(repaired).IsNull();

        // Resolving any of the loop's actual edge references against an empty table would throw.
        var acceptedBeforeLookup = BrepConverter.TryReplaceDistantSplineParameterTrims(support, [], uses, indices, tolerance,
            out var beforeLookup);
        await Assert.That(acceptedBeforeLookup).IsFalse();
        await Assert.That(beforeLookup).IsNull();
        await Assert.That(uses.SequenceEqual(original)).IsTrue();
    }

    /// <summary>Keeps two repairs at the largest supported loop and admits three within the same loop-visit budget.</summary>
    [Test]
    public async Task Should_budget_periodic_repairs_by_complete_loop_visits()
    {
        const int largest = SurfaceParameterCurves.MaximumBoundaryUses;
        var largestWithThree = 2 * largest / 3;
        await Assert.That(BrepConverter.GetDistantPeriodicSplineTrimLimit(6)).IsEqualTo(3);
        await Assert.That(BrepConverter.GetDistantPeriodicSplineTrimLimit(largestWithThree)).IsEqualTo(3);
        await Assert.That(BrepConverter.GetDistantPeriodicSplineTrimLimit(largestWithThree + 1)).IsEqualTo(2);
        await Assert.That(BrepConverter.GetDistantPeriodicSplineTrimLimit(largest)).IsEqualTo(2);
        await Assert.That(BrepConverter.GetDistantPeriodicSplineTrimLimit(largest + 1)).IsEqualTo(0);
    }

    /// <summary>Retains the authored-trim refusal below the distance gate or without a usable start.</summary>
    [Test]
    [Arguments("0.", "0.1", "0.")]
    [Arguments("0.3", "0.5", "0.3")]
    public async Task Should_refuse_a_rim_when_no_distant_retracking_can_be_installed(string startV, string midV, string endV)
    {
        var reader = ReadSeamFixture(WithBowedRim(startV, midV, endV));
        Action read = () => reader.ReadSplineFace(86);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*#65*support #20*");
    }

    /// <summary>Keeps a usable later STEP association even when the first association is much farther off.</summary>
    [Test]
    public async Task Should_keep_the_valid_authored_alternative()
    {
        var source = WithBowedRim("0.", "0.5", "0.").Replace(
            "#60=SURFACE_CURVE('',#30,(#104),.CURVE_3D.);",
            """
            #910=B_SPLINE_CURVE_WITH_KNOTS('',1,(#100,#101),.UNSPECIFIED.,.F.,.F.,(2,2),(7.,11.),.UNSPECIFIED.);
            #911=DEFINITIONAL_REPRESENTATION('',(#910),#26);
            #912=PCURVE('',#20,#911);
            #60=SURFACE_CURVE('',#30,(#104,#912),.CURVE_3D.);
            """, StringComparison.Ordinal);
        var face = ReadSeamFixture(source).ReadSplineFace(86);
        await Assert.That(((SplineCurve2dRecord)BottomRim(face)).Degree).IsEqualTo(1);
    }

    /// <summary>Uses the corrected STEP pcurve orientation for both the distance gate and the walk anchor.</summary>
    [Test]
    [Arguments("0.9", "0.65", true)]
    [Arguments("0.54", "0.5", false)]
    public async Task Should_measure_and_retrack_a_reversed_authored_trim_in_edge_order(string midU, string endU, bool accepted)
    {
        var source = SeamFixture().Replace(
            "#1510=B_SPLINE_CURVE_WITH_KNOTS('',2,(#1507,#1508,#1509),.UNSPECIFIED.,.F.,.F.,(3,3),(7.,11.),.UNSPECIFIED.);",
            $"""
            #900=CARTESIAN_POINT('',(0.5,2.));
            #901=CARTESIAN_POINT('',({midU},1.));
            #902=CARTESIAN_POINT('',({endU},0.));
            #1510=B_SPLINE_CURVE_WITH_KNOTS('',2,(#900,#901,#902),.UNSPECIFIED.,.F.,.F.,(3,3),(7.,11.),.UNSPECIFIED.);
            """, StringComparison.Ordinal);
        var reader = ReadSeamFixture(source);
        if (!accepted)
        {
            Action read = () => reader.ReadSplineFace(1524);
            await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*#1515*support #20*");
            return;
        }

        var face = reader.ReadSplineFace(1524);
        face.ValidateTopology(requireMatchingTrimParameters: true);
        var spatial = reader.ReadEdge(1515);
        var loop = face.Loops[face.Faces[0].Loops[0]];
        var repaired = loop.Trims.Single(use =>
        {
            if (use.Edge is not { } index)
                return false;
            var edge = face.Edges[index];
            var curve = CurveConverter.ToKernel(edge.Curve);
            return curve.Evaluate(edge.Start).OffsetFrom(spatial.Start.Point).Length <= 1e-9 &&
                curve.Evaluate(edge.End, SplineKnotSide.Left).OffsetFrom(spatial.End.Point).Length <= 1e-9;
        });
        var trim = (BSplineCurve2d)UvCurveConverter.ToKernel((UvCurveRecord)repaired.ParameterCurve);
        await Assert.That(trim.Degree).IsEqualTo(3);
        var support = new PeriodicSplineSurface3d((BSplineSurface)SurfaceConverter.ToKernel(face.Faces[0].Surface!));
        for (var i = 0; i <= 16; i++)
        {
            var t = spatial.Interval.Evaluate(i / 16d);
            var side = i == 16 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var uv = trim.Evaluate(t, side);
            await Assert.That(support.Evaluate(uv.X, uv.Y).OffsetFrom(spatial.Curve.Evaluate(t, side)).Length)
                .IsLessThanOrEqualTo(1e-7);
        }
    }

    /// <summary>Repairs an in-range authored trim on an open bilinear support without changing its neighboring uses.</summary>
    [Test]
    public async Task Should_retrack_a_distant_trim_on_an_open_spline_support()
    {
        var source = OpenSplineFixture();
        var reader = ReadOpenSplineFixture(WithBowedOpenTrim(source, "0.5"));
        await Assert.That(reader.ReadParameterCurve(104).Evaluate(9).Y).IsEqualTo(.25).Within(1e-12);

        var record = reader.ReadSplineFace(85);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var original = ReadOpenSplineFixture(source).ReadSplineFace(85);
        var trims = record.Loops[record.Faces[0].Loops[0]].Trims;
        var originalTrims = original.Loops[original.Faces[0].Loops[0]].Trims;
        var spatial = reader.ReadEdge(50);
        var repairedIndex = Enumerable.Range(0, trims.Length).Single(i =>
        {
            if (trims[i].Edge is not { } index)
                return false;
            var edge = record.Edges[index];
            var curve = CurveConverter.ToKernel(edge.Curve);
            return curve.Evaluate(edge.Start) == spatial.Start.Point &&
                curve.Evaluate(edge.End, SplineKnotSide.Left) == spatial.End.Point;
        });

        await Assert.That(trims.Length).IsEqualTo(originalTrims.Length);
        await Assert.That(trims[repairedIndex].Edge).IsEqualTo(originalTrims[repairedIndex].Edge);
        await Assert.That(trims[repairedIndex].IsReversed).IsEqualTo(originalTrims[repairedIndex].IsReversed);
        for (var i = 0; i < trims.Length; i++)
            if (i != repairedIndex)
                await Assert.That(JsonSerializer.Serialize(trims[i])).IsEqualTo(JsonSerializer.Serialize(originalTrims[i]));

        var repair = (SplineCurve2dRecord)trims[repairedIndex].ParameterCurve;
        await Assert.That(repair.Degree).IsEqualTo(3);
        var uv = UvCurveConverter.ToKernel(repair);
        var support = (BSplineSurface)SurfaceConverter.ToKernel(record.Faces[0].Surface!);
        for (var i = 0; i <= 32; i++)
        {
            var t = spatial.Interval.Evaluate(i / 32d);
            var side = i == 32 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var q = uv.Evaluate(t, side);
            var lifted = support.Evaluate(q.X, q.Y);
            await Assert.That(lifted.OffsetFrom(spatial.Curve.Evaluate(t, side)).Length).IsLessThanOrEqualTo(1e-9);
        }
    }

    /// <summary>Refuses an open-chart seed below the gap threshold or with an out-of-range UV control.</summary>
    [Test]
    [Arguments("0.1", .05)]
    [Arguments("1.5", .75)]
    public async Task Should_refuse_an_open_spline_seed_outside_the_retracking_contract(string middleV, double midpointLift)
    {
        var reader = ReadOpenSplineFixture(WithBowedOpenTrim(OpenSplineFixture(), middleV));
        await Assert.That(reader.ReadParameterCurve(104).Evaluate(9).Y).IsEqualTo(midpointLift).Within(1e-12);
        Action read = () => reader.ReadSplineFace(85);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*#50*support #20*");
    }

    /// <summary>Checks the strict 0.1 mm gate with a constant, exactly controlled raw lift.</summary>
    [Test]
    [Arguments(.05, false)]
    [Arguments(.1, false)]
    [Arguments(.10000000000000002, true)]
    public async Task Should_only_qualify_raw_lift_strictly_above_point_one(double height, bool distant)
    {
        var (surface, edge, trim) = ParallelLine(height);
        var qualified = SurfaceParameterCurves.TryOrientDistantSplineTrim(surface, edge, trim, trim, .5, out _);
        await Assert.That(qualified).IsEqualTo(distant);
    }

    /// <summary>Refuses an equal-gap candidate even when the walk can fit within the supplied tolerance.</summary>
    [Test]
    public async Task Should_keep_the_original_when_following_cannot_improve_its_lift()
    {
        var (surface, edge, trim) = ParallelLine(.25);
        ICurve2d[] original = [trim, trim];
        SurfaceParameterEdgeUse[] uses = [new(edge), new(new(edge.Curve, edge.Interval, true))];
        var replaced = SurfaceParameterCurves.TryReplaceDistantSplineTrim(surface, original, uses, 0, .5, out var installed);
        await Assert.That(replaced).IsFalse();
        await Assert.That(installed).IsNull();
        await Assert.That(original[0]).IsEqualTo(trim);
        await Assert.That(original[1]).IsEqualTo(trim);
    }

    /// <summary>Discards a successful first repair when the second spatial edge cannot be lifted within tolerance.</summary>
    [Test]
    public async Task Should_publish_no_replacements_when_the_second_distant_trim_cannot_be_recovered()
    {
        const double tolerance = 1e-7;
        var (surface, _, _) = ParallelLine(0);
        var nonPlanar = BSplineCurve.FromControlNet(2, [new(0, 1, 0), new(.5, 1, .5), new(1, 1, 0)], [0, 0, 0, 1, 1, 1]);
        EdgeRecord[] edges =
        [
            Record(new LineSegment3d(default, new(1, 0, 0))),
            Record(new LineSegment3d(new(1, 0, 0), new(1, 1, 0))),
            Record(nonPlanar),
            Record(new LineSegment3d(default, new(0, 1, 0))),
        ];
        var bottom = new BSplineCurve2d(2, [default, new(.5, .5), new(1, 0)], [0, 0, 0, 1, 1, 1]);
        var top = new BSplineCurve2d(2, [new(0, 1), new(.5, .5), new(1, 1)], [0, 0, 0, 1, 1, 1]);
        ParameterLoopUse[] boundary =
        [
            new(0, false, UvCurveConverter.ToRecord(bottom)),
            new(1, false, UvCurveConverter.ToRecord(Line(new(1, 0), new(1, 1)))),
            new(2, true, UvCurveConverter.ToRecord(top)),
            new(3, true, UvCurveConverter.ToRecord(Line(default, new(0, 1)))),
        ];
        var original = boundary.ToArray();
        var topQualifies = SurfaceParameterCurves.TryOrientDistantSplineTrim(surface, new(nonPlanar, new(0, 1)), top, top,
            tolerance, out _);
        await Assert.That(topQualifies).IsTrue();
        var firstWorked = BrepConverter.TryReplaceDistantSplineParameterTrims(surface, edges, boundary, [0], tolerance, out var first);
        await Assert.That(firstWorked).IsTrue();
        await Assert.That(((SplineCurve2dRecord)first![0].AuthoredCurve!).Degree).IsEqualTo(3);

        var bothWorked = BrepConverter.TryReplaceDistantSplineParameterTrims(surface, edges, boundary, [0, 2],
            tolerance, out var both);
        await Assert.That(bothWorked).IsFalse();
        await Assert.That(both).IsNull();
        for (var i = 0; i < boundary.Length; i++)
            await Assert.That(boundary[i]).IsEqualTo(original[i]);

        static EdgeRecord Record(ICurve3d curve) => new(CurveConverter.ToRecord(curve), 0, 1, null, null, false, null);
    }

    private static (PeriodicSplineSurface3d Surface, SurfaceBoundaryEdge Edge, BSplineCurve2d Trim) ParallelLine(double height)
    {
        var surface = new PeriodicSplineSurface3d(new BSplineSurface(1, 1,
            [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]));
        var edge = new SurfaceBoundaryEdge(new Line3d(new(0, 0, height), new(1, 0, 0)), new(0, 1));
        return (surface, edge, Line(default, new(1, 0)));
    }

    private static UvCurveRecord BottomRim(BrepRecord face)
    {
        var loop = face.Loops[face.Faces[0].Loops[0]];
        var rim = loop.Trims.Single(use => use.Edge is { } index &&
            face.Edges[index].StartVertex == face.Edges[index].EndVertex &&
            CurveConverter.ToKernel(face.Edges[index].Curve).Evaluate(face.Edges[index].Start).Z == 0);
        return (UvCurveRecord)rim.ParameterCurve;
    }

    private static StepGeometryReader ReadSeamFixture(string source) => new(StepPart21.Parse(source));

    private static string SeamFixture() =>
        File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_spline_seam.stp"));

    private static string WithBowedRim(string startV, string midV, string endV) =>
        SeamFixture().Replace(
            "#102=B_SPLINE_CURVE_WITH_KNOTS('',1,(#100,#101),.UNSPECIFIED.,.F.,.F.,(2,2),(7.,11.),.UNSPECIFIED.);",
            $"""
            #900=CARTESIAN_POINT('',(0.,{startV}));
            #901=CARTESIAN_POINT('',(2.,{midV}));
            #902=CARTESIAN_POINT('',(4.,{endV}));
            #102=B_SPLINE_CURVE_WITH_KNOTS('',2,(#900,#901,#902),.UNSPECIFIED.,.F.,.F.,(3,3),(7.,11.),.UNSPECIFIED.);
            """, StringComparison.Ordinal);

    private static string WithSplitBottomRim(bool bowed, bool topOffSupport = false)
    {
        // The three bottom edges use the same rational quarter spans as archive curve #30.
        var source = SeamFixture().Replace("#84=EDGE_LOOP('',(#80,#81,#82,#83));",
            $"""
            {BottomPiece(910, 50, 52, 0, 1, "#1,#2,#3", "3,3", "0.,1.", "1.,0.7071067811865476,1.", bowed)}
            {BottomPiece(930, 52, 53, 1, 3, "#3,#4,#5,#6,#7", "3,2,3", "1.,2.,3.", "1.,0.7071067811865476,1.,0.7071067811865476,1.", false)}
            {BottomPiece(950, 53, 50, 3, 4, "#7,#8,#1", "3,3", "3.,4.", "1.,0.7071067811865476,1.", bowed)}
            #84=EDGE_LOOP('',(#919,#939,#959,#81,#82,#83));
            """, StringComparison.Ordinal);
        if (bowed)
            source = source.Replace(
                "#132=B_SPLINE_CURVE_WITH_KNOTS('',1,(#130,#131),.UNSPECIFIED.,.F.,.F.,(2,2),(7.,11.),.UNSPECIFIED.);",
                """
                #970=CARTESIAN_POINT('',(2.,1.5));
                #132=B_SPLINE_CURVE_WITH_KNOTS('',2,(#130,#970,#131),.UNSPECIFIED.,.F.,.F.,(3,3),(7.,11.),.UNSPECIFIED.);
                """, StringComparison.Ordinal);
        if (topOffSupport)
            source = source.Replace("B_SPLINE_CURVE(2,(#11,#12,#13,", "B_SPLINE_CURVE(2,(#11,#971,#13,", StringComparison.Ordinal)
                .Replace("#62=SURFACE_CURVE('',#40,(#134),.CURVE_3D.);",
                    """
                    #971=CARTESIAN_POINT('',(1.,1.,2.7));
                    #62=SURFACE_CURVE('',#40,(#134),.CURVE_3D.);
                    """, StringComparison.Ordinal);
        return source;

        static string BottomPiece(int id, int startVertex, int endVertex, int startU, int endU,
            string controls, string multiplicities, string knots, string weights, bool bowed)
        {
            var middlePoint = bowed
                ? FormattableString.Invariant($"#{id + 2}=CARTESIAN_POINT('',({(startU + endU) / 2d:0.0},0.5));")
                : string.Empty;
            var uv = bowed ? $"2,(#{id + 1},#{id + 2},#{id + 3}),.UNSPECIFIED.,.F.,.F.,(3,3)"
                : $"1,(#{id + 1},#{id + 3}),.UNSPECIFIED.,.F.,.F.,(2,2)";
            return $"""
                #{id}=(BOUNDED_CURVE() B_SPLINE_CURVE(2,({controls}),.UNSPECIFIED.,.F.,.F.) B_SPLINE_CURVE_WITH_KNOTS(({multiplicities}),({knots}),.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE(({weights})) REPRESENTATION_ITEM(''));
                #{id + 1}=CARTESIAN_POINT('',({startU}.,0.));
                {middlePoint}
                #{id + 3}=CARTESIAN_POINT('',({endU}.,0.));
                #{id + 4}=B_SPLINE_CURVE_WITH_KNOTS('',{uv},(7.,11.),.UNSPECIFIED.);
                #{id + 5}=DEFINITIONAL_REPRESENTATION('',(#{id + 4}),#26);
                #{id + 6}=PCURVE('',#20,#{id + 5});
                #{id + 7}=SURFACE_CURVE('',#{id},(#{id + 6}),.CURVE_3D.);
                #{id + 8}=EDGE_CURVE('',#{startVertex},#{endVertex},#{id + 7},.T.);
                #{id + 9}=ORIENTED_EDGE('',*,*,#{id + 8},.T.);
                """;
        }
    }

    private static string OpenSplineFixture() =>
        File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_spline_shell.stp"));

    private static StepGeometryReader ReadOpenSplineFixture(string source) => new(StepPart21.Parse(source), 27);

    private static string WithBowedOpenTrim(string source, string middleV) =>
        source.Replace(
            "#102=B_SPLINE_CURVE_WITH_KNOTS('',1,(#100,#101),.UNSPECIFIED.,.F.,.F.,(2,2),(7.,11.),.UNSPECIFIED.);",
            $"""
            #900=CARTESIAN_POINT('',(0.5,{middleV}));
            #102=B_SPLINE_CURVE_WITH_KNOTS('',2,(#100,#900,#101),.UNSPECIFIED.,.F.,.F.,(3,3),(7.,11.),.UNSPECIFIED.);
            """, StringComparison.Ordinal);

    private static SurfaceParameterEdgeUse[] Topology(bool[] backward) =>
        backward.Select(reversed => new SurfaceParameterEdgeUse(new(new Circle3d(default, 1), new(0, 1), reversed))).ToArray();

    private static BSplineCurve2d Line(Point2d first, Point2d last) => new(1, [first, last], [0, 0, 1, 1]);
}
