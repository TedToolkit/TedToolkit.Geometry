// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tangent-cut coil wire cases in the pinned kernel's step_in/tests.rs (#20575).

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepTangentCoilWireTests
{
    private const double GeometryTolerance = 1e-7;
    private const double SourceUncertaintyMillimeters = 1e-5;

    /// <summary>Imports the tangent-cut coil as three closed faces and tracks the second cut edge on the wire's own wall.</summary>
    [Test]
    [Arguments("step_tangent_coil_wire_scale1.stp", .005)]
    [Arguments("step_tangent_coil_wire_scale0_998.stp", .006)]
    [Arguments("step_tangent_coil_wire_scale1_002.stp", .005)]
    public async Task Should_import_the_coil_wire_below_its_nearly_tangent_cut(string fixture, double maximumWallGap)
    {
        // These source-derived replays of coil_wire_file(1.125, 22, scale, 8.995466109045587) vary only the wall controls.
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", fixture);
        var exchange = StepPart21.Parse(File.ReadAllText(path));
        await Assert.That(exchange.Entities.Values.Any(entity => entity.Name == "PCURVE")).IsFalse();
        var imported = StepGeometryReader.ReadSolids(exchange);
        var failures = string.Join(" | ", imported.Failures.Select(issue => issue.Message));
        await Assert.That(imported.Failures.IsEmpty).IsTrue().Because(failures);
        await Assert.That(imported.Bodies.Length).IsEqualTo(1);

        var body = imported.Bodies[0];
        var record = body.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var kernel = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.EntityId).IsEqualTo(365UL);
        await Assert.That(body.RepresentationContextId).IsEqualTo((ulong?)366);
        await Assert.That(body.ToleranceMillimeters).IsEqualTo(SourceUncertaintyMillimeters);
        await Assert.That(kernel.IsManifoldSolid).IsTrue();
        await Assert.That(body.FaceOrigins.Order().SequenceEqual(new[] { 343UL, 353UL, 363UL })).IsTrue();
        await Assert.That(record.Faces.Length).IsEqualTo(3);
        await Assert.That(record.Edges.Length).IsEqualTo(5);

        var wallIndex = body.FaceOrigins.IndexOf(343UL);
        var startIndex = body.FaceOrigins.IndexOf(353UL);
        var cutIndex = body.FaceOrigins.IndexOf(363UL);
        var wall = record.Faces[wallIndex];
        var wallLoop = record.Loops[wall.Loops.Single()];
        var cutLoop = record.Loops[record.Faces[cutIndex].Loops.Single()];
        var reader = new StepGeometryReader(exchange, body.RepresentationContextId);
        await Assert.That(reader.Context.DistanceUncertaintyMillimeters).IsEqualTo((double?)SourceUncertaintyMillimeters);
        var authoredSeam = reader.ReadEdge(36);
        var authoredCut = reader.ReadEdge(108);
        var support = kernel.GetFace(new(wallIndex)).NurbsForm;
        var seam = wallLoop.Trims.Where(ContainsSeam).ToArray();
        await Assert.That(seam.Length).IsEqualTo(2);
        await Assert.That(seam[0].Edge).IsEqualTo(seam[1].Edge);
        await Assert.That(seam[0].IsReversed).IsNotEqualTo(seam[1].IsReversed);
        var joint = kernel.GetEdge(new(seam[0].Edge!.Value));
        var measured = StepWindingLiftParityTests.Inspect(joint, support, SourceUncertaintyMillimeters, seam);
        await Assert.That(joint.Curve is BSplineCurve).IsTrue();
        await Assert.That(joint.Interval).IsEqualTo(authoredSeam.Interval);
        await Assert.That(joint.Tolerance).IsEqualTo(measured.Target).Within(1e-10);
        if (fixture == "step_tangent_coil_wire_scale1.stp")
        {
            var seamRecord = record.Edges[seam[0].Edge!.Value];
            await Assert.That(measured.Stations).IsEqualTo(0.004333620247404532).Within(1e-10);
            await Assert.That(seamRecord.Tolerance).IsEqualTo(measured.Target).Within(1e-10);
            await Assert.That(measured.Accepted).IsEqualTo(2);
            await Assert.That(measured.AtFileAllowance).IsEqualTo(.005411590822098521).Within(1e-10);
            await Assert.That(measured.Target).IsEqualTo(.005425455947641276).Within(1e-10);
            await Assert.That(measured.Target).IsGreaterThan(measured.Stations);
            foreach (var use in seam)
            {
                var curve = UvCurveConverter.ToKernel((UvCurveRecord)use.ParameterCurve!);
                await Assert.That(curve is BSplineCurve2d { Degree: 1 }).IsTrue();
                await Assert.That(curve.Evaluate(seamRecord.End).Y).IsEqualTo(8.995294626027516).Within(1e-10);
            }
        }
        if (fixture == "step_tangent_coil_wire_scale0_998.stp")
        {
            // Fixed SolidCore longest_drop_run joins the short high-side iso to the cubic
            // continuation. STEP assembly seats the two periodic copies after measuring reach.
            var seamRecord = record.Edges[seam[0].Edge!.Value];
            await Assert.That(measured.Stations).IsEqualTo(.003403080396102029).Within(1e-10);
            await Assert.That(seamRecord.Tolerance).IsEqualTo(measured.Target).Within(1e-10);
            await Assert.That(measured.Accepted).IsEqualTo(1);
            await Assert.That(measured.AtFileAllowance).IsEqualTo(.0051572997590123544).Within(1e-10);
            await Assert.That(measured.Target).IsEqualTo(.005184239414239602).Within(1e-10);
            await Assert.That(measured.Target).IsGreaterThan(measured.Stations);
            var sided = seam.OrderBy(use => ((SplineCurve2dRecord)use.ParameterCurve!).Controls[0].X).ToArray();
            await Assert.That(sided[0].IsReversed).IsTrue();
            await Assert.That(sided[1].IsReversed).IsFalse();
            var lines = new[] { -3.1415610508163283, 3.141624256363258 };
            for (var i = 0; i < sided.Length; i++)
            {
                var curve = (SplineCurve2dRecord)sided[i].ParameterCurve!;
                await Assert.That(curve.Degree).IsEqualTo(3);
                await Assert.That(curve.Controls.Length).IsEqualTo(196);
                await Assert.That(curve.GetParameterDomain()).IsEqualTo(new TrimIntervalRecord(seamRecord.Start, seamRecord.End));
                await Assert.That(curve.Knots[4]).IsEqualTo(3.5649722247514824e-7).Within(1e-12);
                await Assert.That(curve.Knots[7]).IsEqualTo(.1405541579538373).Within(1e-12);
                await Assert.That(curve.Controls[0].X).IsEqualTo(lines[i]).Within(1e-10);
                await Assert.That(curve.Controls.All(p => p.X == curve.Controls[0].X)).IsTrue();
                await Assert.That(curve.Controls[0].Y).IsEqualTo(0);
                await Assert.That(curve.Controls[70].Y).IsEqualTo(3.13906997062658).Within(1e-10);
                await Assert.That(curve.Controls[160].Y).IsEqualTo(7.355598194276343).Within(1e-10);
                await Assert.That(curve.Controls[^1].Y).IsEqualTo(8.995414614430564).Within(1e-10);
            }
        }
        if (fixture == "step_tangent_coil_wire_scale1_002.stp")
        {
            // SmlibImportTrims and solidcore/topology/edgeuse/p3.rs::pick_seam_curve keep two distinct cubic traces.
            var seamRecord = record.Edges[seam[0].Edge!.Value];
            await Assert.That(measured.Stations).IsEqualTo(.00683370514973771).Within(1e-10);
            // The generated chart originally covered a different turn.
            // Measure both seated copies, carrying the first allowance forward.
            await Assert.That(measured.Accepted).IsEqualTo(2);
            await Assert.That(measured.AtFileAllowance).IsEqualTo(.007172214973723011).Within(1e-10);
            await Assert.That(measured.Target).IsEqualTo(.007213368244405521).Within(1e-10);
            await Assert.That(seamRecord.Tolerance).IsEqualTo(measured.Target).Within(1e-10);
            var sided = seam.OrderBy(use => ((SplineCurve2dRecord)use.ParameterCurve!).Controls[0].X).ToArray();
            await Assert.That(sided[0].IsReversed).IsTrue();
            await Assert.That(sided[1].IsReversed).IsFalse();
            var charts = sided.Select(use => (SplineCurve2dRecord)use.ParameterCurve!).ToArray();
            await Assert.That(charts[0].Controls.Max(point => point.X)).IsEqualTo(-3.1415705709558637).Within(1e-10);
            await Assert.That(charts[1].Controls.Min(point => point.X)).IsEqualTo(3.1415873298814185).Within(1e-10);
            for (var i = 0; i < charts.Length; i++)
            {
                var curve = charts[i];
                var u = i == 0 ? -Math.PI : Math.PI;
                await Assert.That(curve.Degree).IsEqualTo(3);
                await Assert.That(curve.Controls.Length).IsEqualTo(220);
                await Assert.That(curve.GetParameterDomain()).IsEqualTo(new TrimIntervalRecord(seamRecord.Start, seamRecord.End));
                await Assert.That(curve.Controls[0].X).IsEqualTo(u).Within(1e-12);
                await Assert.That(curve.Controls[^1].X).IsEqualTo(u).Within(1e-12);
                await Assert.That(curve.Controls[0].Y).IsEqualTo(3.693092554101784e-7).Within(1e-12);
                await Assert.That(curve.Controls[^1].Y).IsEqualTo(8.995415116344487).Within(1e-10);
                var firstLeaf = .1405541579538373;
                for (var split = 0; split < 9; split++)
                    await Assert.That(curve.Knots[4 + 3 * split]).IsEqualTo(Math.ScaleB(firstLeaf, split - 9)).Within(1e-12);
            }
        }
        var seamUses = kernel.GetRadialEdgeUses(new(seam[0].Edge!.Value)).ToArray();
        await Assert.That(seamUses.Length).IsEqualTo(2);
        await Assert.That(seamUses.All(use => use.Face.Index == wallIndex)).IsTrue();
        await Assert.That(seamUses.Count(use => use.IsUpper)).IsEqualTo(1);

        // Archived STEP provider allowances in the original four rim-edge clocks.
        var (firstStartTolerance, secondStartTolerance, firstCutTolerance, secondCutTolerance) = fixture switch
        {
            "step_tangent_coil_wire_scale1.stp" =>
                (0.007577810535902238, 0.007577810535741457, 0.007594477796794814, 0.008508322831146385),
            "step_tangent_coil_wire_scale0_998.stp" =>
                (0.010862652673434439, 0.010862652673204687, 0.010879319968325623, 0.011796059114352987),
            "step_tangent_coil_wire_scale1_002.stp" =>
                (0.0048244969854103325, 0.004824496908089938, 0.007307440244891609, 0.009741984001981787),
            _ => throw new InvalidOperationException($"No pinned rim allowances for {fixture}.")
        };
        foreach (var (sourceId, adjacentFace, expectedTolerance) in new (ulong Edge, int Face, double Tolerance)[]
                 {
                     (14, startIndex, firstStartTolerance), (15, startIndex, secondStartTolerance),
                     (56, cutIndex, firstCutTolerance), (108, cutIndex, secondCutTolerance),
                 })
        {
            var authored = reader.ReadEdge(sourceId);
            var use = wallLoop.Trims.Single(trim => trim.Edge is { } index && Matches(kernel.GetEdge(new(index)), authored));
            var edge = new BrepEdgeId(use.Edge!.Value);
            var adjacent = record.Loops[record.Faces[adjacentFace].Loops.Single()].Trims.Single(trim => trim.Edge == use.Edge);
            var rim = StepWindingLiftParityTests.SharedRim(kernel.GetEdge(edge), support, use,
                kernel.GetFace(new(adjacentFace)).NurbsForm, adjacent, SourceUncertaintyMillimeters);
            await Assert.That(rim.Stations).IsEqualTo(expectedTolerance).Within(1e-10);
            await Assert.That(record.Edges[edge.Index].Tolerance).IsEqualTo(rim.Target).Within(1e-10);
            var radial = kernel.GetRadialEdgeUses(edge).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            await Assert.That(radial.Count(occurrence => occurrence.Face.Index == wallIndex)).IsEqualTo(1);
            await Assert.That(radial.Count(occurrence => occurrence.Face.Index == adjacentFace)).IsEqualTo(1);
        }

        var wallCut = wallLoop.Trims.Single(use => use.Edge is { } index && Matches(kernel.GetEdge(new(index)), authoredCut));
        var cutPlane = cutLoop.Trims.Single(use => use.Edge == wallCut.Edge);
        var shell = record.Shells.Single(item => item.Faces.Length == 3);
        var wallSense = shell.Faces.Single(use => use.Face == wallIndex).IsReversed ^ wallCut.IsReversed;
        var cutSense = shell.Faces.Single(use => use.Face == cutIndex).IsReversed ^ cutPlane.IsReversed;
        await Assert.That(wallSense).IsNotEqualTo(cutSense);

        var spatial = kernel.GetEdge(new(wallCut.Edge!.Value));
        await Assert.That(spatial.Interval).IsEqualTo(authoredCut.Interval);
        var (wallCurve, wallDomain) = ReadTrim(wallCut, spatial.Interval);
        var (planeCurve, planeDomain) = ReadTrim(cutPlane, spatial.Interval);
        var wallFace = kernel.GetFace(new(wallIndex));
        var wallSurface = new PeriodicSplineSurface3d(wallFace.NurbsForm);
        var wallBox = wallFace.ModeledDomain ?? wallFace.NurbsForm.ActiveSurfaceBounds;
        var planeSurface = new BrepFaceSurface3d(kernel.GetFace(new(cutIndex)));
        var sameDirection = spatial.Curve.Evaluate(spatial.Interval.Min).OffsetFrom(authoredCut.Start.Point).Length <= GeometryTolerance;
        var worstSourceGap = 0d;
        var worstWallGap = 0d;
        var worstPlaneGap = 0d;
        for (var i = 0; i <= 512; i++)
        {
            var fraction = i / 512d;
            var side = i == 512 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var sourceFraction = sameDirection ? fraction : 1 - fraction;
            var sourceSide = sourceFraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var point = spatial.Curve.Evaluate(spatial.Interval.Evaluate(fraction), side);
            var sourcePoint = authoredCut.Curve.Evaluate(authoredCut.Interval.Evaluate(sourceFraction), sourceSide);
            var uv = wallCurve.Evaluate(wallDomain.Evaluate(fraction), side);
            var planeUv = planeCurve.Evaluate(planeDomain.Evaluate(fraction), side);
            if (!(wallBox.U.Min - GeometryTolerance <= uv.X && uv.X <= wallBox.U.Max + GeometryTolerance &&
                  wallBox.V.Min - GeometryTolerance <= uv.Y && uv.Y <= wallBox.V.Max + GeometryTolerance))
                throw new InvalidOperationException($"Wall trim point at station {i} lies outside the modeled chart.");
            worstSourceGap = Math.Max(worstSourceGap, point.OffsetFrom(sourcePoint).Length);
            worstWallGap = Math.Max(worstWallGap, point.OffsetFrom(wallSurface.Evaluate(uv.X, uv.Y)).Length);
            worstPlaneGap = Math.Max(worstPlaneGap, point.OffsetFrom(planeSurface.Evaluate(planeUv)).Length);
        }
        await Assert.That(worstSourceGap).IsLessThanOrEqualTo(GeometryTolerance);
        await Assert.That(worstPlaneGap).IsLessThanOrEqualTo(GeometryTolerance);
        // The correct-sheet residuals are about .00385, .00495 and .00397 mm in fixture order.
        // Each wall gap limit includes the pinned .001 mm interpolation allowance over the local fit.
        await Assert.That(worstWallGap).IsLessThanOrEqualTo(maximumWallGap);

        // Both ends of the horizontal cut stay inside the helix span. Across a symmetric tube section,
        // the cut's advance and retard cancel in the volume integral.
        var expected = Math.PI * .55 * .55 * double.Hypot(7.5, 1.125 / Math.Tau) * 8.995466109045587;
        var volume = BrepOperations.Measure(record).Volume;
        await Assert.That(Math.Abs(volume / expected - 1)).IsLessThan(.01);
        // Pinned coil_wire_volume_below midpoint integral on the unscaled tube for all three native cases.
        const double nativeVolume = 64.11753409784379;
        await Assert.That(Math.Abs(volume / nativeVolume - 1)).IsLessThan(.01);

        bool ContainsSeam(TrimRecord use) => use.Edge is { } index && Matches(kernel.GetEdge(new(index)), authoredSeam);

        static bool Matches(BrepEdge edge, StepEdgeCurve authored)
        {
            if (authored.Curve is Circle3d)
            {
                // The modeled quarter-arc chart replaces the circle's angles. Midpoints distinguish the two cap halves.
                var middle = edge.Curve.Evaluate(edge.Interval.Midpoint);
                var authoredMiddle = authored.Curve.Evaluate(authored.Interval.Midpoint);
                if (middle.OffsetFrom(authoredMiddle).Length > GeometryTolerance)
                    return false;
            }
            else if (edge.Interval != authored.Interval)
            {
                // Both cut arcs have the same unordered endpoints. Their intrinsic intervals identify the authored pieces.
                return false;
            }
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            var start = authored.Start.Point;
            var end = authored.End.Point;
            return a.OffsetFrom(start).Length <= GeometryTolerance && b.OffsetFrom(end).Length <= GeometryTolerance ||
                a.OffsetFrom(end).Length <= GeometryTolerance && b.OffsetFrom(start).Length <= GeometryTolerance;
        }

        static (ICurve2d Curve, ParameterInterval Range) ReadTrim(TrimRecord trim, ParameterInterval spatialRange)
        {
            var curve = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
            return (curve, trim.ParameterInterval is { } range ? new(range.Start, range.End) : spatialRange);
        }
    }
}
