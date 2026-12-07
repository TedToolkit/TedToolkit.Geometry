using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class BoundaryNetworkFaceChainTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_same_outward_plane_direction_when_chain_traversal_reverses(bool reverse)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(0, 0, 1, 1));
        var edge = new SurfaceBoundaryEdge(new LineSegment3d(default, new(1, 0, 0)), new(0, 1), reverse);
        var chain = new BoundaryNetworkFaceChain([new(edge, plane, plane.ActiveSurfaceBounds, AlongFaceLoop: !reverse)]);
        var tangent = new Vector3d(reverse ? -1 : 1, 0, 0);

        await Assert.That(chain.TryEvaluateFrame(new(.5, 0, 0), tangent, out var frame)).IsTrue();
        await Assert.That(frame.Normal).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(frame.Tangent).IsEqualTo(tangent);
        await Assert.That(frame.Outward).IsEqualTo(new Vector3d(0, -1, 0));
        await Assert.That(frame.SecondForm).IsEqualTo(default(SurfaceQuadraticForm));
        await Assert.That(chain.TryEvaluateFrame(new(.5, 0, 0), new(0, 0, 1), out _)).IsFalse();
    }

    [Test]
    public async Task Should_read_the_second_form_of_a_cylinder_in_the_chain_frame()
    {
        var wall = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3).GetFace(new(0)).Surface;
        var edge = new SurfaceBoundaryEdge(new LineSegment3d(new(2, 0, 0), new(2, 0, 3)), new(0, 1));
        var chain = new BoundaryNetworkFaceChain([new(edge, wall, wall.ActiveSurfaceBounds, AlongFaceLoop: true)]);

        await Assert.That(chain.TryEvaluateFrame(new(2, 0, 1.5), new(0, 0, 1), out var frame)).IsTrue();
        await Assert.That(frame.Normal.Subtract(new(1, 0, 0)).Length).IsLessThan(1e-10);
        await Assert.That(frame.Outward.Subtract(new(0, 1, 0)).Length).IsLessThan(1e-10);
        await Assert.That(frame.SecondForm.UU).IsEqualTo(0d).Within(1e-10);
        await Assert.That(frame.SecondForm.UV).IsEqualTo(0d).Within(1e-10);
        await Assert.That(frame.SecondForm.VV).IsEqualTo(-.5).Within(1e-10);
    }

    [Test]
    public async Task Should_take_derivatives_from_the_face_beside_the_nearest_edge()
    {
        var domain = new Bounds2d(0, 0, 1, 1);
        var horizontal = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(domain);
        var vertical = new PlanarSurface3d(new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)).CreatePatch(domain);
        var first = new SurfaceBoundaryEdge(new LineSegment3d(default, new(1, 0, 0)), new(0, 1));
        var second = new SurfaceBoundaryEdge(new LineSegment3d(new(1, 0, 0), new(1, 0, 1)), new(0, 1));
        var chain = new BoundaryNetworkFaceChain([new(first, horizontal, domain, true), new(second, vertical, domain, true)]);

        await Assert.That(chain.TryEvaluateFrame(new(1, 0, .6), new(0, 0, 1), out var frame)).IsTrue();
        await Assert.That(frame.Normal).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(frame.Outward).IsEqualTo(new Vector3d(0, 1, 0));
    }

    [Test]
    [Arguments(1d)]
    [Arguments(1.5d)]
    public async Task Should_fit_the_natural_cross_boundary_tangent_at_the_requested_strength(double strength)
    {
        var start = StartWithTangent(strength);
        var far = BoundaryNetworkCurve.FromPoints([new(0, 2, 1), new(2, 2, 1)]);
        var fit = BSplineSurface.CreateBoundaryNetworkSurface([start, far], [], 1e-6, 1e-5);
        var derivative = fit.Surface.EvaluateJet(.37, 0).DerivativeV;
        var scaled = strength * Math.Sqrt(5);
        var middle = new Point3d(1, scaled / 2 + (2 - scaled) / 4, .25);

        await Assert.That(derivative.Subtract(new(0, scaled, 0)).Length).IsLessThan(1e-9);
        await Assert.That(fit.Surface.Evaluate(.5, .5).OffsetFrom(middle).Length).IsLessThan(1e-9);
        await Assert.That(fit.Surface.Evaluate(.5, 1).OffsetFrom(new(1, 2, 1)).Length).IsLessThanOrEqualTo(fit.DeviationBound);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_refuse_a_folded_strength_and_an_interior_tangent_condition()
    {
        var start = StartWithTangent(2.5);
        var far = BoundaryNetworkCurve.FromPoints([new(0, 2, 0), new(2, 2, 0)]);
        var nearer = BoundaryNetworkCurve.FromPoints([new(0, -1, 0), new(2, -1, 0)]);
        var fold = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface([start, far], [], 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;
        var interior = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface([nearer, start, far], [], 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;

        await Assert.That(fold.Reason).IsEqualTo(GordonNetworkFailure.StrengthRegularity);
        await Assert.That(interior.Reason).IsEqualTo(GordonNetworkFailure.ConditionPlacement);
    }

    [Test]
    public async Task Should_exchange_the_adjacent_face_chain_and_build_the_same_portable_g1_loft()
    {
        var domain = new Bounds2d(0, -1, 2, 0);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(domain);
        var edge = CurveConverter.ToRecord(new LineSegment3d(default, new(2, 0, 0)));
        var adjacent = new BoundaryNetworkFaceEdgeRecord(new(edge, new(0, 1)), (SplineSurfaceRecord)SurfaceConverter.ToRecord(plane),
            new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y), AlongFaceLoop: false);
        BoundaryNetworkCurveRecord[] authored = [new BoundaryNetworkCurveRecord.TangentChain([adjacent], .75),
            new BoundaryNetworkCurveRecord.Points([new(0, 2, 1), new(2, 2, 1)])];
        var loaded = JsonSerializer.Deserialize<BoundaryNetworkCurveRecord[]>(JsonSerializer.Serialize(authored))!;
        var result = SurfaceOperations.CreateBoundaryNetworkSurface(loaded, [], 1e-6, 1e-5);
        var surface = (BSplineSurface)SurfaceConverter.ToKernel(result.Surface);
        var derivative = surface.EvaluateJet(.4, 0).DerivativeV;

        await Assert.That(loaded[0]).IsTypeOf<BoundaryNetworkCurveRecord.TangentChain>();
        await Assert.That(derivative.Subtract(new(0, .75 * Math.Sqrt(5), 0)).Length).IsLessThan(1e-9);
        await Assert.That(result.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    [Arguments(true, false)]
    [Arguments(false, true)]
    public async Task Should_fit_the_cylinders_cross_boundary_normal_curvature(bool alongU, bool atEnd)
    {
        var wall = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3).GetFace(new(0)).Surface;
        var edge = new SurfaceBoundaryEdge(new LineSegment3d(new(2, 0, 0), new(2, 0, 3)), new(0, 1));
        var faces = new BoundaryNetworkFaceChain([new(edge, wall, wall.ActiveSurfaceBounds, AlongFaceLoop: true)]);
        var boundary = BoundaryNetworkCurve.FromChain([edge]).WithCurvatureContinuity(faces);
        var far = BoundaryNetworkCurve.FromPoints([new(3, 2, 0), new(3, 2, 3)]);
        BoundaryNetworkCurve[] family = atEnd ? [far, boundary] : [boundary, far];
        var fit = BSplineSurface.CreateBoundaryNetworkSurface(alongU ? family : [], alongU ? [] : family, 1e-6, 1e-5);
        var endSite = atEnd ? 1d : 0d;
        var endSide = atEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
        var jet = alongU ? fit.Surface.EvaluateJet(.4, endSite, SplineKnotSide.Right, endSide)
            : fit.Surface.EvaluateJet(endSite, .4, endSide, SplineKnotSide.Right);
        var first = alongU ? jet.DerivativeV : jet.DerivativeU;
        var second = alongU ? jet.DerivativeVV : jet.DerivativeUU;
        var farPoint = alongU ? fit.Surface.Evaluate(.5, 1 - endSite) : fit.Surface.Evaluate(1 - endSite, .5);
        const double middle = .5;
        var speed = Math.Sqrt(5);
        var expectedMiddle = new Point3d(2 - 1.25 * middle * middle + 2.25 * middle * middle * middle,
            speed * middle + (2 - speed) * middle * middle * middle, 1.5);

        await Assert.That(first.Subtract(new(0, atEnd ? -speed : speed, 0)).Length).IsLessThan(1e-9);
        await Assert.That(second.Subtract(new(-2.5, 0, 0)).Length).IsLessThan(1e-8);
        await Assert.That(second.Dot(new(1, 0, 0)) / first.Dot(first)).IsEqualTo(-.5).Within(1e-9);
        await Assert.That(fit.Surface.Evaluate(middle, middle).OffsetFrom(expectedMiddle).Length).IsLessThan(1e-9);
        await Assert.That(farPoint.OffsetFrom(new(3, 2, 1.5)).Length).IsLessThanOrEqualTo(fit.DeviationBound);
    }

    [Test]
    public async Task Should_exchange_curvature_conditions_at_both_ends_of_a_loft()
    {
        BoundaryNetworkCurveRecord[] authored = [ReadPlaneSide(0, true), ReadPlaneSide(2, false)];
        var loaded = JsonSerializer.Deserialize<BoundaryNetworkCurveRecord[]>(JsonSerializer.Serialize(authored))!;
        var result = SurfaceOperations.CreateBoundaryNetworkSurface(loaded, [], 1e-6, 1e-5);
        var surface = (BSplineSurface)SurfaceConverter.ToKernel(result.Surface);
        var start = surface.EvaluateJet(.4, 0);
        var end = surface.EvaluateJet(.4, 1, SplineKnotSide.Right, SplineKnotSide.Left);

        await Assert.That(loaded[0]).IsTypeOf<BoundaryNetworkCurveRecord.CurvatureChain>();
        await Assert.That(loaded[1]).IsTypeOf<BoundaryNetworkCurveRecord.CurvatureChain>();
        await Assert.That(start.DerivativeV.Subtract(new(0, 2, 0)).Length).IsLessThan(1e-9);
        await Assert.That(end.DerivativeV.Subtract(new(0, 2, 0)).Length).IsLessThan(1e-9);
        await Assert.That(start.DerivativeVV.Length).IsLessThan(1e-8);
        await Assert.That(end.DerivativeVV.Length).IsLessThan(1e-8);
        await Assert.That(result.DeviationBound).IsLessThanOrEqualTo(1e-5);

        static BoundaryNetworkCurveRecord ReadPlaneSide(double y, bool isStart)
        {
            var domain = isStart ? new Bounds2d(0, y - 1, 2, y) : new Bounds2d(0, y, 2, y + 1);
            var support = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(domain);
            var edge = CurveConverter.ToRecord(new LineSegment3d(new(0, y, 0), new(2, y, 0)));
            var adjacent = new BoundaryNetworkFaceEdgeRecord(new(edge, new(0, 1)), (SplineSurfaceRecord)SurfaceConverter.ToRecord(support),
                new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y), AlongFaceLoop: !isStart);
            return new BoundaryNetworkCurveRecord.CurvatureChain([adjacent]);
        }
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_preserve_transverse_curves_while_correcting_the_tangent_between_them(bool alongU)
    {
        var start = StartWithTangent(1);
        var far = FromSpline(BSplineCurve.FromControlNet(2, [new(0, 2, 1), new(1, 4, 1), new(2, 2, 1)], [0, 0, 0, 1, 1, 1]));
        var left = TangentTransversal(0, 0);
        var right = TangentTransversal(2, 0);
        BoundaryNetworkCurve[] sections = [start, far];
        BoundaryNetworkCurve[] transverse = [FromSpline(left), FromSpline(right)];
        var fit = alongU ? BSplineSurface.CreateBoundaryNetworkSurface(sections, transverse, 1e-6, 1e-5)
            : BSplineSurface.CreateBoundaryNetworkSurface(transverse, sections, 1e-6, 1e-5);
        var midJet = alongU ? fit.Surface.EvaluateJet(.5, 0).DerivativeV : fit.Surface.EvaluateJet(0, .5).DerivativeU;
        var expected = 2 + Math.Sqrt(10) - Math.Sqrt(5);

        await Assert.That(midJet.Subtract(new(0, expected, 0)).Length).IsLessThan(1e-8);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
        for (var i = 0; i <= 4; i++)
        {
            var t = i * .25;
            var atLeft = alongU ? fit.Surface.Evaluate(0, t) : fit.Surface.Evaluate(t, 0);
            var atRight = alongU ? fit.Surface.Evaluate(1, t) : fit.Surface.Evaluate(t, 1);
            await Assert.That(atLeft.OffsetFrom(left.Evaluate(t)).Length).IsLessThanOrEqualTo(fit.DeviationBound);
            await Assert.That(atRight.OffsetFrom(right.Evaluate(t)).Length).IsLessThanOrEqualTo(fit.DeviationBound);
        }
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_identify_the_transversal_that_leaves_the_face_tangent_plane(bool conditionedAlongU)
    {
        BoundaryNetworkCurve[] sections = [StartWithTangent(1), BoundaryNetworkCurve.FromPoints([new(0, 2, 1), new(2, 2, 1)])];
        BoundaryNetworkCurve[] transversals = [FromSpline(TangentTransversal(2, 0)), FromSpline(TangentTransversal(0, .2))];
        var u = conditionedAlongU ? sections : transversals;
        var v = conditionedAlongU ? transversals : sections;
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(u, v, 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;

        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.BoundaryTangency);
        await Assert.That(error.Message).IsEqualTo("The loft's tangent field could not be verified against the adjacent face.");
        await Assert.That(error.UCurveIndex.GetValueOrDefault(-1)).IsEqualTo(conditionedAlongU ? 0 : 1);
        await Assert.That(error.VCurveIndex.GetValueOrDefault(-1)).IsEqualTo(conditionedAlongU ? 1 : 0);
        await Assert.That(error.BoundaryCreaseAngleDegrees.HasValue).IsFalse();
        await Assert.That(error.BoundaryCurvature.HasValue).IsFalse();
        await Assert.That(error.BoundaryCrossing.HasValue).IsTrue();
        var diagnostic = error.BoundaryCrossing.GetValueOrDefault();
        await Assert.That(diagnostic.Failure).IsEqualTo(GordonBoundaryCrossingFailure.LeavesFace);
        await Assert.That(diagnostic.ConditionedFamily).IsEqualTo(conditionedAlongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V);
        await Assert.That(diagnostic.Continuity.GetValueOrDefault()).IsEqualTo(SurfaceContinuityLevel.G1);
        // The cubic leaves the plane along (0, 2, .6), so its plane angle is arctan(.3).
        await Assert.That(diagnostic.AngleDegrees.GetValueOrDefault()).IsEqualTo(16.69924423399362).Within(1e-10);
    }

    /// <summary>Reports the angle between the two conditioned faces before classifying either crossing tangent.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_the_creased_corner_before_the_crossing_tangent(bool transpose)
    {
        var (sin, cos) = double.SinCos(double.DegreesToRadians(5));
        var domain = new Bounds2d(-1, 0, 1, 2);
        var tilted = new PlanarSurface3d(default, new(cos, 0, sin), new(0, 1, 0)).CreatePatch(domain);
        var westEdge = new SurfaceBoundaryEdge(new LineSegment3d(default, new(0, 2, 0)), new(0, 1));
        var westFace = new BoundaryNetworkFaceChain([new(westEdge, tilted, domain, AlongFaceLoop: true)]);
        var west = BoundaryNetworkCurve.FromChain([westEdge]).WithTangentContinuity(westFace);
        BoundaryNetworkCurve[] u = [StartWithTangent(1), BoundaryNetworkCurve.FromPoints([new(2, 2, 0), new(0, 2, 0)])];
        BoundaryNetworkCurve[] v = [BoundaryNetworkCurve.FromPoints([new(2, 2, 0), new(2, 0, 0)]), west];
        var error = (await Assert.That(() => transpose
                ? BSplineSurface.CreateBoundaryNetworkSurface(v, u, 1e-6, 1e-5)
                : BSplineSurface.CreateBoundaryNetworkSurface(u, v, 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;

        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.BoundaryTangency);
        await Assert.That(error.Message).IsEqualTo("The loft's tangent field could not be verified against the adjacent face.");
        await Assert.That(error.UCurveIndex.GetValueOrDefault(-1)).IsEqualTo(transpose ? 1 : 0);
        await Assert.That(error.VCurveIndex.GetValueOrDefault(-1)).IsEqualTo(transpose ? 0 : 1);
        await Assert.That(error.BoundaryCrossing.HasValue).IsFalse();
        await Assert.That(error.BoundaryCreaseAngleDegrees.HasValue).IsTrue();
        await Assert.That(error.BoundaryCreaseAngleDegrees.GetValueOrDefault()).IsEqualTo(5d).Within(1e-10);
    }

    [Test]
    public async Task Should_carry_a_single_transversals_end_tangent_into_the_conditioned_loft()
    {
        var far = BoundaryNetworkCurve.FromPoints([new(0, 2, 1), new(2, 2, 1)]);
        var cross = FromSpline(TangentTransversal(1, 0));
        var fit = BSplineSurface.CreateBoundaryNetworkSurface([StartWithTangent(1.5), far], [cross], 1e-6, 1e-5);

        await Assert.That(fit.ParametersU[0]).IsEqualTo(.5).Within(1e-9);
        await Assert.That(fit.Surface.EvaluateJet(.25, 0).DerivativeV.Subtract(new(0, 3, 0)).Length).IsLessThan(1e-8);
        await Assert.That(fit.Surface.Evaluate(.5, 1).OffsetFrom(new(1, 2, 1)).Length).IsLessThanOrEqualTo(fit.DeviationBound);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    [Arguments(true, false)]
    [Arguments(false, true)]
    public async Task Should_fit_a_lone_conditioned_edge_between_its_guides(bool edgeAlongU, bool withCurvature)
    {
        BoundaryNetworkCurve[] edge = [PlaneCondition(0, 1, atStart: true, withCurvature)];
        BoundaryNetworkCurve[] guides = [FromSpline(LoneEdgeGuide(0)), FromSpline(LoneEdgeGuide(2).Reverse())];
        var fit = edgeAlongU ? BSplineSurface.CreateBoundaryNetworkSurface(edge, guides, 1e-6, 1e-5) :
            BSplineSurface.CreateBoundaryNetworkSurface(guides, edge, 1e-6, 1e-5);
        var onEdge = edgeAlongU ? fit.Surface.EvaluateJet(.5, 0) : fit.Surface.EvaluateJet(0, .5);
        var derivative = edgeAlongU ? onEdge.DerivativeV : onEdge.DerivativeU;
        var second = edgeAlongU ? onEdge.DerivativeVV : onEdge.DerivativeUU;
        var edgeSites = edgeAlongU ? fit.ParametersV : fit.ParametersU;

        await Assert.That(edgeSites.Length).IsEqualTo(1);
        await Assert.That(edgeSites[0]).IsEqualTo(0);
        await Assert.That(derivative.Subtract(new(0, 2, 0)).Length).IsLessThan(1e-9);
        await Assert.That(second.Length).IsLessThan(1e-8);
        await Assert.That(fit.Surface.Evaluate(.5, .5).OffsetFrom(new(1, 1, .125)).Length).IsLessThan(1e-9);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_extend_a_lone_conditioned_edge_along_one_guide()
    {
        var fit = BSplineSurface.CreateBoundaryNetworkSurface([StartWithTangent(1)], [FromSpline(LoneEdgeGuide(1))], 1e-6, 1e-5);

        await Assert.That(fit.ParametersU[0]).IsEqualTo(.5).Within(1e-9);
        await Assert.That(fit.Surface.Evaluate(.25, .5).OffsetFrom(new(.5, 1, .125)).Length).IsLessThan(1e-9);
        await Assert.That(fit.Surface.Evaluate(.5, 1).OffsetFrom(new(1, 2, 1)).Length).IsLessThanOrEqualTo(fit.DeviationBound);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_round_trip_a_lone_conditioned_edge_and_guide_through_operations()
    {
        var bounds = new Bounds2d(0, -1, 2, 0);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(bounds);
        var edge = CurveConverter.ToRecord(new LineSegment3d(default, new(2, 0, 0)));
        var side = new BoundaryNetworkFaceEdgeRecord(new(edge, new(0, 1)), (SplineSurfaceRecord)SurfaceConverter.ToRecord(plane),
            new(0, -1, 2, 0), AlongFaceLoop: false);
        BoundaryNetworkCurveRecord[][] authored = [[new BoundaryNetworkCurveRecord.TangentChain([side])],
            [new BoundaryNetworkCurveRecord.Chain([new(CurveConverter.ToRecord(LoneEdgeGuide(1)), new(0, 1))])]];
        var loaded = JsonSerializer.Deserialize<BoundaryNetworkCurveRecord[][]>(JsonSerializer.Serialize(authored))!;
        var result = SurfaceOperations.CreateBoundaryNetworkSurface(loaded[0], loaded[1], 1e-6, 1e-5);
        var surface = SurfaceConverter.ToKernel(result.Surface);

        await Assert.That(surface.Evaluate(.25, .5).OffsetFrom(new(.5, 1, .125)).Length).IsLessThan(1e-9);
        await Assert.That(result.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_refuse_a_guide_that_meets_the_lone_conditioned_edge_partway_along()
    {
        var guide = BoundaryNetworkCurve.FromPoints([new(1, -1, 0), new(1, 1, 0)]);
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface([StartWithTangent(1)], [guide], 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;

        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.TransversalMustStartOnBoundary);
        await Assert.That(error.VCurveIndex.GetValueOrDefault(-1)).IsEqualTo(0);
    }

    [Test]
    [Arguments(1d)]
    [Arguments(1.5d)]
    public async Task Should_agree_with_transverse_curvature_or_report_the_incompatible_curve(double strength)
    {
        var wall = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3).GetFace(new(0)).Surface;
        var edge = new SurfaceBoundaryEdge(new LineSegment3d(new(2, 0, 0), new(2, 0, 3)), new(0, 1));
        var faces = new BoundaryNetworkFaceChain([new(edge, wall, wall.ActiveSurfaceBounds, AlongFaceLoop: true)]);
        var boundary = BoundaryNetworkCurve.FromChain([edge]).WithCurvatureContinuity(faces, strength);
        var far = BoundaryNetworkCurve.FromPoints([new(3, 2, 0), new(3, 2, 3)]);
        var left = CylinderTransversal(0, -2.5);
        var right = CylinderTransversal(3, -2.5);
        var fit = BSplineSurface.CreateBoundaryNetworkSurface([boundary, far], [FromSpline(left), FromSpline(right)], 1e-6, 1e-5);
        var jet = fit.Surface.EvaluateJet(.4, 0);

        await Assert.That(jet.DerivativeVV.Subtract(new(-2.5 * strength * strength, -4 * (strength - 1) * Math.Sqrt(5), 0)).Length)
            .IsLessThan(1e-8);
        await Assert.That(jet.DerivativeV.Subtract(new(0, strength * Math.Sqrt(5), 0)).Length).IsLessThan(1e-9);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
        var incompatible = FromSpline(CylinderTransversal(3, 0));
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface([boundary, far], [FromSpline(left), incompatible], 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;
        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.BoundaryCurvature);
        await Assert.That(error.VCurveIndex.GetValueOrDefault(-1)).IsEqualTo(1);
    }

    [Test]
    public async Task Should_exchange_a_crossed_curvature_condition_and_keep_the_transverse_acceleration()
    {
        BoundaryNetworkCurveRecord[][] authored = [
            [CylinderCurvatureRecord(1), new BoundaryNetworkCurveRecord.Points([new(3, 2, 0), new(3, 2, 3)])],
            [AsBoundaryRecord(CylinderTransversal(0, -2.5, 1)), AsBoundaryRecord(CylinderTransversal(3, -2.5, 3))],
        ];
        var loaded = JsonSerializer.Deserialize<BoundaryNetworkCurveRecord[][]>(JsonSerializer.Serialize(authored))!;
        var result = SurfaceOperations.CreateBoundaryNetworkSurface(loaded[0], loaded[1], 1e-6, 1e-5);
        var surface = (BSplineSurface)SurfaceConverter.ToKernel(result.Surface);
        var jet = surface.EvaluateJet(.4, 0);

        await Assert.That(loaded[0][0]).IsTypeOf<BoundaryNetworkCurveRecord.CurvatureChain>();
        await Assert.That(jet.DerivativeVV.Subtract(new(-2.5, 1.8, 0)).Length).IsLessThan(1e-8);
        await Assert.That(jet.DerivativeV.Subtract(new(0, Math.Sqrt(5), 0)).Length).IsLessThan(1e-9);
        await Assert.That(result.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    /// <summary>Reports the signed G2 mismatch in the authored indices and at unit tangent strength.</summary>
    [Test]
    [Arguments(1d, false)]
    [Arguments(1.5d, false)]
    [Arguments(1d, true)]
    [Arguments(1.5d, true)]
    public async Task Should_report_the_measured_input_curvature_after_portable_exchange(double strength, bool transpose)
    {
        BoundaryNetworkCurveRecord[] sections =
            [new BoundaryNetworkCurveRecord.Points([new(3, 2, 0), new(3, 2, 3)]), CylinderCurvatureRecord(strength)];
        BoundaryNetworkCurveRecord[] transversals =
            [AsBoundaryRecord(CylinderTransversal(3, -1.25)), AsBoundaryRecord(CylinderTransversal(0, -2.5))];
        BoundaryNetworkCurveRecord[][] authored = transpose ? [transversals, sections] : [sections, transversals];
        var loaded = JsonSerializer.Deserialize<BoundaryNetworkCurveRecord[][]>(JsonSerializer.Serialize(authored))!;
        var error = (await Assert.That(() => SurfaceOperations.CreateBoundaryNetworkSurface(loaded[0], loaded[1], 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;

        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.BoundaryCurvature);
        await Assert.That(error.Message).IsEqualTo("The loft's normal curvature could not be verified against the adjacent face.");
        await Assert.That(error.UCurveIndex.GetValueOrDefault(-1)).IsEqualTo(transpose ? 0 : 1);
        await Assert.That(error.VCurveIndex.GetValueOrDefault(-1)).IsEqualTo(transpose ? 1 : 0);
        await Assert.That(error.BoundaryCrossing.HasValue).IsFalse();
        await Assert.That(error.BoundaryCurvature.HasValue).IsTrue();
        var detail = error.BoundaryCurvature.GetValueOrDefault();
        await Assert.That(detail.ConditionedFamily).IsEqualTo(transpose ? SurfaceParameterAxis.V : SurfaceParameterAxis.U);
        // The placed cubic's normal acceleration is -1.25 at squared speed 5. The cylinder has radius 2.
        await Assert.That(detail.Observed).IsEqualTo(-.25).Within(1e-10);
        await Assert.That(detail.Expected).IsEqualTo(-.5).Within(1e-10);
    }

    /// <summary>Compares curvature against the current tangent when crossing placement adds an axial slope.</summary>
    [Test]
    [Arguments(1d, -128d / 257d)]
    [Arguments(.125d, -.4d)]
    public async Task Should_use_the_current_curvature_direction_when_a_crossing_is_displaced(double strength, double expected)
    {
        BoundaryNetworkCurveRecord[] sections =
            [CylinderCurvatureRecord(strength), new BoundaryNetworkCurveRecord.Points([new(2, 1, .125), new(2, 1, 2.875)])];
        BoundaryNetworkCurveRecord[] transversals =
        [
            new BoundaryNetworkCurveRecord.Points([new(2, 0, 0), new(2, 1, 0)]),
            new BoundaryNetworkCurveRecord.Points([new(2, 0, 3), new(2, 1, 3)]),
        ];
        var error = (await Assert.That(() => SurfaceOperations.CreateBoundaryNetworkSurface(sections, transversals, .13, .2))
            .Throws<GordonNetworkException>())!;

        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.BoundaryCurvature);
        await Assert.That(error.UCurveIndex.GetValueOrDefault(-1)).IsEqualTo(0);
        await Assert.That(error.VCurveIndex.GetValueOrDefault(-1)).IsEqualTo(0);
        await Assert.That(error.BoundaryCurvature.HasValue).IsTrue();
        var detail = error.BoundaryCurvature.GetValueOrDefault();
        // The far midpoint adds an axial slope of 1/16. Only the circumferential component has curvature.
        await Assert.That(detail.Observed).IsEqualTo(0d).Within(1e-10);
        await Assert.That(detail.Expected).IsEqualTo(expected).Within(1e-10);
    }

    [Test]
    [Arguments(.5d)]
    [Arguments(1.5d)]
    public async Task Should_scale_the_transverse_speed_without_moving_the_crossing_curves(double strength)
    {
        var start = StartWithTangent(strength);
        var far = BoundaryNetworkCurve.FromPoints([new(0, 2, 0), new(2, 2, 0)]);
        var left = BoundaryNetworkCurve.FromPoints([default, new(0, 2, 0)]);
        var right = BoundaryNetworkCurve.FromPoints([new(2, 0, 0), new(2, 2, 0)]);
        var fit = BSplineSurface.CreateBoundaryNetworkSurface([start, far], [left, right], 1e-6, 1e-5);
        const double v = .25;
        var distance = 2 * (v + (strength - 1) * v * (1 - v) * (1 - v));

        await Assert.That(fit.Surface.EvaluateJet(.5, 0).DerivativeV.Subtract(new(0, 2 * strength, 0)).Length).IsLessThan(1e-9);
        await Assert.That(fit.Surface.Evaluate(.5, v).OffsetFrom(new(1, distance, 0)).Length).IsLessThan(1e-9);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_change_the_end_speed_across_an_existing_transversal_span_break()
    {
        var middle = BoundaryNetworkCurve.FromPoints([new(0, 1, 0), new(2, 1, 0)]);
        var far = BoundaryNetworkCurve.FromPoints([new(0, 3, 0), new(2, 3, 0)]);
        var left = BoundaryNetworkCurve.FromChain([
            new(new LineSegment3d(default, new(0, .4, 0)), new(0, 1)),
            new(new LineSegment3d(new(0, .4, 0), new(0, 3, 0)), new(0, 1)),
        ]);
        var right = BoundaryNetworkCurve.FromPoints([new(2, 0, 0), new(2, 3, 0)]);
        var fit = BSplineSurface.CreateBoundaryNetworkSurface([StartWithTangent(1.5), middle, far], [left, right], 1e-6, 1e-5);
        const double s = .5;
        var distance = s + .5 * s * (1 - s) * (1 - s) * (1 - s);
        var join = fit.Surface.EvaluateJet(.5, 1d / 3);

        await Assert.That(fit.Surface.Evaluate(.5, s / 3).OffsetFrom(new(1, distance, 0)).Length).IsLessThan(1e-9);
        await Assert.That(join.DerivativeV.Subtract(new(0, 3, 0)).Length).IsLessThan(1e-8);
        await Assert.That(join.DerivativeVV.Length).IsLessThan(1e-7);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_refuse_a_stationary_midline_but_keep_the_speed_from_a_near_crossing_shift()
    {
        var start = PlaneCondition(0, 3, atStart: true);
        var end = PlaneCondition(10, 3, atStart: false);
        var exact = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface([start, end], Transversals(0), 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;
        var moved = BSplineSurface.CreateBoundaryNetworkSurface([start, end], Transversals(.008), .01, .005);
        var midline = moved.Surface.EvaluateJet(.5, .5);

        await Assert.That(exact.Reason).IsEqualTo(GordonNetworkFailure.StrengthRegularity);
        await Assert.That(midline.DerivativeV.Subtract(new(0, .008, 0)).Length).IsLessThan(1e-9);
        await Assert.That(moved.DeviationBound).IsGreaterThanOrEqualTo(.004);
        await Assert.That(moved.DeviationBound).IsLessThan(.005);

        static BoundaryNetworkCurve[] Transversals(double offset) =>
            [BoundaryNetworkCurve.FromPoints([new(0, offset, 0), new(0, 10 - offset, 0)]),
                BoundaryNetworkCurve.FromPoints([new(2, offset, 0), new(2, 10 - offset, 0)])];
    }

    [Test]
    public async Task Should_fit_both_directions_when_the_corner_jets_agree()
    {
        BoundaryNetworkCurve[] u = [PlaneCondition(0, 1.5, atStart: true), PlaneCondition(2, .75, atStart: false)];
        BoundaryNetworkCurve[] v = [VerticalPlaneCondition(0, .5, atStart: true, withCurvature: false),
            VerticalPlaneCondition(2, 1, atStart: false, withCurvature: false)];
        var fit = BSplineSurface.CreateBoundaryNetworkSurface(u, v, 1e-6, 1e-5);
        var left = fit.Surface.EvaluateJet(0, .4);
        var bottom = fit.Surface.EvaluateJet(.4, 0);
        var middle = fit.Surface.Evaluate(.5, .5);

        await Assert.That(left.DerivativeU.Subtract(new(1, 0, 0)).Length).IsLessThan(1e-9);
        await Assert.That(left.DerivativeUU.Subtract(new(4, 0, 0)).Length).IsLessThan(1e-8);
        await Assert.That(bottom.DerivativeV.Subtract(new(0, 3, 0)).Length).IsLessThan(1e-9);
        await Assert.That(middle.OffsetFrom(new(.875, 1.1875, 0)).Length).IsLessThan(1e-9);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_use_gregory_weights_when_the_corner_derivative_fields_require_different_twists()
    {
        BoundaryNetworkCurve[] u = [PlaneCondition(0, 1, atStart: true), BoundaryNetworkCurve.FromPoints([new(0, 2, 0), new(3, 2, 0)])];
        BoundaryNetworkCurve[] v = [VerticalPlaneCondition(0, 1, atStart: true, withCurvature: false),
            BoundaryNetworkCurve.FromPoints([new(2, 0, 0), new(3, 2, 0)])];
        var fit = BSplineSurface.CreateBoundaryNetworkSurface(u, v, 1e-6, 1e-5);
        var bottom = fit.Surface.EvaluateJet(.5, 0);
        var left = fit.Surface.EvaluateJet(0, .5);
        var natural = Math.Sqrt(4.25) + .5 * (2 - Math.Sqrt(5));
        var interior = new Point3d(1.25, 1 + (natural - 2) * .125, 0);

        await Assert.That(bottom.DerivativeV.Subtract(new(.5, natural, 0)).Length).IsLessThan(1e-4);
        await Assert.That(left.DerivativeU.Subtract(new(2.5, 0, 0)).Length).IsLessThan(1e-4);
        await Assert.That(fit.Surface.Evaluate(.5, .5).OffsetFrom(interior).Length).IsLessThan(1e-5);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_preserve_tangent_fields_at_two_weighted_corners()
    {
        var domain = new Bounds2d(-1, -1, 4, 3);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(domain);
        BoundaryNetworkCurve[] u = [TangentSide(default, new(2, 0, 0), alongFaceLoop: false),
            TangentSide(new(0, 2, 0), new(3, 2, 0), alongFaceLoop: true)];
        BoundaryNetworkCurve[] v = [TangentSide(default, new(0, 2, 0), alongFaceLoop: true),
            BoundaryNetworkCurve.FromPoints([new(2, 0, 0), new(3, 2, 0)])];
        var result = BSplineSurface.CreateBoundaryNetworkSurface(u, v, 1e-6, 1e-5);
        var first = result.Surface.EvaluateJet(.5, 0);
        var last = result.Surface.EvaluateJet(.5, 1, SplineKnotSide.Right, SplineKnotSide.Left);
        var side = result.Surface.EvaluateJet(0, .5);
        var across = Math.Sqrt(4.25) + .5 * (2 - Math.Sqrt(5));

        await Assert.That(first.DerivativeV.Subtract(new(.5, across, 0)).Length).IsLessThan(1e-4);
        await Assert.That(last.DerivativeV.Subtract(new(.5, across, 0)).Length).IsLessThan(1e-4);
        await Assert.That(side.DerivativeU.Subtract(new(2.5, 0, 0)).Length).IsLessThan(1e-4);
        await Assert.That(result.DeviationBound).IsLessThanOrEqualTo(1e-5);

        BoundaryNetworkCurve TangentSide(Point3d start, Point3d end, bool alongFaceLoop)
        {
            var edge = new SurfaceBoundaryEdge(new LineSegment3d(start, end), new(0, 1));
            return BoundaryNetworkCurve.FromChain([edge]).WithTangentContinuity(new BoundaryNetworkFaceChain([
                new(edge, plane, domain, alongFaceLoop),
            ]));
        }
    }

    [Test]
    public async Task Should_refuse_curvature_when_both_boundary_directions_are_conditioned()
    {
        BoundaryNetworkCurve[] u = [PlaneCondition(0, 1, atStart: true), BoundaryNetworkCurve.FromPoints([new(0, 2, 0), new(2, 2, 0)])];
        BoundaryNetworkCurve[] v = [VerticalPlaneCondition(0, 1, atStart: true, withCurvature: true),
            BoundaryNetworkCurve.FromPoints([new(2, 0, 0), new(2, 2, 0)])];
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(u, v, 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;

        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.CrossedCurvature);
        await Assert.That(error.VCurveIndex.GetValueOrDefault(-1)).IsEqualTo(0);
    }

    private static BoundaryNetworkCurve FromSpline(BSplineCurve curve) => BoundaryNetworkCurve.FromChain([new(curve, new(0, 1))]);

    private static BoundaryNetworkCurveRecord AsBoundaryRecord(BSplineCurve curve) =>
        new BoundaryNetworkCurveRecord.Chain([new(CurveConverter.ToRecord(curve), new(0, 1))]);

    private static BoundaryNetworkCurveRecord.CurvatureChain CylinderCurvatureRecord(double strength)
    {
        var wall = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3).GetFace(new(0)).Surface;
        var bounds = wall.ActiveSurfaceBounds;
        var edge = CurveConverter.ToRecord(new LineSegment3d(new(2, 0, 0), new(2, 0, 3)));
        var face = new BoundaryNetworkFaceEdgeRecord(new(edge, new(0, 1)), (SplineSurfaceRecord)SurfaceConverter.ToRecord(wall),
            new(bounds.Min.X, bounds.Min.Y, bounds.Max.X, bounds.Max.Y), AlongFaceLoop: true);
        return new([face], strength);
    }

    private static BSplineCurve TangentTransversal(double x, double verticalLean) =>
        BSplineCurve.FromControlNet(3, [new(x, 0, 0), new(x, 2d / 3, verticalLean), new(x, 4d / 3, .25), new(x, 2, 1)],
            [0, 0, 0, 0, 1, 1, 1, 1]);

    private static BSplineCurve LoneEdgeGuide(double x) =>
        BSplineCurve.FromControlNet(3, [new(x, 0, 0), new(x, 2d / 3, 0), new(x, 4d / 3, 0), new(x, 2, 1)],
            [0, 0, 0, 0, 1, 1, 1, 1]);

    private static BSplineCurve CylinderTransversal(double z, double secondX, double secondY = 0)
    {
        var step = Math.Sqrt(5) / 3;
        return BSplineCurve.FromControlNet(3,
            [new(2, 0, z), new(2, step, z), new(2 + secondX / 6, 2 * step + secondY / 6, z), new(3, 2, z)], [0, 0, 0, 0, 1, 1, 1, 1]);
    }

    private static BoundaryNetworkCurve StartWithTangent(double strength)
    {
        var domain = new Bounds2d(0, -1, 2, 0);
        var surface = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(domain);
        var edge = new SurfaceBoundaryEdge(new LineSegment3d(default, new(2, 0, 0)), new(0, 1));
        var faces = new BoundaryNetworkFaceChain([new(edge, surface, domain, AlongFaceLoop: false)]);
        return BoundaryNetworkCurve.FromChain([edge]).WithTangentContinuity(faces, strength);
    }

    private static BoundaryNetworkCurve PlaneCondition(double y, double strength, bool atStart, bool withCurvature = false)
    {
        var domain = new Bounds2d(0, y - 1, 2, y + 1);
        var surface = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(domain);
        var edge = new SurfaceBoundaryEdge(new LineSegment3d(new(0, y, 0), new(2, y, 0)), new(0, 1));
        var faces = new BoundaryNetworkFaceChain([new(edge, surface, domain, AlongFaceLoop: !atStart)]);
        var curve = BoundaryNetworkCurve.FromChain([edge]);
        return withCurvature ? curve.WithCurvatureContinuity(faces, strength) : curve.WithTangentContinuity(faces, strength);
    }

    private static BoundaryNetworkCurve VerticalPlaneCondition(double x, double strength, bool atStart, bool withCurvature)
    {
        var domain = new Bounds2d(x - 1, 0, x + 1, 2);
        var surface = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(domain);
        var edge = new SurfaceBoundaryEdge(new LineSegment3d(new(x, 0, 0), new(x, 2, 0)), new(0, 1));
        var faces = new BoundaryNetworkFaceChain([new(edge, surface, domain, AlongFaceLoop: atStart)]);
        var curve = BoundaryNetworkCurve.FromChain([edge]);
        return withCurvature ? curve.WithCurvatureContinuity(faces, strength) : curve.WithTangentContinuity(faces, strength);
    }
}
