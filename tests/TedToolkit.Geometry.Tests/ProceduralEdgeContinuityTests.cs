using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ProceduralEdgeContinuityTests
{
    private const double Smooth = .5 * Math.PI / 180;

    [Test]
    public async Task Should_enclose_the_native_skew_round_at_the_cylinder_end()
    {
        var (source, observations) = await SolidCoreReference.ReadRecord("edge_turns", "TEDTOOLKIT_EDGE_TURNS_REFERENCE", "procedural-skew");
        var face = (int)observations["procedural-skew-ids"][0];
        var blend = (ProceduralBlendSurface3d)SurfaceConverter.ToKernel(
            SolidCoreBrepReference.ReadCircularBlendSurface(source.GetProperty("faces")[face]));
        var copied = (ProceduralBlendSurface3d)SurfaceConverter.ToKernel(SurfaceConverter.ToRecord(blend));
        await Assert.That(copied.Definition.First.SplineKind).IsEqualTo(RollingBallSplineKind.Cylinder);
        await Assert.That(copied.Definition.Second.SplineKind).IsEqualTo(RollingBallSplineKind.Plane);
        var certificate = BlendDefinitionCertificate.TryCreate(blend) ??
            throw new InvalidOperationException("Expected a certificate for the skew round.");
        foreach (var key in new[] { "procedural-end-first", "procedural-end-second" })
        {
            var row = observations[key];
            await Assert.That(row.Length).IsEqualTo(8);
            var enclosed = certificate.TryRead(new(row[0], row[1]), row[2], 1, out var bounds);
            await Assert.That(enclosed).IsTrue();
            var normal = bounds.Normal(reversed: false).Length();
            await Assert.That(normal.Low).IsGreaterThan(0);
            await Assert.That(normal.Low).IsLessThanOrEqualTo(row[4]);
            await Assert.That(normal.High).IsGreaterThanOrEqualTo(row[3]);
            foreach (var sample in row.Skip(5))
            {
                await Assert.That(normal.Low).IsLessThanOrEqualTo(sample);
                await Assert.That(normal.High).IsGreaterThanOrEqualTo(sample);
            }
        }
    }

    [Test]
    [Arguments(1, "procedural-skew-g1-first")]
    [Arguments(2, "procedural-skew-g1-second")]
    public async Task Should_classify_both_rails_of_the_native_skew_round(int index, string key)
    {
        var (source, observations) = await SolidCoreReference.ReadRecord("edge_turns", "TEDTOOLKIT_EDGE_TURNS_REFERENCE", "procedural-skew");
        var ids = observations["procedural-skew-ids"];
        var body = BrepConverter.ToKernel(SolidCoreBrepReference.Read(source, (int)ids[0]));
        var result = body.GetEdgeTangency(new((int)ids[index]), Smooth);
        await Assert.That(result.HasValue ? (int)result.Value.Tangency + 1 : 0)
            .IsEqualTo((int)observations[key][0]).Because($"the full rail result was {result}");
        var curvature = body.GetEdgeCurvatureContinuity(new((int)ids[index]), Smooth, Smooth);
        var expected = observations[index == 1 ? "procedural-skew-g2-first" : "procedural-skew-g2-second"];
        await Assert.That(curvature.HasValue ? (int)curvature.Value.Continuity + 1 : 0)
            .IsEqualTo((int)expected[0]).Because($"the full rail curvature result was {curvature}");
        if (curvature?.SignedJump is { } jump)
        {
            await Assert.That(body.GetEdge(new((int)ids[index])).Interval.Contains(curvature.Value.EdgeParameter!.Value)).IsTrue();
            await Assert.That(Math.Abs(jump.Midpoint)).IsEqualTo(expected[1]).Within(.03);
            await Assert.That(jump.Length).IsLessThan(.05);
        }
    }

    [Test]
    [Arguments(1, "first")]
    [Arguments(2, "second")]
    public async Task Should_follow_both_sides_of_a_procedural_rail_in_its_form_chart(int index, string rail)
    {
        const double step = .02;
        var (source, native) = await SolidCoreReference.ReadRecord("edge_turns", "TEDTOOLKIT_EDGE_TURNS_REFERENCE", "procedural-skew");
        var ids = native["procedural-skew-ids"];
        BrepFaceId round = new((int)ids[0]);
        BrepEdgeId edge = new((int)ids[index]);
        var body = BrepConverter.ToKernel(SolidCoreBrepReference.Read(source, (int)ids[0]));
        var occurrences = body.GetRadialEdgeUses(edge).ToArray();
        var occurrence = occurrences.Single(use => use.Face == round);
        var radial = occurrences.Single(use => use.Face != round);
        var parameter = body.GetEdge(edge).Interval.Midpoint;
        var support = body.GetFace(round).ProceduralBlend!;
        foreach (var reversed in new[] { false, true })
        {
            var name = reversed ? "reverse" : "forward";
            BrepFaceUse side = new(round, reversed);
            await Assert.That(body.TryGetEdgeUseBinormal(occurrence, parameter, side, out var frame, includeParameterDirection: true))
                .IsTrue();
            var expected = native[$"procedural-frame-{rail}-{name}"];
            await CompareFrame(frame, expected, stepOff: false);
            await Assert.That(frame.ParameterDirection!.Value.X).IsEqualTo(expected[14]).Within(2e-6);
            await Assert.That(frame.ParameterDirection.Value.Y).IsEqualTo(expected[15]).Within(2e-6);
            var uv = frame.SurfaceParameters;
            var (origin, du, dv) = support.EvaluateWithDerivatives(uv.X, uv.Y);
            var direction = frame.ParameterDirection.Value;
            await Assert.That(du.Scale(direction.X).Add(dv.Scale(direction.Y)).Subtract(frame.Binormal).Length).IsLessThan(1e-7);

            await Assert.That(body.TryGetEdgeUseBinormalStepOff(occurrence, parameter, side, step, out var stepped)).IsTrue();
            await CompareFrame(stepped, native[$"procedural-step-{rail}-{name}"], stepOff: true);
            var shift = stepped.Point.OffsetFrom(origin);
            await Assert.That(shift.Length).IsEqualTo(step).Within(1e-9);
            await Assert.That(shift.Dot(stepped.Tangent.Divide(stepped.Tangent.Length))).IsEqualTo(0).Within(1e-9);
            await Assert.That(shift.Dot(frame.Binormal)).IsGreaterThan(0);
            uv = stepped.SurfaceParameters;
            await Assert.That(support.Evaluate(uv.X, uv.Y).OffsetFrom(stepped.Point).Length).IsLessThan(1e-9);
        }

        var sector = native[$"procedural-sector-{rail}"];
        BrepFaceUse forward = new(round, false);
        await Assert.That(body.TryGetRadialSectorAngle(occurrence, forward, parameter, out var angle)).IsTrue();
        await Assert.That(angle).IsEqualTo(sector[0]).Within(2e-6);
        await Assert.That(body.TryClassifyFaceInRadialSector(occurrence, forward, .5, occurrence, forward, out var startClass)).IsTrue();
        await Assert.That((int)startClass).IsEqualTo((int)sector[1]);
        BrepFaceUse radialSide = new(radial.Face, radial.IsUpper == occurrence.IsUpper);
        await Assert.That(body.TryClassifyFaceInRadialSector(occurrence, forward, .5, radial, radialSide, out var radialClass)).IsTrue();
        await Assert.That((int)radialClass).IsEqualTo((int)sector[2]);

        static async Task CompareFrame(BrepEdgeUseBinormal actual, double[] expected, bool stepOff)
        {
            await Assert.That(actual.Point.OffsetFrom(new(expected[0], expected[1], expected[2])).Length).IsLessThan(2e-6);
            var tangent = actual.Tangent.Divide(actual.Tangent.Length);
            await Assert.That(tangent.Subtract(new(expected[3], expected[4], expected[5])).Length).IsLessThan(2e-6);
            await Assert.That(actual.FaceNormal.Subtract(new(expected[6], expected[7], expected[8])).Length).IsLessThan(2e-6);
            var b = stepOff ? actual.Binormal.Divide(actual.Tangent.Length) : actual.Binormal;
            await Assert.That(b.Subtract(new(expected[9], expected[10], expected[11])).Length).IsLessThan(2e-6);
            await Assert.That(actual.SurfaceParameters.X).IsEqualTo(expected[12]).Within(2e-6);
            await Assert.That(actual.SurfaceParameters.Y).IsEqualTo(expected[13]).Within(2e-6);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refine_a_missing_trim_against_the_definition_and_reject_an_off_chart_step(bool project)
    {
        var definition = CreateRound(false);
        await Assert.That(definition.TryCreateSplineForm(.0001, out var blend)).IsTrue();
        var exact = blend!.NurbsForm;
        var shifted = new BSplineSurface(exact.DegreeU, exact.DegreeV,
            exact.ControlPoints.ToArray().Select(p => p.Along(new(.02, 0, 0), 1)).ToArray(), exact.KnotsU, exact.KnotsV, exact.Weights);
        BrepFaceId round = new(1);
        var clipped = shifted.Extract(new(0, 0, 1, .25));
        var body = RailSheet(clipped, omitRoundRailTrim: true).WithProceduralBlend(round, definition, .1);
        var occurrence = body.GetRadialEdgeUses(new(2)).ToArray().Single(use => use.Face == round);
        BrepFaceUse side = new(round, false);
        await Assert.That(body.TryGetEdgeUseBinormal(occurrence, .37, side, out var frame, projectWhenTrimMissing: project)).IsTrue();
        await Assert.That(frame.SurfaceParameters.X).IsEqualTo(.37).Within(1e-9);
        await Assert.That(frame.SurfaceParameters.Y).IsEqualTo(0).Within(1e-9);
        var position = definition.Evaluate(frame.SurfaceParameters.X, frame.SurfaceParameters.Y);
        await Assert.That(frame.Point.OffsetFrom(position).Length).IsLessThan(1e-9);
        await Assert.That(body.GetFace(round).Surface.Evaluate(.37, 0).OffsetFrom(position).Length).IsGreaterThan(.01);
        await Assert.That(body.TryGetEdgeUseBinormalStepOff(occurrence, .37, side, 4, out var failed,
            projectWhenTrimMissing: project)).IsFalse();
        await Assert.That(failed).IsEqualTo(frame);
    }

    [Test]
    public async Task Should_read_the_procedural_normal_on_a_face_with_an_affine_form()
    {
        var definition = CreateRound(false);
        var (origin, du, dv) = definition.EvaluateWithDerivatives(0, 0);
        var form = new PlanarSurface3d(origin, du, dv.Add(du.Cross(dv).Scale(.01)));
        var bounds = new Bounds2d(0, 0, 1, .045);
        BrepFaceId round = new(1);
        var body = RailSheet(form.CreatePatch(bounds), affineRoundForm: form).WithProceduralBlend(round, definition, .1);
        var occurrence = body.GetRadialEdgeUses(new(2)).ToArray().Single(use => use.Face == round);
        await Assert.That(body.TryGetEdgeUseBinormal(occurrence, .37, new(round, false), out var frame)).IsTrue();
        await Assert.That(du.Cross(dv).TryNormalizeDirection(out var normal)).IsTrue();
        await Assert.That(frame.FaceNormal.Subtract(normal).Length).IsLessThan(1e-9);
        await Assert.That(form.TryGetCertifiedNormal(frame.SurfaceParameters, out var planeNormal)).IsTrue();
        await Assert.That(frame.FaceNormal.Subtract(planeNormal.Direction).Length).IsGreaterThan(.01);
    }

    [Test]
    public async Task Should_continue_analytic_supports_only_along_their_lines_and_on_the_same_nappe()
    {
        var cylinder = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 3, 4).ToBSplineSurface();
        var bounded = new RollingBallSupport(cylinder, 2);
        var radial = RollingBallSupport.FromSplineForm(cylinder, 2, RollingBallSplineKind.Cylinder);
        var coneForm = SurfaceOfRevolution3d.CreateCone(Frame3d.Identity, 5, 3, 4).ToBSplineSurface();
        var cone = RollingBallSupport.FromSplineForm(coneForm, 2, RollingBallSplineKind.Cone);
        var generator = new BSplineCurve(2, [new(0, 0, 0), new(1, 1, 0), new(2, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var extrusion = BSplineSurface.CreateParameterizedExtrusion(generator, new(0, 0, 1), new(0, 4)).SwapUV();
        var translated = RollingBallSupport.FromSplineForm(extrusion, 2, RollingBallSplineKind.Extrusion, SurfaceParameterAxis.U);
        var native = await SolidCoreReference.ReadObservations("support_end_rules", "TEDTOOLKIT_SUPPORT_END_RULES_REFERENCE");
        await Compare("support-cylinder-ends", [
            Encloses(radial, .3, .3, .99, 1.02), Encloses(radial, .99, 1.02, .3, .3), Encloses(bounded, .3, .3, .99, 1.02),
        ]);
        await Compare("support-cone-ends", [
            Encloses(cone, .3, .3, 1.25, 1.5), Encloses(cone, .3, .3, 2.4, 2.6), Encloses(cone, .3, .3, 2.75, 3),
        ]);
        await Compare("support-extrusion-ends", [
            Encloses(translated, .99, 1.02, .3, .3), Encloses(translated, .3, .3, .99, 1.02),
        ]);

        var changed = radial with { Surface = coneForm };
        await Assert.That(changed.SplineKind).IsEqualTo(RollingBallSplineKind.Free);
        Action mismatch = () => RollingBallSupport.FromSplineForm(coneForm, 2, RollingBallSplineKind.Cylinder);
        await Assert.That(mismatch).Throws<ArgumentException>();

        async Task Compare(string key, bool[] managed)
        {
            for (var i = 0; i < managed.Length; i++)
                await Assert.That(managed[i]).IsEqualTo(native[key][i] != 0).Because($"the support window was {key}[{i}]");
        }

        static bool Encloses(RollingBallSupport support, double ua, double ub, double va, double vb)
        {
            var domain = ((BSplineSurface)support.Surface).ActiveSurfaceBounds;
            var u = new RoundedInterval(domain.U.Evaluate(ua), domain.U.Evaluate(ub));
            var v = new RoundedInterval(domain.V.Evaluate(va), domain.V.Evaluate(vb));
            var center = new Point2d(domain.U.Clamp(double.Lerp(u.Low, u.High, .5)), domain.V.Clamp(double.Lerp(v.Low, v.High, .5)));
            var patch = BlendSupportPatch.CreateForDefinition(support, center, default, continuity: 2);
            return patch is not null && patch.TryRead(u, v, out _, out _);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_enclose_pinned_definition_partials_over_a_box(bool bumpy)
    {
        var definition = CreateRound(bumpy);
        var bounds = new Bounds2d(0, 0, 1, 1);
        var form = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(bounds);
        var blend = new ProceduralBlendSurface3d(definition, form, 16);
        var found = BlendDefinitionCertificate.TryCreate(blend)?.TryRead(new(.36999, .37001), new(.59999, .60001), 2,
            out var partials) ?? throw new InvalidOperationException("Expected a regular section certificate.");
        await Assert.That(found).IsTrue();
        var native = await Native();
        var values = native[bumpy ? "definition-bump" : "definition-planar"];
        var original = new[] { partials.U, partials.V, partials.UU, partials.UV, partials.VV };
        await CheckSamples(original, values);

        var map = new ProceduralBlendParameterMap(new(1, 0), new(-1, .75), SwapAxes: true);
        var swapped = new ProceduralBlendSurface3d(definition, form, 16, map);
        found = BlendDefinitionCertificate.TryCreate(swapped)?.TryRead(new(.59999 / .75, .60001 / .75),
            new(1 - .37001, 1 - .36999), 2, out var mapped) ??
            throw new InvalidOperationException("Expected a certificate in the swapped chart.");
        await Assert.That(found).IsTrue();
        await CheckSamples([mapped.V * (-1), mapped.U / .75, mapped.VV, mapped.UV / (-.75), mapped.UU / .5625], values);
    }

    [Test]
    [Arguments(0, 1, false)]
    [Arguments(1, 1, false)]
    [Arguments(2, 2, false)]
    [Arguments(0, 1, true)]
    public async Task Should_enclose_the_definition_on_both_sides_of_a_support_knot(int continuity, int order, bool bothSupports)
    {
        var support = CreateKnotSupport(continuity);
        ISurface3d second = bothSupports ? CreateKnotSupport(continuity, onFirst: false) :
            new PlanarSurface3d(default, new(10, 0, 0), new(0, 10, 0));
        var certificate = CreateCertificate(support, second);
        var found = certificate.TryRead(new(.49999, .50001), new(.59999, .60001), order, out var bounds);
        await Assert.That(found).IsTrue();
        RoundedVector3d[] partials = order == 1 ? [bounds.U, bounds.V] : [bounds.U, bounds.V, bounds.UU, bounds.UV, bounds.VV];
        await CheckSamples(partials, (await Native())[bothSupports ? "definition-c0-pair" : $"definition-c{continuity}"]);

        if (order == 1)
            await Assert.That(certificate.TryRead(new(.49999, .50001), new(.59999, .60001), 2, out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_a_box_touching_three_contact_cells_in_one_direction()
    {
        var first = CreateKnotSupport(0, tripleCell: true);
        var second = new PlanarSurface3d(default, new(10, 0, 0), new(0, 10, 0));
        var certificate = CreateCertificate(first, second);
        var found = certificate.TryRead(new(.49999, .50001), new(.59999, .60001), 1, out _);
        await Assert.That(found ? 1 : 0).IsEqualTo((int)(await Native())["definition-c0-three-cells"].Single());
    }

    private static BlendDefinitionCertificate CreateCertificate(ISurface3d first, ISurface3d second)
    {
        var leader = new LineSegment3d(new(0, 2, 2), new(10, 2, 2));
        var seed = new BSplineCurve2d(1, [new(0, .2), new(1, .2)], [0, 0, 1, 1]);
        var definition = ExactRoundBuilder.CreateCircularRoundSurface(new(first, -2), new(second, 2), leader, seed, seed);
        var form = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(0, 0, 1, 1));
        return BlendDefinitionCertificate.TryCreate(new(definition, form, 16)) ??
            throw new InvalidOperationException("Expected a regular leader chart.");
    }

    [Test]
    public async Task Should_classify_the_round_at_its_rail_using_the_definition()
    {
        var definition = CreateRound(false);
        await Assert.That(definition.TryCreateSplineForm(.0001, out var blend)).IsTrue();
        var exact = blend!.NurbsForm;
        var edited = exact.ControlPoints.ToArray();
        for (var i = 0; i < edited.Length; i += 3)
            edited[i + 1] = edited[i + 1].Along(new(0, .05, 0), 1);
        var approximate = new BSplineSurface(exact.DegreeU, exact.DegreeV, edited, exact.KnotsU, exact.KnotsV, exact.Weights);
        var splineBody = RailSheet(approximate);
        var proceduralBody = splineBody.WithProceduralBlend(new(1), definition, .1);
        BrepEdgeId rail = new(2);
        await Assert.That(splineBody.GetEdgeTangency(rail, Smooth)!.Value.Tangency).IsEqualTo(BrepEdgeTangency.NotTangent);

        var native = await Native();
        var tangency = proceduralBody.GetEdgeTangency(rail, Smooth)!.Value;
        await Assert.That((int)tangency.Tangency + 1).IsEqualTo((int)native["definition-round-g1"][0]);
        await Assert.That(tangency.AngleBoundRadians).IsLessThan(1e-9);
        var curvature = proceduralBody.GetEdgeCurvatureContinuity(rail, Smooth, Smooth)!.Value;
        var expected = native["definition-round-g2"];
        await Assert.That((int)curvature.Continuity + 1).IsEqualTo((int)expected[0]);
        var jump = curvature.SignedJump!.Value;
        await Assert.That(Math.Abs(jump.Midpoint)).IsEqualTo(expected[1]).Within(1e-9);
        await Assert.That(jump.Contains(Math.CopySign(.5, jump.Midpoint))).IsTrue();

        var exactCrease = RailSheet(exact, tilt: .05);
        var proceduralCrease = RailSheet(approximate, tilt: .05).WithProceduralBlend(new(1), definition, .1);
        foreach (var vertex in new[] { new BrepVertexId(3), new BrepVertexId(2) })
        {
            var end = exactCrease.GetEdgeConvexityAtVertex(rail, vertex, Smooth);
            await Assert.That(end.HasValue).IsTrue();
            await Assert.That(proceduralCrease.GetEdgeConvexityAtVertex(rail, vertex, Smooth)).IsEqualTo(end);
        }
    }

    private static CircularRoundSurface3d CreateRound(bool bumpy)
    {
        var yz = new PlanarSurface3d(default, new(10, 0, 0), new(0, 0, 10));
        ISurface3d xy = new PlanarSurface3d(default, new(10, 0, 0), new(0, 10, 0));
        if (bumpy)
        {
            double[] knots = [0, 0, 0, 1, 1, 1];
            Point3d[] points = new Point3d[9];
            for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                points[3 * i + j] = new(5 * i, 5 * j, i == 1 && j == 1 ? .6 : 0);
            xy = new BSplineSurface(2, 2, points, knots, knots);
        }
        var leader = new LineSegment3d(new(0, 2, 2), new(10, 2, 2));
        var seed = new BSplineCurve2d(1, [new(0, .2), new(1, .2)], [0, 0, 1, 1]);
        return ExactRoundBuilder.CreateCircularRoundSurface(new(yz, -2), new(xy, 2), leader, seed, seed);
    }

    private static BSplineSurface CreateKnotSupport(int continuity, bool onFirst = true, bool tripleCell = false)
    {
        // Both quadratic representations join a flat span to the same parabola.
        // The cubic has matching second derivatives at the join.
        var (degree, knots) = (continuity, tripleCell) switch
        {
            (_, true) => (2, new double[] { 0, 0, 0, .499995, .499995, .500005, .500005, 1, 1, 1 }),
            (0, false) => (2, new double[] { 0, 0, 0, .5, .5, 1, 1, 1 }),
            (1, false) => (2, new double[] { 0, 0, 0, .5, 1, 1, 1 }),
            _ => (3, new double[] { 0, 0, 0, 0, .5, 1, 1, 1, 1 }),
        };
        var count = knots.Length - degree - 1;
        var points = new Point3d[2 * count];
        for (var i = 0; i < count; i++)
        {
            var x = 0d;
            for (var j = 1; j <= degree; j++)
                x += knots[i + j];
            x = x * 10 / degree;
            var h = i == count - 1 ? .025 : 0;
            points[2 * i] = onFirst ? new(x, h, 0) : new(x, 0, h);
            points[2 * i + 1] = onFirst ? new(x, h, 10) : new(x, 10, h);
        }
        return new(degree, 1, points, knots, [0, 0, 1, 1]);
    }

    private static Brep RailSheet(BSplineSurface form, double tilt = 0, bool omitRoundRailTrim = false,
        PlanarSurface3d? affineRoundForm = null)
    {
        var plane = new PlanarSurface3d(new(0, tilt, 4), new(10, 0, 0), new(0, -tilt, -2));
        var upper = form.DomainV.End;
        var end = form.Evaluate(0, upper);
        Point3d[] vertices = [new(0, tilt, 4), new(10, tilt, 4), new(10, 0, 2), new(0, 0, 2),
            new(10, end.Y, end.Z), new(0, end.Y, end.Z)];
        BrepEdge[] edges = [
            Line(0, 1), Line(1, 2), Line(3, 2), Line(0, 3),
            new(form.CreateIsoCurveAtU(1), new(0, upper), new(2), new(4)),
            Line(5, 4), new(form.CreateIsoCurveAtU(0), new(0, upper), new(3), new(5)),
        ];
        BrepLoop first = new([
            Trim(0, 0, 0, 1, 0), Trim(1, 1, 0, 1, 1), Trim(2, 0, 1, 1, 1, true), Trim(3, 0, 0, 0, 1, true),
        ]);
        BrepLoop second = new([
            omitRoundRailTrim ? new(new(2), false, null!) : Trim(2, 0, 0, 1, 0),
            Trim(4, 1, 0, 1, upper), Trim(5, 0, upper, 1, upper, true), Trim(6, 0, 0, 0, upper, true),
        ]);
        return new(vertices.Select(p => new BrepVertex(p)).ToArray(), edges, [first, second],
            [new(plane, new(0, 0, 1, 1), [new(0)]),
                affineRoundForm is null ? new(form, [new(1)]) : new(affineRoundForm, form.ActiveSurfaceBounds, [new(1)])],
            [new(new(0), [new(new(0), false), new(new(1), false)]), new(new(1), [new(new(0), true), new(new(1), true)])],
            [new(false, [new(0)]), new(true, [new(1)])]);

        BrepEdge Line(int a, int b) => new(new LineSegment3d(vertices[a], vertices[b]), new(0, 1), new(a), new(b));
        static BrepEdgeUse Trim(int edge, double ua, double va, double ub, double vb, bool reversed = false) =>
            new(new(edge), reversed, new LineSegment3d(new(ua, va, 0), new(ub, vb, 0)));
    }

    private static async Task CheckSamples(RoundedVector3d[] partials, double[] values)
    {
        for (var i = 0; i < values.Length; i += 3)
        {
            var v = partials[(i / 3) % partials.Length];
            await Check(v.X, values[i]);
            await Check(v.Y, values[i + 1]);
            await Check(v.Z, values[i + 2]);
        }

        static async Task Check(RoundedInterval range, double value)
        {
            await Assert.That(range.Low).IsLessThanOrEqualTo(value + 5e-11);
            await Assert.That(range.High).IsGreaterThanOrEqualTo(value - 5e-11);
            await Assert.That(range.High - range.Low).IsLessThan(.5);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("edge_turns", "TEDTOOLKIT_EDGE_TURNS_REFERENCE");
}
