using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CubicRadiusRoundTests
{
    [Test]
    [Arguments("wr646", 6d, 1d)]
    [Arguments("reverse", 1d, 6d)]
    [Arguments("nonuniform", 2d, 1.4)]
    [Arguments("equal-ends", 2d, 2d)]
    [Arguments("sloped", 1.2, 3.2)]
    [Arguments("sloped-spline", 1.5, 1.7)]
    [Arguments("cubic-rational", 1.2, 3.2)]
    [Arguments("quartic-rational", 1.3, 1.9)]
    public async Task Should_match_solidcore_in_a_closed_solid(string name, double start, double end)
    {
        const double modelingTolerance = 1e-6;
        var reference = await SolidCoreReference.ReadObservations("cubic_radius_rounds", "TEDTOOLKIT_CUBIC_RADIUS_ROUNDS_SOLIDCORE_REFERENCE");
        double[]? controls = name switch
        {
            "nonuniform" => [2, 2, 2.7, 3.8, 2.3, 1.4, 1.4],
            "equal-ends" => [2, 2, 2.45, 3, 2.75, 2, 2],
            "sloped-spline" => [1.5, 1.75, 2.4, 3.2, 2.3, 1.8, 1.7],
            "cubic-rational" => [1.2, 1.7, 2.1, 3.2],
            "quartic-rational" => [1.3, 1.45, 1.6, 1.75, 1.9],
            _ => null
        };
        double[]? weights = name switch
        {
            "cubic-rational" => [1, .94, 1.07, 1],
            "quartic-rational" => [1, .98, 1.02, .995, 1],
            _ => null
        };
        var authored = name == "sloped" ? new CubicRadiusLaw(start, 1.7, 2.1, end) : new(start, start, end, end);
        var bezier = authored;
        double[] knots = name switch
        {
            "nonuniform" or "sloped-spline" => [0, 0, 0, 0, .32, .7, .7, 1, 1, 1, 1],
            "cubic-rational" => [0, 0, 0, 0, 1, 1, 1, 1],
            "quartic-rational" => [0, 0, 0, 0, 0, 1, 1, 1, 1, 1],
            _ => [0, 0, 0, 0, .27, .58, .81, 1, 1, 1, 1]
        };
        var frame = Frame3d.Identity;
        if (name is "reverse" or "sloped-spline")
            await Assert.That(Frame3d.TryCreate(new(-3, 8, 4), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        (double length, double width, double height) = name is "wr646" or "reverse" ? (20, 20, 20) : (28, 16, 17);
        var source = BrepPrimitives.CreateBox(frame, length, width, height);
        var pick = frame.ToWorld(new Point3d(length / 2, 0, 0));
        var edge = new BrepEdgeId(Array.FindIndex(source.Edges.ToArray(), curve =>
            curve.Curve.Evaluate(curve.Interval.Evaluate(.5)).OffsetFrom(pick).Length < 1e-8));
        await Assert.That(edge.Index).IsGreaterThanOrEqualTo(0);
        var first = source.GetVertex(source.GetEdge(edge).StartVertex!.Value).Point;
        if (frame.ToLocal(first).X > length / 2)
        {
            (start, end) = (end, start);
            bezier = new(bezier.End, bezier.SecondControl, bezier.FirstControl, bezier.Start);
            if (controls is not null)
            {
                Array.Reverse(controls);
                Array.Reverse(knots);
                for (var i = 0; i < knots.Length; i++)
                    knots[i] = 1 - knots[i];
            }
            if (weights is not null)
                Array.Reverse(weights);
        }
        Brep? rounded;
        bool succeeded;
        if (weights is not null)
        {
            var degree = name == "quartic-rational" ? 4 : 3;
            succeeded = ExactRoundBuilder.TryRoundEdgeWithRadiusLaw(source, edge, new(degree, controls, knots, weights),
                out rounded, modelingTolerance);
        }
        else
        {
            succeeded = controls is null
                ? ExactRoundBuilder.TryRoundEdge(source, edge, bezier, out rounded, modelingTolerance)
                : ExactRoundBuilder.TryRoundEdgeWithSplineRadius(source, edge, new(controls, knots), out rounded, modelingTolerance);
        }
        await Assert.That(succeeded).IsTrue();
        var body = rounded!;
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var native = reference[name];
        double[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(native[..4].SequenceEqual(counts)).IsTrue();
        await CheckSharedRails(body);
        if (name is "sloped" or "sloped-spline" || weights is not null)
            await CheckPlanarEndCuts(body, frame, length, name == "sloped" ? authored : null);

        var measured = BrepOperations.Measure(record, 1e-8);
        await Close(measured.SurfaceArea, native[7], .002);
        await Close(measured.Volume, native[8], .002);
        if (name is "wr646" or "reverse")
        {
            await Close(8000 - measured.Volume, IntegrateExactCut(start, end), 5e-5);
            // The pinned WR-646 regression also checks a sampled union of balls with this volume.
            await Close(8000 - measured.Volume, 64.159535, .001);
        }
        var points = reference[$"{name}-samples"];
        for (var i = 0; i < points.Length; i += 3)
        {
            var point = frame.ToWorld(new Point3d(points[i], points[i + 1], points[i + 2]));
            var witness = body.ClosestPointTo(point, 1e-7);
            await Assert.That(witness.HasValue).IsTrue();
            await Close(witness!.Value.Distance, 0, 4e-4);
        }
        var vertices = reference[$"{name}-vertices"];
        for (var i = 0; i < vertices.Length; i += 3)
        {
            var point = frame.ToWorld(new Point3d(vertices[i], vertices[i + 1], vertices[i + 2]));
            await Close(body.Vertices.ToArray().Min(vertex => vertex.Point.OffsetFrom(point).Length), 0, 1e-7);
        }

        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.01) { RefineSurfaceInterior = true });
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        var nativeMesh = reference[$"{name}-mesh"];
        await Assert.That((observed.OpenEdges, observed.InvalidEdges, observed.Euler)).IsEqualTo((0, 0, 2));
        await Close(observed.Area, nativeMesh[5], 1.5);
        await Close(observed.Volume, nativeMesh[6], 1.5);

        var file = StepPartWriter.Write([new(record, DistanceUncertaintyMillimeters: modelingTolerance)]);
        var step = StepPart21.Parse(file.Text);
        var representation = step.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
        var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
        var restored = new StepGeometryReader(step, context).ReadSolid(file.Bodies.Single().Solids.Single());
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(restored, validateTopology: true).IsManifoldSolid).IsTrue();
        var exchanged = BrepOperations.Measure(restored, 1e-8);
        await Close(exchanged.SurfaceArea, measured.SurfaceArea, 3e-6);
        await Close(exchanged.Volume, measured.Volume, 3e-6);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_bound_the_fit_against_the_actual_touch_circles(bool oblique)
    {
        var origin = new Point3d(2, 4, -3);
        Vector3d axis = new(0, 0, 1), n0 = new(1, 0, 0);
        var n1 = oblique ? new Vector3d(.5, Math.Sqrt(3) / 2, 0) : new(0, 1, 0);
        var law = oblique ? new CubicRadiusLaw(1.5, 1.65, 2.4, 2) : new CubicRadiusLaw(6, 6, 1, 1);
        const double length = 20;
        var first = new RollingBallSupport(new PlanarSurface3d(origin, axis.Cross(n0), axis), law.Start);
        var second = new RollingBallSupport(new PlanarSurface3d(origin, axis.Cross(n1), axis), law.Start);
        await Assert.That(ExactRoundBuilder.TryCreateCubicRadiusRound(first, second, origin, origin.Along(axis, length), law,
            out var fitted, 5e-7)).IsTrue();
        var patch = fitted!;
        await Assert.That(patch.EnvelopeErrorBound).IsLessThanOrEqualTo(5e-7);
        await Assert.That(patch.EnvelopeErrorBound).IsGreaterThan(0);
        var breaks = patch.Surface.KnotsU.ToArray().Distinct().ToArray();
        var inward = n0.Add(n1).Divide(1 + n0.Dot(n1));
        for (var span = 1; span < breaks.Length; span++)
        foreach (var fraction in new[] { 0d, .19, .37, .57, .81, 1d })
        {
            var s = breaks[span - 1] + fraction * (breaks[span] - breaks[span - 1]);
            var t = s / length;
            var c = 1 - t;
            var r = c * c * c * law.Start + 3 * c * c * t * law.FirstControl + 3 * c * t * t * law.SecondControl + t * t * t * law.End;
            var rate = 3 * (c * c * (law.FirstControl - law.Start) + 2 * c * t * (law.SecondControl - law.FirstControl) +
                t * t * (law.End - law.SecondControl)) / length;
            foreach (var v in new[] { 0d, .24, .5, .79, 1d })
            {
                var expected = TouchCirclePoint(origin.Along(axis, s), axis, n0, n1, inward, r, rate, v);
                var actual = patch.Surface.Evaluate(s, v);
                await Close(actual.OffsetFrom(expected).Length, 0, patch.EnvelopeErrorBound);
                if (v is 0 or 1)
                    await Close(actual.OffsetFrom(expected).Length, 0, 1e-10);
            }
        }
        await Assert.That(ExactRoundBuilder.TryCreateCubicRadiusRound(first, second, origin, origin.Along(axis, length), law,
            out var coarse, .0001)).IsTrue();
        await Assert.That(patch.Surface.ControlPointCountU).IsGreaterThan(coarse!.Surface.ControlPointCountU);
        foreach (var knot in breaks[1..^1])
        {
            var left = patch.Surface.EvaluateWithDerivatives(knot, .41, SplineKnotSide.Left, SplineKnotSide.Right);
            var right = patch.Surface.EvaluateWithDerivatives(knot, .41, SplineKnotSide.Right, SplineKnotSide.Right);
            await Close(left.DerivativeU.Subtract(right.DerivativeU).Length, 0, 1e-9);
        }
        var sheet = patch.ToBrep();
        BrepConverter.ToRecord(sheet).ValidateTopology(requireMatchingTrimParameters: true);
        foreach (var use in sheet.Loops[0].Edges.ToArray())
        {
            var edge = sheet.GetEdge(use.Edge);
            var t = edge.Interval.Evaluate(.34);
            var uv = use.ParameterCurve.Evaluate(t);
            await Close(patch.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(edge.Curve.Evaluate(t)).Length, 0, 1e-9);
        }
    }

    [Test]
    public async Task Should_preserve_touch_circles_and_tangent_planes_across_nonuniform_knots()
    {
        Point3d origin = new(3, -2, 1);
        Vector3d axis = new(0, 0, 1), n0 = new(1, 0, 0), n1 = new(.6, .8, 0);
        const double length = 32;
        var law = new CubicBSplineRadiusLaw([2, 2.4, 2.7, 3.8, 2.3, 1.7, 1.4],
            [-4, -4, -4, -4, -2, 1, 1, 4, 4, 4, 4]);
        var first = new RollingBallSupport(new PlanarSurface3d(origin, axis.Cross(n0), axis), law.Start);
        var second = new RollingBallSupport(new PlanarSurface3d(origin, axis.Cross(n1), axis), law.Start);
        await Close(law.EvaluateWithDerivative(0).Derivative, 4.8, 1e-14);
        await Assert.That(ExactRoundBuilder.TryCreateSplineRadiusRound(first, second, origin, origin.Along(axis, length), law,
            out var fitted, 5e-7)).IsTrue();
        var patch = fitted!;
        await Assert.That(patch.EnvelopeErrorBound).IsLessThanOrEqualTo(5e-7);
        var inward = n0.Add(n1).Divide(1 + n0.Dot(n1));
        var breaks = patch.Surface.KnotsU.ToArray().Distinct().ToArray();
        await Assert.That(breaks.Contains(8) && breaks.Contains(20)).IsTrue();
        for (var i = 1; i < breaks.Length; i++)
        foreach (var fraction in new[] { 0d, .21, .51, .84, 1d })
        {
            var station = breaks[i - 1] + fraction * (breaks[i] - breaks[i - 1]);
            var (radius, slope) = law.EvaluateWithDerivative(station / length);
            foreach (var v in new[] { 0d, .19, .48, .83, 1d })
            {
                var expected = TouchCirclePoint(origin.Along(axis, station), axis, n0, n1, inward, radius, slope / length, v);
                var actual = patch.Surface.Evaluate(station, v);
                await Close(actual.OffsetFrom(expected).Length, 0, v is 0 or 1 ? 1e-10 : patch.EnvelopeErrorBound);
            }
        }

        foreach (var knot in new[] { 8d, 20d })
        {
            var left = patch.Surface.EvaluateWithDerivatives(knot, .41, SplineKnotSide.Left, SplineKnotSide.Right);
            var right = patch.Surface.EvaluateWithDerivatives(knot, .41, SplineKnotSide.Right, SplineKnotSide.Right);
            await Close(left.Point.OffsetFrom(right.Point).Length, 0, 1e-10);
            await Close(left.DerivativeV.Subtract(right.DerivativeV).Length, 0, 1e-10);
            await Assert.That(left.DerivativeU.Cross(left.DerivativeV).TryNormalizeDirection(out var leftNormal)).IsTrue();
            await Assert.That(right.DerivativeU.Cross(right.DerivativeV).TryNormalizeDirection(out var rightNormal)).IsTrue();
            await Close(leftNormal.Subtract(rightNormal).Length, 0, 1e-9);
            var jump = left.DerivativeU.Subtract(right.DerivativeU).Length;
            if (knot == 8)
                await Close(jump, 0, 1e-9);
            else
                await Assert.That(jump).IsGreaterThan(1e-4);
        }
        BrepConverter.ToRecord(patch.ToBrep()).ValidateTopology(requireMatchingTrimParameters: true);

        var invalid = () => new CubicBSplineRadiusLaw([1, 1, 1, 2, 3, 3, 3], [0, 0, 0, 0, .5, .5, .5, 1, 1, 1, 1]);
        await Assert.That(invalid).Throws<ArgumentException>();
    }

    private static Point3d TouchCirclePoint(Point3d sharp, Vector3d axis, Vector3d n0, Vector3d n1, Vector3d inward,
        double radius, double slope, double v)
    {
        var ball = sharp.Along(inward, radius);
        var motion = axis.Add(inward.Scale(slope));
        var touchCenter = ball.Along(motion, -radius * slope / motion.LengthSquared);
        var a = ball.Along(n0, -radius);
        var b = ball.Along(n1, -radius);
        var radialA = a.OffsetFrom(touchCenter);
        var radialB = b.OffsetFrom(touchCenter);
        var cosine = radialA.Dot(radialB) / (radialA.Length * radialB.Length);
        var w = Math.Sqrt((1 + cosine) / 2);
        var middle = touchCenter.Along(radialA.Add(radialB), .5 / (w * w));
        var l = (1 - v) * (1 - v);
        var m = 2 * w * v * (1 - v);
        var r = v * v;
        return a.Along(middle.OffsetFrom(a), m / (l + m + r)).Along(b.OffsetFrom(a), r / (l + m + r));
    }

    [Test]
    [Arguments(1, true)]
    [Arguments(2, true)]
    [Arguments(5, false)]
    [Arguments(5, true)]
    public async Task Should_bound_the_envelope_and_keep_exact_rails_for_general_spline_laws(int degree, bool rational)
    {
        Point3d origin = new(-1, 2, 3);
        Vector3d axis = new(0, 0, 1), n0 = new(1, 0, 0), n1 = new(.6, .8, 0);
        double[] controls = degree switch
        {
            1 => [2, 3.1],
            2 => [2, 2.2, 2.9, 2.75, 2.2],
            _ => [2, 2.1, 2.5, 3.1, 2.8, 2.2, 1.8, 2.1]
        };
        var knots = Enumerable.Repeat(-2d, degree + 1).Concat(degree == 1 ? [] : new[] { -.5, 3.5 })
            .Concat(Enumerable.Repeat(6d, degree + 1)).ToArray();
        double[] weightPool = [.8e200, 1.4e200, .9e200, 1.3e200, .7e200, 1.1e200, 1.5e200, .9e200];
        var law = new SplineRadiusLaw(degree, controls, knots, rational ? weightPool.AsSpan(0, controls.Length) : []);
        const double length = 32;
        const double tolerance = 5e-7;
        var first = new RollingBallSupport(new PlanarSurface3d(origin, axis.Cross(n0), axis), law.Start);
        var second = new RollingBallSupport(new PlanarSurface3d(origin, axis.Cross(n1), axis), law.Start);
        await Assert.That(ExactRoundBuilder.TryCreateRadiusLawRound(first, second, origin, origin.Along(axis, length),
            law, out var fitted, tolerance)).IsTrue();
        var patch = fitted!;
        var net = patch.Surface;
        await Assert.That(patch.EnvelopeErrorBound).IsLessThanOrEqualTo(tolerance);
        var cuts = net.KnotsU.ToArray().Distinct().ToArray();
        if (degree > 1)
            await Assert.That(cuts.Contains(6) && cuts.Contains(22)).IsTrue();
        var inward = n0.Add(n1).Divide(1 + n0.Dot(n1));
        for (var i = 1; i < cuts.Length; i++)
        foreach (var fraction in new[] { 0d, .31, .7, 1d })
        {
            var station = cuts[i - 1] + fraction * (cuts[i] - cuts[i - 1]);
            var (radius, rate) = law.EvaluateWithDerivative(station / length);
            foreach (var v in new[] { 0d, .23, .54, .81, 1d })
            {
                var expected = TouchCirclePoint(origin.Along(axis, station), axis, n0, n1, inward, radius, rate / length, v);
                var actual = net.Evaluate(station, v);
                await Close(actual.OffsetFrom(expected).Length, 0, v is 0 or 1 ? 2e-11 : patch.EnvelopeErrorBound);
            }
        }
        BrepConverter.ToRecord(patch.ToBrep()).ValidateTopology(requireMatchingTrimParameters: true);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_fit_a_short_span_without_losing_the_radius_slope(bool general)
    {
        var origin = default(Point3d);
        Vector3d axis = new(0, 0, 1), n0 = new(1, 0, 0), n1 = new(0, 1, 0);
        const double length = 32;
        var near = .25 + Math.ScaleB(1, -38);
        double[] controls = [2, 2, 2.7, 3.8, 2.3, 1.4, 1.4];
        double[] knots = [0, 0, 0, 0, .25, near, .625, 1, 1, 1, 1];
        var law = new CubicBSplineRadiusLaw(controls, knots);
        var weighted = new SplineRadiusLaw(3, controls, knots, [.98, 1.01, .89, 1.05, .9, 1.1, 1.2]);
        var first = new RollingBallSupport(new PlanarSurface3d(origin, axis.Cross(n0), axis), law.Start);
        var second = new RollingBallSupport(new PlanarSurface3d(origin, axis.Cross(n1), axis), law.Start);
        BSplineSurface surface;
        double bound;
        if (general)
        {
            await Assert.That(ExactRoundBuilder.TryCreateRadiusLawRound(first, second, origin, origin.Along(axis, length), weighted,
                out var fitted, 5e-7)).IsTrue();
            surface = fitted!.Surface;
            bound = fitted.EnvelopeErrorBound;
        }
        else
        {
            await Assert.That(ExactRoundBuilder.TryCreateSplineRadiusRound(first, second, origin, origin.Along(axis, length), law,
                out var fitted, 5e-7)).IsTrue();
            surface = fitted!.Surface;
            bound = fitted.EnvelopeErrorBound;
        }
        foreach (var fraction in new[] { .249, .25, (.25 + near) * .5, near, .251 })
        {
            var (radius, derivative) = general ? weighted.EvaluateWithDerivative(fraction) : law.EvaluateWithDerivative(fraction);
            var expected = TouchCirclePoint(origin.Along(axis, length * fraction), axis, n0, n1, n0.Add(n1), radius,
                derivative / length, .41);
            await Close(surface.Evaluate(length * fraction, .41).OffsetFrom(expected).Length, 0, bound);
        }
    }

    [Test]
    public async Task Should_refuse_a_fold_and_a_round_without_side_clearance()
    {
        var origin = default(Point3d);
        var first = new RollingBallSupport(new PlanarSurface3d(origin, new(0, 1, 0), new(0, 0, 1)), 1);
        var second = new RollingBallSupport(new PlanarSurface3d(origin, new(0, 0, 1), new(1, 0, 0)), 1);
        await Assert.That(ExactRoundBuilder.TryCreateCubicRadiusRound(first, second, origin, new(0, 0, 2), new(1, 1, 8, 8),
            out _)).IsFalse();
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        await Assert.That(ExactRoundBuilder.TryRoundEdge(box, new BrepEdgeId(0), new CubicRadiusLaw(1, 2, 11, 10), out _)).IsFalse();
    }

    [Test]
    public async Task Should_keep_a_stationary_cap_when_the_other_end_needs_a_subulp_extension()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 28, 16, 17);
        var id = new BrepEdgeId(0);
        var law = new CubicRadiusLaw(2, 2, 3, Math.BitDecrement(3));
        await Assert.That(ExactRoundBuilder.TryRoundEdge(box, id, law, out var rounded)).IsTrue();
        var record = BrepConverter.ToRecord(rounded!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var wall = rounded!.Faces.ToArray().Single(face => face.Surface.DegreeV == 8);
        var degrees = rounded.Loops[wall.Loops[0].Index].Edges.ToArray()
            .Select(use => ((BSplineCurve)rounded.GetEdge(use.Edge).Curve).Degree).Order().ToArray();
        await Assert.That(degrees.SequenceEqual([2, 3, 8, 8])).IsTrue();
    }

    private static double IntegrateExactCut(double start, double end)
    {
        // Integrate the flux of (0, y/2, z/2) over the true touch-circle envelope.
        // The original planes and the two end planes have zero flux in this field.
        const double length = 20;
        var change = end - start;
        var volume = 0d;
        foreach (var along in GaussLegendreRule.GetNodes(32))
        {
            var u = along.MapTo(0, 1);
            var t = u.Location;
            var radius = start + change * t * t * (3 - 2 * t);
            var slope = 6 * change * t * (1 - t) / length;
            var acceleration = 6 * change * (1 - 2 * t) / (length * length);
            var motion = new Vector3d(1, slope, slope);
            var motionDerivative = new Vector3d(0, acceleration, acceleration);
            var speed = motion.Length;
            var axis = motion.Divide(speed);
            var speedDerivative = axis.Dot(motionDerivative);
            var axisDerivative = motionDerivative.Subtract(axis.Scale(speedDerivative)).Divide(speed);
            var tilt = slope / speed;
            var tiltDerivative = (acceleration - tilt * speedDerivative) / speed;
            var sectionScale = Math.Sqrt(1 - tilt * tilt);
            var scaleDerivative = -tilt * tiltDerivative / sectionScale;
            var first = axis.Scale(tilt).Add(new(0, -1, 0)).Divide(sectionScale);
            var firstDerivative = axis.Scale(tiltDerivative).Add(axisDerivative.Scale(tilt)).Subtract(first.Scale(scaleDerivative)).Divide(sectionScale);
            var second = axis.Cross(first);
            var secondDerivative = axisDerivative.Cross(first).Add(axis.Cross(firstDerivative));
            var cosine = -tilt * tilt / (sectionScale * sectionScale);
            var angle = Math.Acos(cosine);
            var angleDerivative = 2 * tilt * tiltDerivative / (Math.Pow(sectionScale, 4) * Math.Sin(angle));
            var center = new Point3d(length * t, radius, radius).Along(axis, -radius * tilt);
            var centerDerivative = motion.Subtract(axis.Scale(slope * tilt + radius * tiltDerivative)).Subtract(axisDerivative.Scale(radius * tilt));
            var sectionRadius = radius * sectionScale;
            var radiusDerivative = slope * sectionScale + radius * scaleDerivative;
            foreach (var across in GaussLegendreRule.GetNodes(24))
            {
                var v = across.MapTo(0, 1);
                var (sin, cos) = Math.SinCos(angle * v.Location);
                var radial = first.Scale(cos).Add(second.Scale(sin));
                var angular = first.Scale(-sin).Add(second.Scale(cos));
                var point = center.Along(radial, sectionRadius);
                var du = centerDerivative.Add(radial.Scale(radiusDerivative)).Add(firstDerivative.Scale(cos * sectionRadius))
                    .Add(secondDerivative.Scale(sin * sectionRadius)).Add(angular.Scale(sectionRadius * v.Location * angleDerivative));
                var dv = angular.Scale(sectionRadius * angle);
                volume += new Vector3d(0, point.Y / 2, point.Z / 2).Dot(du.Cross(dv)) * length * u.Weight * v.Weight;
            }
        }
        return volume;
    }

    private static async Task CheckSharedRails(Brep body)
    {
        var faces = body.Faces.ToArray();
        var wall = faces.Single(face => face.Surface.DegreeV > 2);
        var count = 0;
        foreach (var use in body.Loops[wall.Loops[0].Index].Edges.ToArray())
        {
            var edge = body.GetEdge(use.Edge);
            if (edge.Curve is not BSplineCurve rail || rail.Degree != wall.Surface.DegreeV)
                continue;
            count++;
            var plane = faces.Single(face => face != wall && body.Loops[face.Loops[0].Index].Edges.ToArray().Any(item => item.Edge == use.Edge));
            var mate = body.Loops[plane.Loops[0].Index].Edges.ToArray().Single(item => item.Edge == use.Edge);
            await Assert.That(mate.IsReversed).IsNotEqualTo(use.IsReversed);
            foreach (var f in new[] { .19, .54, .78 })
            {
                var t = edge.Interval.Evaluate(f);
                var point = edge.Curve.Evaluate(t);
                var a = await Lift(wall, use, t, point);
                var b = await Lift(plane, mate, t, point);
                await Close(a.Dot(b), 1, 1e-10);
            }
        }
        await Assert.That(count).IsEqualTo(2);

        static async Task<Vector3d> Lift(BrepFace face, BrepEdgeUse use, double t, Point3d point)
        {
            var uv = use.ParameterCurve.Evaluate(t);
            var u = Math.Clamp(uv.X, face.Surface.DomainU.Start, face.Surface.DomainU.End);
            var v = Math.Clamp(uv.Y, face.Surface.DomainV.Start, face.Surface.DomainV.End);
            var (at, du, dv) = face.Surface.EvaluateWithDerivatives(u, v);
            await Close(at.OffsetFrom(point).Length, 0, 1e-9);
            await Assert.That(du.Cross(dv).TryNormalizeDirection(out var normal)).IsTrue();
            return normal;
        }
    }

    private static async Task CheckPlanarEndCuts(Brep body, Frame3d frame, double length, CubicRadiusLaw? law)
    {
        var faces = body.Faces.ToArray();
        var wall = faces.Single(face => face.Surface.DegreeV > 2);
        var count = 0;
        foreach (var use in body.Loops[wall.Loops[0].Index].Edges.ToArray())
        {
            var edge = body.GetEdge(use.Edge);
            if (edge.Curve is not BSplineCurve { Degree: 3 } section)
                continue;
            count++;
            var planar = faces.Single(face => face != wall && body.Loops[face.Loops[0].Index].Edges.ToArray().Any(item => item.Edge == use.Edge));
            var mate = body.Loops[planar.Loops[0].Index].Edges.ToArray().Single(item => item.Edge == use.Edge);
            await Assert.That(mate.IsReversed).IsNotEqualTo(use.IsReversed);
            var cap = frame.ToLocal(section.ControlPoints[0]).X < length / 2 ? 0 : length;
            foreach (var control in section.ControlPoints.ToArray())
                await Close(frame.ToLocal(control).X, cap, 1e-12);
            var middle = use.ParameterCurve.Evaluate(.5);
            await Assert.That(Math.Abs(middle.Y - use.ParameterCurve.Evaluate(0).Y)).IsGreaterThan(.001);
            for (var i = 0; i <= 64; i++)
            {
                var t = i / 64d;
                var point = edge.Curve.Evaluate(t);
                var uv = use.ParameterCurve.Evaluate(t);
                var flat = mate.ParameterCurve.Evaluate(t);
                var capPoint = planar.Surface.Evaluate(Math.Clamp(flat.X, planar.Surface.DomainU.Start, planar.Surface.DomainU.End),
                    Math.Clamp(flat.Y, planar.Surface.DomainV.Start, planar.Surface.DomainV.End));
                await Close(wall.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length, 0, 5e-7);
                await Close(capPoint.OffsetFrom(point).Length, 0, 1e-9);
            }
            if (law is { } cubic)
            {
                var low = cap - 1;
                var high = cap + 1;
                for (var i = 0; i < 55; i++)
                {
                    var s = (low + high) / 2;
                    if (ExactMidpoint(s, length, cubic).X < cap)
                        low = s;
                    else
                        high = s;
                }
                var exact = ExactMidpoint((low + high) / 2, length, cubic);
                await Close(frame.ToLocal(section.Evaluate(.5)).OffsetFrom(exact).Length, 0, 1e-6);
            }
        }
        await Assert.That(count).IsEqualTo(2);

        static Point3d ExactMidpoint(double station, double length, CubicRadiusLaw law)
        {
            var t = station / length;
            var c = 1 - t;
            var r = c * c * c * law.Start + 3 * c * c * t * law.FirstControl + 3 * c * t * t * law.SecondControl + t * t * t * law.End;
            var rate = 3 * (c * c * (law.FirstControl - law.Start) + 2 * c * t * (law.SecondControl - law.FirstControl) +
                t * t * (law.End - law.SecondControl)) / length;
            return TouchCirclePoint(new(station, 0, 0), new(1, 0, 0), new(0, 1, 0), new(0, 0, 1), new(0, 1, 1), r, rate, .5);
        }
    }

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
