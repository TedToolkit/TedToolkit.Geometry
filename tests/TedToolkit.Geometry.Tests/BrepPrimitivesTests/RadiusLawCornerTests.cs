using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class RadiusLawCornerTests
{
    private const string Fixture = "radius_law_corners";
    private const string ReferenceVariable = "TEDTOOLKIT_RADIUS_LAW_CORNERS_SOLIDCORE_REFERENCE";

    [Test]
    public async Task Should_match_the_wr685_sphere_zone_control_net_and_arcs()
    {
        Point3d center = new(10, 18, 18), start = new(10, 20, 18), end = new(10, 18, 20);
        Point3d first = new(9.8362146258571865, 19.409463435357033, 19.409463435357033);
        Point3d last = new(10.163785374142813, 19.409463435357033, 19.409463435357033);
        var reference = await SolidCoreReference.ReadObservations(Fixture, ReferenceVariable);
        var net = reference["sphere-zone"];
        await Assert.That(BSplineSurface.TryCreateSphericalZone(center, 2, start, end, first, last, out var surface)).IsTrue();
        var sector = surface!;
        await Assert.That((sector.DegreeU, sector.DegreeV, sector.ControlPointCountU, sector.ControlPointCountV))
            .IsEqualTo((2, 2, 3, 3));
        for (var i = 0; i < 9; i++)
        {
            var point = new Point3d(net[4 * i], net[4 * i + 1], net[4 * i + 2]);
            await Close(sector.ControlPoints[i].OffsetFrom(point).Length, 0, 2e-13);
            await Close(sector.Weights[i], net[4 * i + 3], 2e-13);
        }
        for (var i = 0; i <= 8; i++)
        for (var j = 0; j <= 8; j++)
        {
            var point = sector.Evaluate(i / 8d, j / 8d);
            var radial = point.OffsetFrom(center);
            await Close(radial.Length, 2, 2e-13);
            if (i == 0)
                await Close(radial.Dot(new(1, .2, .2)), .4, 2e-13);
            if (i == 8)
                await Close(radial.Dot(new(1, -.2, -.2)), -.4, 2e-13);
            if (j == 0 || j == 8)
                await Close(point.OffsetFrom(j == 0 ? start : end).Length, 0, 2e-13);
        }
        var normal = new Vector3d(1, .2, .2);
        var opposite = center.Along(normal, .8 / normal.LengthSquared).Along(first.OffsetFrom(center), -1);
        await Assert.That(BSplineSurface.TryCreateSphericalZone(center, 2, start, end, first, opposite, out _)).IsFalse();
        await Assert.That(BSplineSurface.TryCreateSphericalZone(center, 2, start, start, first, last, out _)).IsFalse();
    }

    [Test]
    [Arguments(0d, false, true)]
    [Arguments(2.5e-7, false, true)]
    [Arguments(5e-7, false, true)]
    [Arguments(5.1e-7, false, false)]
    [Arguments(5.4e-7, true, false)]
    [Arguments(1e-6, true, false)]
    public async Task Should_apply_solidcore_pole_and_weight_limits(double halfSeparation, bool accepts, bool coincidentPoles)
    {
        // sphere_zone classifies squared distances at or below EFF_ZERO as ZoneEndsCoincide.
        // At zero separation the #13790 all-coincident input may be rotated on the same unit sphere.
        var z = Math.Sqrt(1 - halfSeparation * halfSeparation);
        var y = halfSeparation / 2;
        Point3d start = new(halfSeparation, 0, z), end = new(-halfSeparation, 0, z);
        Point3d first = new(0, 0, 1), last = new(0, y, Math.Sqrt(1 - y * y));
        var accepted = BSplineSurface.TryCreateSphericalZoneWithRefusal(default, 1, start, end, first, last,
            out var surface, out var refusal);
        await Assert.That(accepted).IsEqualTo(accepts);
        await Assert.That(BSplineSurface.TryCreateSphericalZone(default, 1, start, end, first, last, out _)).IsEqualTo(accepts);
        if (!accepts)
        {
            await Assert.That(surface).IsNull();
            if (coincidentPoles)
                await Assert.That(refusal).IsEqualTo(new SphericalZonePoleRefusal(2 * halfSeparation));
            else
                await Assert.That(refusal).IsNull(); // The 5.1e-7 case clears the pole test but fails the weight floor.
            return;
        }

        await Assert.That(refusal).IsNull();
        if (surface is null)
            throw new InvalidOperationException("The poles above the limit should admit a zone.");
        await Assert.That(surface.Weights.ToArray().Min()).IsGreaterThan(1e-12);
        await Close(surface.Evaluate(.5, 0).OffsetFrom(start).Length, 0, 2e-13);
        await Close(surface.Evaluate(.5, 1).OffsetFrom(end).Length, 0, 2e-13);
        await Close(surface.Evaluate(.5, .5).OffsetFrom(default).Length, 1, 2e-13);
    }

    [Test]
    [Arguments("dip")]
    [Arguments("quadratic-dip")]
    [Arguments("peak")]
    [Arguments("mixed")]
    [Arguments("nonaffine-dip")]
    [Arguments("nonaffine-peak")]
    [Arguments("rational-dip")]
    [Arguments("rational-peak")]
    public async Task Should_build_the_wr685_balls_union_with_closed_topology(string name)
    {
        const double length = 20;
        const double modelTolerance = 1e-7;
        var peak = name.EndsWith("peak", StringComparison.Ordinal);
        var size = peak ? new Vector3d(10, 20, 30) : new(20, 20, 20);
        Point3d start = peak ? new(10, 0, 30) : new(0, 20, 20);
        Point3d end = peak ? new(10, 20, 30) : new(20, 20, 20);
        RadiusLawStation[] law = name switch
        {
            "peak" or "nonaffine-peak" or "rational-peak" => [new(0, 2), new(.5, 3), new(1, 2)],
            "mixed" => [new(0, 4), new(.25, 2), new(.75, 4), new(1, 2)],
            _ => [new(0, 4), new(.5, 2), new(1, 4)]
        };
        double[]? quadraticMidpoints = name switch
        {
            "nonaffine-dip" or "rational-dip" => [3.25, 2.75],
            "nonaffine-peak" or "rational-peak" => [2.35, 2.76],
            _ => null
        };
        double[]? weights = name.StartsWith("rational-", StringComparison.Ordinal) ? [1, .99, 1, 1.01, 1] : null;
        var nonlinear = quadraticMidpoints is not null;
        var frame = Frame3d.Identity;
        if (name is "quadratic-dip" or "mixed" or "nonaffine-dip")
            await Assert.That(Frame3d.TryCreate(new(3, -2, 7), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var box = BrepPrimitives.CreateBox(frame, size.X, size.Y, size.Z);
        var pick = frame.ToWorld(start.Along(end.OffsetFrom(start), .5));
        var edge = new BrepEdgeId(Array.FindIndex(box.Edges.ToArray(), candidate =>
            candidate.Curve.Evaluate(candidate.Interval.Evaluate(.5)).OffsetFrom(pick).Length < 1e-8));
        await Assert.That(edge.Index).IsGreaterThanOrEqualTo(0);
        var atStart = frame.ToLocal(box.GetVertex(box.GetEdge(edge).StartVertex!.Value).Point);
        var forward = atStart.OffsetFrom(start).Length < 1e-8;
        var onEdge = forward ? law :
            law.Reverse().Select(station => station with { Fraction = 1 - station.Fraction }).ToArray();
        var reference = await SolidCoreReference.ReadObservations(Fixture, ReferenceVariable);
        double[]? quadraticControls = nonlinear
            ? [law[0].Radius, quadraticMidpoints![0], law[1].Radius, quadraticMidpoints[1], law[2].Radius]
            : name == "quadratic-dip" ? [4, 3, 2, 3, 4] : null;
        if (quadraticControls is not null && !forward)
            Array.Reverse(quadraticControls);
        SplineRadiusLaw spline;
        if (quadraticControls is not null)
        {
            var source = new BSplineCurve(2, quadraticControls.Select(r => new Point3d(r, 0, 0)).ToArray(),
                [0, 0, 0, .5, .5, 1, 1, 1], forward ? weights : weights?.Reverse().ToArray());
            // Refinement leaves the native peak geometry unchanged and makes both
            // fitted parameter trims cross an interior knot near the corner.
            if (name == "nonaffine-peak")
                source = source.InsertKnots([.4985, .5015]);
            spline = new(2, source.ControlPoints.ToArray().Select(point => point.X).ToArray(), source.Knots, source.Weights);
        }
        else
        {
            spline = new(1, law.Select(station => station.Radius).ToArray(),
                new[] { 0d }.Concat(law.Select(station => station.Fraction)).Append(1).ToArray());
        }
        await Assert.That(spline.CornerFractions.ToArray().SequenceEqual(reference[$"{name}-corners"])).IsTrue();
        Brep? rounded;
        var success = quadraticControls is not null
            ? ExactRoundBuilder.TryRoundEdgeWithRadiusLaw(box, edge, spline, out rounded, modelTolerance)
            : ExactRoundBuilder.TryRoundEdgeWithRadiusStations(box, edge, onEdge, out rounded, modelTolerance);
        await Assert.That(success).IsTrue();
        var body = rounded!;
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var native = reference[name];
        double[] topology = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(topology.SequenceEqual(native[..4])).IsTrue();
        var ballCount = peak ? 0 : 1;
        await Assert.That(body.Faces.ToArray().Count(face => face.SurfaceLabel is BallPatchLabel)).IsEqualTo(ballCount);
        await VerifyJunctions(body, ballCount, peak || name == "mixed" ? 1 : 0, nonlinear ? modelTolerance : 2e-10,
            requireKnotCrossings: name == "nonaffine-peak");
        if (nonlinear)
            await VerifyCurvedContactRails(body, 2 * (law.Length - 1));
        foreach (var face in body.Faces.ToArray().Where(face => face.Surface.DegreeU == 2))
        for (var i = 1; i <= 5; i++)
        for (var j = 1; j <= 5; j++)
        {
            var across = i / 6d;
            var along = j / 6d;
            if (face.SurfaceLabel is not BallPatchLabel)
            {
                var edges = body.Loops[face.Loops[0].Index].Edges.ToArray();
                var low = edges[0].ParameterCurve.Evaluate(across).Y;
                var high = edges[2].ParameterCurve.Evaluate(across).Y;
                along = low + (high - low) * along;
            }
            var local = frame.ToLocal(face.Surface.Evaluate(across, along));
            var axial = peak ? local.Y : local.X;
            var y = peak ? size.X - local.X : size.Y - local.Y;
            var z = size.Z - local.Z;
            var residual = weights is null ? BallsResidual(axial, y, z, length, law, quadraticMidpoints) :
                RationalBallsResidual(axial, y, z, length, law, quadraticMidpoints!, weights);
            await Close(residual, 0, nonlinear ? 5e-7 : 2e-10);
        }

        var measures = BrepOperations.Measure(record, 1e-8);
        await Close(measures.SurfaceArea, native[7], .004);
        await Close(measures.Volume, native[8], .004);
        var cut = size.X * size.Y * size.Z - measures.Volume;
        var expectedCut = name switch
        {
            "peak" => 27.093683,
            "mixed" => 38.818277,
            "nonaffine-dip" => 39.56876533935,
            "nonaffine-peak" => 27.5084948185,
            "rational-dip" => 39.55568909275,
            "rational-peak" => 27.51745799667,
            _ => 39.542073
        };
        await Close(cut, expectedCut, .001);
        if (weights is null)
            await Close(cut, IntegrateBallsUnion(length, law, quadraticMidpoints), 2e-4);
        var samples = reference[$"{name}-samples"];
        for (var i = 0; i < samples.Length; i += 3)
        {
            var p = frame.ToWorld(new Point3d(samples[i], samples[i + 1], samples[i + 2]));
            var witness = body.ClosestPointTo(p, 1e-7);
            await Assert.That(witness.HasValue).IsTrue();
            await Close(witness!.Value.Distance, 0, 1e-4);
        }

        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.01) { RefineSurfaceInterior = true });
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        var nativeMesh = reference[$"{name}-mesh"];
        await Assert.That((observed.OpenEdges, observed.InvalidEdges, observed.Euler)).IsEqualTo((0, 0, 2));
        await Close(observed.Area, nativeMesh[5], 1.5);
        await Close(observed.Volume, nativeMesh[6], 1.5);
        var file = StepPartWriter.Write([new(record)]);
        var step = StepPart21.Parse(file.Text);
        var representation = step.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
        var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
        var restored = new StepGeometryReader(step, context).ReadSolid(file.Bodies.Single().Solids.Single());
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(restored, validateTopology: true).IsManifoldSolid).IsTrue();
        var exchange = BrepOperations.Measure(restored, 1e-8);
        await Close(exchange.SurfaceArea, measures.SurfaceArea, 1e-5);
        await Close(exchange.Volume, measures.Volume, 1e-5);
    }

    [Test]
    public async Task Should_fit_a_spline_with_a_repeated_knot_when_its_one_sided_slopes_match()
    {
        var law = new SplineRadiusLaw(3, [1, 1.3, 1.9, 2.3, 2.7, 3.5, 3.7],
            [0, 0, 0, 0, .5, .5, .5, 1, 1, 1, 1]);
        await Assert.That(law.CornerFractions.IsEmpty).IsTrue();
        var first = law.EvaluateWithDerivative(.5, SplineKnotSide.Left);
        var last = law.EvaluateWithDerivative(.5, SplineKnotSide.Right);
        await Close(first.Radius, last.Radius, 1e-15);
        await Close(first.Derivative, last.Derivative, 5e-15);

        var origin = default(Point3d);
        var one = new RollingBallSupport(new PlanarSurface3d(origin, new(0, 1, 0), new(0, 0, 1)), law.Start);
        var two = new RollingBallSupport(new PlanarSurface3d(origin, new(0, 0, 1), new(1, 0, 0)), law.Start);
        await Assert.That(ExactRoundBuilder.TryCreateRadiusLawRound(one, two, origin, new(0, 0, 20), law, out var patch)).IsTrue();
        var surface = patch!.Surface;
        foreach (var station in new[] { 4d, 10d, 16d })
        {
            var (radius, _) = law.EvaluateWithDerivative(station / 20);
            await Close(surface.Evaluate(station, 0).OffsetFrom(new(0, radius, station)).Length, 0, 1e-10);
            await Close(surface.Evaluate(station, 1).OffsetFrom(new(radius, 0, station)).Length, 0, 1e-10);
        }
    }

    private static async Task VerifyJunctions(Brep body, int ballCount, int peakCount, double tolerance, bool requireKnotCrossings)
    {
        var uses = new Dictionary<BrepEdgeId, List<(BrepFace Face, BrepEdgeUse Use)>>();
        foreach (var face in body.Faces.ToArray().Where(face => face.Surface.DegreeU == 2))
        foreach (var use in body.Loops[face.Loops[0].Index].Edges.ToArray())
        {
            if (!uses.TryGetValue(use.Edge, out var list))
                uses.Add(use.Edge, list = []);
            list.Add((face, use));
        }
        var paired = uses.Where(pair => pair.Value.Count == 2).ToArray();
        await Assert.That(paired.Length).IsEqualTo(2 * ballCount + peakCount);
        foreach (var (id, connections) in paired)
        {
            var a = connections[0];
            var b = connections[1];
            var edge = body.GetEdge(id);
            await Assert.That(a.Use.IsReversed).IsNotEqualTo(b.Use.IsReversed);
            if (requireKnotCrossings)
            {
                await Assert.That(CrossesKnot(a)).IsTrue();
                await Assert.That(CrossesKnot(b)).IsTrue();
            }
            foreach (var t in new[] { .2, .5, .8 })
            {
                var point = edge.Curve.Evaluate(t);
                var first = await Lift(a, t, point);
                var last = await Lift(b, t, point);
                if (a.Face.SurfaceLabel is BallPatchLabel || b.Face.SurfaceLabel is BallPatchLabel)
                    await Close(first.Dot(last), 1, 2e-12);
                else
                    await Assert.That(first.Dot(last)).IsLessThan(.999999);
            }
        }

        static bool CrossesKnot((BrepFace Face, BrepEdgeUse Use) side)
        {
            var end = side.Use.ParameterCurve.Evaluate(0).Y;
            var middle = side.Use.ParameterCurve.Evaluate(.5).Y;
            return side.Face.Surface.KnotsV.ToArray().Any(knot => Math.Min(end, middle) < knot && knot < Math.Max(end, middle));
        }

        async Task<Vector3d> Lift((BrepFace Face, BrepEdgeUse Use) side, double t, Point3d reference)
        {
            var uv = side.Use.ParameterCurve.Evaluate(t);
            var (point, u, v) = side.Face.Surface.EvaluateWithDerivatives(uv.X, uv.Y);
            await Close(point.OffsetFrom(reference).Length, 0, tolerance);
            await Assert.That(u.Cross(v).TryNormalizeDirection(out var normal)).IsTrue();
            return normal;
        }
    }

    private static async Task VerifyCurvedContactRails(Brep body, int expected)
    {
        var faces = body.Faces.ToArray();
        var count = 0;
        foreach (var band in faces.Where(face => face.Surface.DegreeV > 3))
        foreach (var use in body.Loops[band.Loops[0].Index].Edges.ToArray())
        {
            var edge = body.GetEdge(use.Edge);
            if (edge.Curve is not BSplineCurve rail || rail.Degree != band.Surface.DegreeV)
                continue;
            count++;
            var side = faces.Single(face => face.Surface.DegreeU == 1 && face.Surface.DegreeV == 1 &&
                body.Loops[face.Loops[0].Index].Edges.ToArray().Any(other => use.Edge == other.Edge));
            var mate = body.Loops[side.Loops[0].Index].Edges.ToArray().Single(other => use.Edge == other.Edge);
            await Assert.That(mate.IsReversed).IsNotEqualTo(use.IsReversed);
            foreach (var fraction in new[] { .2, .5, .8 })
            {
                var t = edge.Interval.Evaluate(fraction);
                var point = rail.Evaluate(t);
                var a = await Lift(band, use, t, point);
                var b = await Lift(side, mate, t, point);
                await Close(a.Dot(b), 1, 1e-10);
            }
        }
        await Assert.That(count).IsEqualTo(expected);

        static async Task<Vector3d> Lift(BrepFace face, BrepEdgeUse use, double t, Point3d expected)
        {
            var uv = use.ParameterCurve.Evaluate(t);
            var u = Math.Clamp(uv.X, face.Surface.DomainU.Start, face.Surface.DomainU.End);
            var v = Math.Clamp(uv.Y, face.Surface.DomainV.Start, face.Surface.DomainV.End);
            var (point, du, dv) = face.Surface.EvaluateWithDerivatives(u, v);
            await Close(point.OffsetFrom(expected).Length, 0, 1e-9);
            await Assert.That(du.Cross(dv).TryNormalizeDirection(out var normal)).IsTrue();
            return normal;
        }
    }

    private static double BallsResidual(double axial, double y, double z, double length, RadiusLawStation[] law,
        double[]? quadraticMidpoints)
    {
        // |P - C(s)|² - r(s)² is the squared distance from (axial,y+z)
        // to the law graph at station s, minus 2yz. Minimize on every segment
        // and on the two exterior continuations used by the end cuts.
        var minimum = double.PositiveInfinity;
        Span<double> roots = stackalloc double[3];
        Span<double> coefficients = stackalloc double[4];
        for (var i = 1; i < law.Length; i++)
        {
            var a = law[i - 1];
            var b = law[i];
            var dt = (b.Fraction - a.Fraction) * length;
            var x0 = length * a.Fraction - axial;
            var y0 = a.Radius - y - z;
            var lo = i == 1 ? double.NegativeInfinity : 0;
            var hi = i == law.Length - 1 ? double.PositiveInfinity : 1;
            var dr = quadraticMidpoints is null ? b.Radius - a.Radius : 2 * (quadraticMidpoints[i - 1] - a.Radius);
            var bend = b.Radius - a.Radius - dr;
            if (bend == 0)
            {
                var nearest = Math.Clamp(-(x0 * dt + y0 * dr) / (dt * dt + dr * dr), lo, hi);
                minimum = Math.Min(minimum, Distance(nearest));
                continue;
            }
            coefficients[0] = x0 * dt + y0 * dr;
            coefficients[1] = dt * dt + dr * dr + 2 * y0 * bend;
            coefficients[2] = 3 * dr * bend;
            coefficients[3] = 2 * bend * bend;
            var count = PolynomialRoots.Solve(coefficients, roots);
            minimum = Math.Min(minimum, Math.Min(Distance(0), Distance(1)));
            foreach (var root in roots[..count])
                if (lo <= root && root <= hi)
                    minimum = Math.Min(minimum, Distance(root));

            double Distance(double t)
            {
                var ds = x0 + dt * t;
                var offset = y0 + t * (dr + t * bend);
                return ds * ds + offset * offset;
            }
        }
        return minimum - 2 * y * z;
    }

    internal static double IntegrateBallsUnion(double length, RadiusLawStation[] law, double[]? quadraticMidpoints)
    {
        var volume = 0d;
        const int cells = 12;
        for (var i = 1; i < law.Length; i++)
        {
            var start = law[i - 1].Fraction * length;
            var span = law[i].Fraction * length - start;
            var step = span / cells;
            for (var cell = 0; cell < cells; cell++)
            foreach (var along in GaussLegendreRule.GetNodes(24))
            foreach (var across in GaussLegendreRule.GetNodes(28))
            {
                var x = along.MapTo(start + cell * step, start + (cell + 1) * step);
                var v = across.MapTo(0, Math.PI / 2);
                // The sine-squared change of variable resolves the square-root
                // behavior of the union where the cut meets either supporting side.
                var (sin, cos) = Math.SinCos(v.Location);
                var y = sin * sin;
                var z = cos * cos;
                var low = 0d;
                var t = (x.Location - start) / span;
                var a = law[i - 1].Radius;
                var b = law[i].Radius;
                var high = quadraticMidpoints is null ? a + t * (b - a) :
                    (1 - t) * ((1 - t) * a + 2 * t * quadraticMidpoints[i - 1]) + t * t * b;
                for (var iteration = 0; iteration < 48; iteration++)
                {
                    var r = (low + high) * .5;
                    if (BallsResidual(x.Location, r * y, r * z, length, law, quadraticMidpoints) > 0)
                        low = r;
                    else
                        high = r;
                }
                volume += high * high * sin * cos * x.Weight * v.Weight;
            }
        }
        return volume;
    }

    private static double RationalBallsResidual(double axial, double y, double z, double length, RadiusLawStation[] law,
        double[] midpoints, double[] weights)
    {
        var minimum = double.PositiveInfinity;
        var reach = law.Max(station => station.Radius) + y + z;
        for (var i = 1; i < law.Length; i++)
        {
            var a = law[i - 1];
            var b = law[i];
            var start = a.Fraction * length;
            var width = (b.Fraction - a.Fraction) * length;
            var w0 = weights[2 * i - 2];
            var w1 = weights[2 * i - 1];
            var w2 = weights[2 * i];
            var low = i == 1 ? Math.Min(0, (axial - reach - start) / width) : 0;
            var high = i == law.Length - 1 ? Math.Max(1, (axial + reach - start) / width) : 1;
            minimum = Math.Min(minimum, Math.Min(Distance(low), Distance(high)));
            // Bracket each local minimum of the distance to the exact rational
            // radius graph. This oracle uses the authored control values directly.
            const int cells = 12;
            var step = (high - low) / cells;
            minimum = Math.Min(minimum, Math.Min(Refine(low, low + step), Refine(high - step, high)));
            var previous = Distance(low);
            var current = Distance(low + step);
            for (var cell = 1; cell < cells; cell++)
            {
                var next = Distance(low + (cell + 1) * step);
                if (current <= previous && current <= next)
                    minimum = Math.Min(minimum, Refine(low + (cell - 1) * step, low + (cell + 1) * step));
                previous = current;
                current = next;
            }

            double Refine(double left, double right)
            {
                for (var iteration = 0; iteration < 45; iteration++)
                {
                    var p = left + (right - left) / 3;
                    var q = right - (right - left) / 3;
                    if (Distance(p) < Distance(q))
                        right = q;
                    else
                        left = p;
                }
                return Distance((left + right) / 2);
            }

            double Distance(double t)
            {
                var s = 1 - t;
                var p = s * s * w0;
                var q = 2 * s * t * w1;
                var r = t * t * w2;
                var radius = (p * a.Radius + q * midpoints[i - 1] + r * b.Radius) / (p + q + r);
                var dx = start + width * t - axial;
                var dr = radius - y - z;
                return dx * dx + dr * dr;
            }
        }
        return minimum - 2 * y * z;
    }

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
