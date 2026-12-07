using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class LinearRadiusRoundTests
{
    [Test]
    [Arguments("increasing", 12d, 8d, 10d, 1.1, 2.7)]
    [Arguments("decreasing", 14d, 7d, 9d, 3d, 1.2)]
    public async Task Should_round_a_box_edge_with_a_linear_radius_and_match_the_native_law(
        string name, double length, double width, double height, double start, double end)
    {
        var observations = await SolidCoreReference.ReadObservations("linear_radius_rounds", "TEDTOOLKIT_LINEAR_RADIUS_ROUNDS_SOLIDCORE_REFERENCE");
        var frame = Frame3d.Identity;
        if (name == "decreasing")
            await Assert.That(Frame3d.TryCreate(new(2, -6, 9), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var source = BrepPrimitives.CreateBox(frame, length, width, height);
        if (name == "decreasing")
            source = BrepConverter.ToKernel(RoundTripStep(BrepConverter.ToRecord(source)), validateTopology: true);
        var pick = frame.ToWorld(new Point3d(length / 2, 0, 0));
        var edge = new BrepEdgeId(Array.FindIndex(source.Edges.ToArray(), candidate =>
            candidate.Curve.Evaluate(candidate.Interval.Evaluate(.5)).OffsetFrom(pick).Length < 1e-7));
        await Assert.That(edge.Index).IsGreaterThanOrEqualTo(0);
        var first = source.GetVertex(source.GetEdge(edge).StartVertex!.Value).Point;
        var forward = frame.ToLocal(first).X < length / 2;
        await Assert.That(ExactRoundBuilder.TryRoundEdge(source, edge, forward ? start : end, forward ? end : start, out var rounded)).IsTrue();
        var body = rounded!;
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var topology = observations[name];
        double[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(topology[..4].SequenceEqual(counts)).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(record.Faces.Count(face => face.SurfaceLabel is ConeSurfaceRecord)).IsEqualTo(1);
        await CheckRoundBoundaries(body);

        var radiusRate = (end - start) / length;
        var (cutArea, envelopeLength) = IntegrateRightAngleEnvelope(radiusRate);
        var area = 2 * (length * width + length * height + width * height) - cutArea * (start * start + end * end) +
            (envelopeLength - 2) * length * (start + end) / 2;
        var volume = length * width * height - cutArea * length * (start * start + start * end + end * end) / 3;
        var measured = BrepOperations.Measure(record, 1e-9);
        await Near(measured.SurfaceArea, area, 1e-7);
        await Near(measured.Volume, volume, 1e-7);
        await Near(measured.SurfaceArea, topology[7], 1e-8);
        await Near(measured.Volume, topology[8], 1e-9);

        var vertices = observations[$"{name}-vertices"];
        await Assert.That(vertices.Length).IsEqualTo(3 * record.Vertices.Length);
        for (var i = 0; i < vertices.Length; i += 3)
        {
            var point = frame.ToWorld(new Point3d(vertices[i], vertices[i + 1], vertices[i + 2]));
            await Near(body.Vertices.ToArray().Min(vertex => vertex.Point.OffsetFrom(point).Length), 0, 1e-7);
        }
        var samples = observations[$"{name}-samples"];
        for (var i = 0; i < samples.Length; i += 3)
        {
            var point = frame.ToWorld(new Point3d(samples[i], samples[i + 1], samples[i + 2]));
            var closest = body.ClosestPointTo(point, 1e-7);
            await Assert.That(closest.HasValue).IsTrue();
            await Near(closest!.Value.Distance, 0, 2e-4);
        }

        foreach (var fraction in new[] { .12, .41, .76 })
        {
            var r = start + fraction * (end - start);
            var center = new Point3d(length * fraction, r, r);
            var motion = new Vector3d(1, radiusRate, radiusRate);
            var offset = motion.Scale(-radiusRate / motion.LengthSquared);
            var nearEdge = new Vector3d(0, -1, -1);
            var perpendicular = nearEdge.Subtract(motion.Scale(nearEdge.Dot(motion) / motion.LengthSquared));
            var point = frame.ToWorld(center.Along(offset.Add(perpendicular.Scale(Math.Sqrt(1 - offset.LengthSquared) / perpendicular.Length)), r));
            var closest = body.ClosestPointTo(point, 1e-8);
            await Assert.That(closest.HasValue).IsTrue();
            await Near(closest!.Value.Distance, 0, 2e-8);
        }

        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.005) { RefineSurfaceInterior = true });
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        var nativeMesh = observations[$"{name}-mesh"];
        await Assert.That((observed.OpenEdges, observed.InvalidEdges, observed.Euler)).IsEqualTo((0, 0, 2));
        await Near(observed.Area, nativeMesh[5], .004);
        await Near(observed.Volume, nativeMesh[6], .004);
        var exchanged = RoundTripStep(record);
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(exchanged, validateTopology: true).IsManifoldSolid).IsTrue();
        var reopened = BrepOperations.Measure(exchanged, 1e-9);
        await Near(reopened.SurfaceArea, area, 1e-7);
        await Near(reopened.Volume, volume, 1e-7);
    }

    [Test]
    [Arguments(false, 3d)]
    [Arguments(true, 3d)]
    [Arguments(false, 1.25)]
    [Arguments(false, 1.25000000000025)]
    public async Task Should_clip_an_oblique_envelope_to_the_original_station_planes(bool reverse, double endRadius)
    {
        var origin = new Point3d(12, -3, 4);
        Vector3d n0 = new(1, 0, 0), n1 = new(.5, Math.Sqrt(3) / 2, 0), axis = new(0, 0, 1);
        var a = new PlanarSurface3d(origin, axis.Cross(n0).Scale(2), axis.Scale(3));
        var b = new PlanarSurface3d(origin, axis.Cross(n1).Scale(4), axis);
        var low = reverse ? 15d : 0d;
        var high = 15 - low;
        var start = origin.Along(axis, low).Along(new(1, -3, 0), 1);
        var end = origin.Along(axis, high).Along(new(-4, -2, 0), 1);
        await Assert.That(ExactRoundBuilder.TryCreateLinearRadiusRound(new(a, 1.25), new(b, 1.25), start, end, endRadius, out var exact)).IsTrue();
        var patch = exact!;
        await Assert.That(patch.Surface.DomainU).IsEqualTo((0d, 15d));
        var motion = patch.Centerline.End.OffsetFrom(patch.Centerline.Start).Divide(15);
        var rate = (endRadius - 1.25) / 15;
        foreach (var u in new[] { 0d, 3d, 7.5, 15d })
        foreach (var v in new[] { 0d, .19, .55, .81, 1d })
        {
            var (p, du, dv) = patch.Surface.EvaluateWithDerivatives(u, v);
            await Near(p.OffsetFrom(origin).Dot(axis), reverse ? 15 - u : u, 1e-10);
            await Assert.That(du.Cross(dv).TryNormalizeDirection(out var unit)).IsTrue();
            var center = patch.Centerline.Start.Along(motion, u);
            var localRadius = 1.25 + rate * u;
            var travel = (p.OffsetFrom(center).Dot(motion) + localRadius * rate) / (motion.LengthSquared - rate * rate);
            var contact = p.OffsetFrom(center.Along(motion, travel));
            var radius = localRadius + travel * rate;
            await Near(contact.Length, radius, 1e-10);
            await Near(contact.Dot(motion), -radius * rate, 1e-10);
            await Near(Math.Abs(unit.Dot(contact)), radius, 1e-10);
            if (v == 0)
                await Near(p.OffsetFrom(origin).Dot(n0), 0, 1e-10);
            if (v == 1)
                await Near(p.OffsetFrom(origin).Dot(n1), 0, 1e-10);
        }
        await Assert.That(patch.ToBrep().IsManifoldSolid).IsFalse();
        BrepConverter.ToRecord(patch.ToBrep()).ValidateTopology(requireMatchingTrimParameters: true);
    }

    [Test]
    public async Task Should_decline_invalid_laws_and_return_the_existing_constant_radius_construction()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 12, 8, 10);
        var pick = new Point3d(6, 0, 0);
        var edge = new BrepEdgeId(Array.FindIndex(source.Edges.ToArray(), candidate =>
            candidate.Curve.Evaluate(candidate.Interval.Evaluate(.5)).OffsetFrom(pick).Length < 1e-9));
        await Assert.That(ExactRoundBuilder.TryRoundEdge(source, edge, 1, 8, out _)).IsFalse();
        await Assert.That(() => ExactRoundBuilder.TryRoundEdge(source, edge, 1, double.NaN, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(ExactRoundBuilder.TryRoundEdge(source, edge, 1.5, 1.5, out var same)).IsTrue();
        await Assert.That(same!.Faces.ToArray().Count(face => face.SurfaceLabel is CylinderFaceLabel)).IsEqualTo(1);
    }

    private static BrepRecord RoundTripStep(BrepRecord record)
    {
        var file = new StepPart21Writer();
        var result = new StepGeometryWriter(file).AddBrep(record);
        var step = StepPart21.Parse(file.WriteFile("linear-radius-round.stp", "AUTOMOTIVE_DESIGN"));
        return new StepGeometryReader(step).ReadSolid(result.Solids.Single());
    }

    private static (double CutArea, double EnvelopeLength) IntegrateRightAngleEnvelope(double rate)
    {
        // Minimize the squared distance to each ball minus its squared radius over the linear law.
        // The first root of the resulting quadratic is the cut depth at unit radius.
        var h = rate * rate / (1 + rate * rate);
        var cut = 0d;
        var envelope = 0d;
        foreach (var node in GaussLegendreRule.GetNodes(40))
        {
            var mapped = node.MapTo(0, 1);
            var t = mapped.Location;
            var y = t * t;
            var a = 1 - h;
            var b = -2 - 2 * h * (y - 1);
            var c = a * (y - 1) * (y - 1);
            var z = 2 * c / (-b + Math.Sqrt(b * b - 4 * a * c));
            var dz = -(y - 1 - h * (y + z - 1)) / (z - 1 - h * (y + z - 1));
            var weight = 2 * t * mapped.Weight;
            cut += z * weight;
            envelope += double.Hypot(double.Hypot(rate * (y * dz - z), dz), 1) * weight;
        }
        return (cut, envelope);
    }

    private static async Task CheckRoundBoundaries(Brep body)
    {
        var all = body.Faces.ToArray();
        var wall = all.Single(face => face.SurfaceLabel is ConeFaceLabel);
        foreach (var use in body.Loops[wall.Loops[0].Index].Edges.ToArray())
        {
            var neighbor = all.Single(face => face != wall && body.Loops[face.Loops[0].Index].Edges.ToArray().Any(item => item.Edge == use.Edge));
            var mate = body.Loops[neighbor.Loops[0].Index].Edges.ToArray().Single(item => item.Edge == use.Edge);
            await Assert.That(mate.IsReversed).IsNotEqualTo(use.IsReversed);
            var curve = body.GetEdge(use.Edge);
            foreach (var f in new[] { .18, .47, .77 })
            {
                var point = curve.Curve.Evaluate(curve.Interval.Evaluate(f));
                var a = await Lift(wall, use, f, point);
                var b = await Lift(neighbor, mate, f, point);
                if (curve.Curve is LineSegment3d or Line3d)
                    await Near(a.Dot(b), 1, 1e-8);
            }
        }

        static async Task<Vector3d> Lift(BrepFace face, BrepEdgeUse use, double f, Point3d expected)
        {
            var uv = use.ParameterCurve.Evaluate(f);
            var u = Math.Clamp(uv.X, face.Surface.DomainU.Start, face.Surface.DomainU.End);
            var v = Math.Clamp(uv.Y, face.Surface.DomainV.Start, face.Surface.DomainV.End);
            var (point, du, dv) = face.Surface.EvaluateWithDerivatives(u, v);
            await Near(uv.X, u, 1e-13);
            await Near(uv.Y, v, 1e-13);
            await Near(point.OffsetFrom(expected).Length, 0, 1e-8);
            await Assert.That(du.Cross(dv).TryNormalizeDirection(out var normal)).IsTrue();
            return normal;
        }
    }

    private static async Task Near(double actual, double expected, double relativeTolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(relativeTolerance * Math.Max(1, Math.Abs(expected)));
}
