namespace TedToolkit.Geometry.Tests;

internal sealed class BrepTangencyWitnessTests
{
    private const double Tolerance = 1e-4;
    private static readonly BrepFaceId Bottom = new(1);
    private static readonly BrepFaceId Wall = new(0);

    [Test]
    public async Task Should_find_the_same_rim_vertex_from_the_adjacent_cylindrical_wall()
    {
        var (body, partner, curve, interval) = ReadTangentRim(.08);
        var contact = BrepTangencyWitness.FindVertex(curve, (body, Bottom), (partner, Wall), interval, Tolerance, default);

        await Assert.That(contact).IsNotNull();
        await Assert.That(contact.GetValueOrDefault()).IsEqualTo(interval.Start);
    }

    [Test]
    public async Task Should_keep_short_ranges_and_ranges_without_an_independent_neighbor_contact()
    {
        var (body, partner, curve, interval) = ReadTangentRim(.005);
        var shortRange = BrepTangencyWitness.FindVertex(curve, (body, Bottom), (partner, Wall), interval, Tolerance, default);
        var (_, _, longCurve, longInterval) = ReadTangentRim(.08);
        var ownNeighbor = BrepTangencyWitness.FindVertex(longCurve, (body, Bottom), (body, Wall), longInterval, Tolerance, default);
        var missed = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(.0078125, 0, -1)), .984375, 2);
        var noIntersection = BrepTangencyWitness.FindVertex(longCurve, (body, Bottom), (missed, Wall), longInterval, Tolerance, default);

        await Assert.That(shortRange).IsNull();
        await Assert.That(ownNeighbor).IsNull();
        await Assert.That(noIntersection).IsNull();
        await Assert.That(() => BrepTangencyWitness.FindVertex(curve, (body, Bottom), (partner, Wall), interval, Tolerance, new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments(false, BrepFacePointLocation.Interior)]
    [Arguments(true, BrepFacePointLocation.Outside)]
    public async Task Should_keep_the_vertex_and_restore_the_material_side_of_a_proved_tangency_band(bool outside,
        BrepFacePointLocation side)
    {
        var (body, partner, arc, range) = ReadTangentRim(.08, outside);
        var curve = new CircularArc3d(arc.Circle, 0, .12).ToBSplineCurve().Reparameterize(new(0, .12));
        var cap = body.GetFace(Bottom);
        var plane = SurfaceParameterCurves.TryReadAffinePatch(cap.Surface, relativeTolerance: 0)!;
        var domain = new ParameterInterval(0, .12);
        var uv = (ICurve3d)SurfaceParameterCurves.OnPlane(plane, curve, domain)!;
        var trace = new CurveOnSurface(cap.Surface, BrepCurveGeometry.ToBoundedSpline(uv, domain, Tolerance));
        var middle = new BrepFaceCurveStation(.10, SplineKnotSide.Right, trace.EvaluateUv(.10), new(side));
        var end = new BrepFaceCurveStation(.12, SplineKnotSide.Left, trace.EvaluateUv(.12), new(side));
        BrepFaceCurveInterval[] intervals = [range, new(range.End, middle, end)];
        var updated = BrepTangencyWitness.Refine(curve, new(body, Bottom, trace), (partner, Wall), intervals, Tolerance, default);

        await Assert.That(updated).IsNotNull();
        await Assert.That(updated!.Length).IsEqualTo(1);
        await Assert.That(updated[0].Start).IsEqualTo(range.Start);
        await Assert.That(updated[0].End).IsEqualTo(end);
        await Assert.That(updated[0].Midpoint.Classification.Location).IsEqualTo(side);
        await Assert.That(body.ClassifyFaceUv(Bottom, updated[0].Midpoint.SurfaceParameters, 0).Location).IsEqualTo(side);
    }

    private static (Brep Body, Brep Partner, CircularArc3d Curve, BrepFaceCurveInterval Interval) ReadTangentRim(double sweep,
        bool outside = false)
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 1, 1);
        var offset = outside ? -.015625 : .015625;
        var radius = 1 - offset;
        var partner = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(offset, 0, -1)), radius, 2);
        var circle = new Circle3d(Frame3d.Identity.Translate(new(offset, 0, 0)), radius);
        var curve = new CircularArc3d(circle, 0, sweep);
        var rim = body.GetLoop(body.GetFace(Bottom).Loops[0]).Edges[0].Edge;
        var edge = body.GetEdge(rim);
        var start = new BrepFaceUvClassification(BrepFacePointLocation.Vertex, vertex: edge.StartVertex);
        var range = new BrepFaceUvClassification(BrepFacePointLocation.Edge, edge: rim);
        var interval = new BrepFaceCurveInterval(new(curve.StartAngleRadians, SplineKnotSide.Right, default, start),
            new(sweep / 2, SplineKnotSide.Right, default, range),
            new(curve.EndAngleRadians, SplineKnotSide.Left, default, range));
        return (body, partner, curve, interval);
    }
}
