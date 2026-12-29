namespace TedToolkit.Geometry.Tests;

internal sealed class ExactFaceCornerProceduralParityTests
{
    [Test]
    public async Task Should_measure_a_projected_Hermite_rim_and_its_projected_chord(CancellationToken cancellationToken)
    {
        // The rim is x=t, y=1.5t-2t². Its maximum lies strictly between the dyadic midpoint and the start.
        var source = new HermiteCurve3d(default, new(1, 1.5, 0), new(1, -.5, 0), new(1, -2.5, 0));
        var plane = PlaneProjection3d.Parallel(new(0, 0, 2), new(0, 0, 1));
        var rim = new ProjectedCurve3d(source, plane);
        var chord = new ProjectedCurve3d(new LineSegment3d(source.End, source.Start), plane);
        var spatial = new BSplineCurve(2, [new(0, 0, 2), new(.5, .75, 2), new(1, -.5, 2)], [0, 0, 0, 1, 1, 1]);
        var sheet = BrepPrimitives.CreatePlanarFaces([spatial, new LineSegment3d(new(1, -.5, 2), new(0, 0, 2))],
            cancellationToken: cancellationToken);
        var edges = sheet.Edges.ToArray();
        await Assert.That(edges.Length).IsEqualTo(2);
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            edges[i] = edge with
            {
                Curve = edge.Curve is BSplineCurve { Degree: 2 } ? rim : chord,
                Interval = new(0, 1),
                CurveLabel = null,
            };
        }
        var body = new Brep(sheet.Vertices.ToArray(), edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray(), tolerance: sheet.Tolerance);
        var ends = body.GetFaceBoundaryEnds([new(0), new(0)], new(0, 7, 0), cancellationToken);
        await Assert.That(ends.HasValue).IsTrue();
        await CheckPoint(ends.GetValueOrDefault().Minimum, new(1, -.5, 2));
        await CheckPoint(ends.GetValueOrDefault().Maximum, new(.375, .28125, 2));
    }

    [Test]
    public async Task Should_keep_the_contact_side_after_reversing_a_trimmed_Hermite_offset()
    {
        var source = new HermiteCurve3d(default, new(1, 2, 0), new(1, 0, 0), new(1, -2, 0));
        var offset = new OffsetCurve3d(source, new(0, 0, 1), .05).Trim(new(.125, .75)).Reverse().Trim(new(.25, .625));
        var y = new Vector3d(0, 1, 0);
        // Source .5 maps to .375. A second trim can exclude it without moving the offset to the opposite side.
        var ends = CurveDirectionalEnds.Get(offset, offset.Domain, y);
        await CheckPoint(ends.Maximum, new(.5, .45, 0));
        await CheckPoint(ends.Minimum, offset.Evaluate(.625));
        var clipped = CurveDirectionalEnds.Get(offset, new(.4375, .625), y);
        await CheckPoint(clipped.Maximum, offset.Evaluate(.4375));
    }

    [Test]
    public async Task Should_recover_an_interior_conic_turning_point_in_the_authored_clock()
    {
        var arc = new CircularArc3d(new Circle3d(Frame3d.Identity, 1), -.75, 1.25);
        var plane = PlaneProjection3d.Parallel(new(0, 0, 2), new(0, 0, 1), new(.5, 0, 1));
        var projected = new ProjectedCurve3d(arc, plane);
        var offset = new OffsetCurve3d(arc, new(0, 0, 1), .25);
        var x = new Vector3d(1, 0, 0);
        var range = new ParameterInterval(-.375, 1);
        await CheckPoint(CurveDirectionalEnds.Get(projected, range, x).Maximum, new(2, 0, 2));
        await CheckPoint(CurveDirectionalEnds.Get(offset, range, x).Maximum, new(1.25, 0, 0));
        await CheckPoint(CurveDirectionalEnds.Get(offset, new(.125, 1), x).Maximum, offset.Evaluate(.125));
    }

    private static async Task CheckPoint(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-8);
}
