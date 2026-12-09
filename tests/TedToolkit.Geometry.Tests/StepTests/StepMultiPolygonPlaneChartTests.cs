using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepMultiPolygonPlaneChartTests
{
    /// <summary>Uses the first authored polygon's plane while independently retaining the outer boundary and its physical side.</summary>
    [Test]
    [Arguments(true, true)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(false, false)]
    public async Task Should_retain_the_first_authored_hole_chart_in_an_implicit_face(bool holeClockwise, bool markedOuter)
    {
        var reader = ReadHoledFace(holeClockwise, markedOuter);
        var origin = new Coordinate3(3, 2, 2);
        var axisU = holeClockwise ? new Coordinate3(1, 0, 0) : new Coordinate3(0, 1, 0);
        var axisV = holeClockwise ? new Coordinate3(0, -1, 0) : new Coordinate3(-1, 0, 0);
        foreach (var record in ReadBoth(reader, 6))
            await CheckHoledFace(record, origin, axisU, axisV, holeClockwise);
    }

    /// <summary>Keeps the explicitly placed plane for the same hole-first polygon bounds.</summary>
    [Test]
    public async Task Should_keep_an_explicit_plane_over_the_same_authored_polygons()
    {
        var reader = ReadHoledFace(holeClockwise: true, markedOuter: true);
        foreach (var record in ReadBoth(reader, 25))
            await CheckHoledFace(record, new(20, -4, 2), new(0, 1, 0), new(-1, 0, 0), reversed: false);
    }

    private static StepGeometryReader ReadHoledFace(bool holeClockwise, bool markedOuter)
    {
        var holeFlag = holeClockwise ? ".T." : ".F.";
        var outer = markedOuter ? "FACE_OUTER_BOUND" : "FACE_BOUND";
        var text = $$"""
            ISO-10303-21;HEADER;FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));ENDSEC;DATA;
            #6=FACE('',(#7,#12));#7=FACE_BOUND('',#8,{{holeFlag}});#8=POLY_LOOP('',(#9,#10,#11));
            #9=CARTESIAN_POINT('',(3.,2.,2.));#10=CARTESIAN_POINT('',(3.,4.,2.));#11=CARTESIAN_POINT('',(5.,2.,2.));
            #12={{outer}}('',#13,.T.);#13=POLY_LOOP('',(#14,#15,#16,#17));
            #14=CARTESIAN_POINT('',(0.,0.,2.));#15=CARTESIAN_POINT('',(12.,0.,2.));
            #16=CARTESIAN_POINT('',(12.,8.,2.));#17=CARTESIAN_POINT('',(0.,8.,2.));
            #20=CARTESIAN_POINT('',(20.,-4.,2.));#21=DIRECTION('',(0.,0.,1.));#22=DIRECTION('',(0.,1.,0.));
            #23=AXIS2_PLACEMENT_3D('',#20,#21,#22);#24=PLANE('',#23);#25=FACE_SURFACE('',(#7,#12),#24,.T.);
            ENDSEC;END-ISO-10303-21;
            """;
        return new(StepPart21.Parse(text));
    }

    private static BrepRecord[] ReadBoth(StepGeometryReader reader, ulong id) =>
        [reader.ReadPlanarFace(id), reader.ReadBody(id).Single()];

    private static async Task CheckHoledFace(BrepRecord record, Coordinate3 origin, Coordinate3 axisU, Coordinate3 axisV, bool reversed)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((1, 7, 7));
        var face = record.Faces[0];
        if (face.Plane is not PlaneSurfaceRecord plane)
            throw new InvalidOperationException("The holed face must retain an affine chart.");
        await Assert.That(plane.Origin).IsEqualTo(origin);
        await Assert.That(plane.AxisU).IsEqualTo(axisU);
        await Assert.That(plane.AxisV).IsEqualTo(axisV);
        await Assert.That(face.FirstSideIsReversed).IsEqualTo(reversed);
        var shellUse = record.Shells.Single().Faces.Single();
        await Assert.That(shellUse.IsReversed).IsEqualTo(reversed);

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        var faceId = new BrepFaceId(shellUse.Face);
        var natural = new BrepFaceUse(faceId, IsReversed: false);
        var physical = new BrepFaceUse(faceId, shellUse.IsReversed);
        var outer = body.GetFace(faceId).Loops[0];
        var hole = body.GetFace(faceId).Loops[1];
        await Assert.That(BoundaryArea(body, natural, outer, spatial: false)).IsEqualTo(96d).Within(1e-8);
        await Assert.That(BoundaryArea(body, natural, hole, spatial: false)).IsEqualTo(-2d).Within(1e-8);
        await Assert.That(BoundaryArea(body, physical, outer, spatial: true)).IsEqualTo(96d).Within(1e-8);
        await Assert.That(BoundaryArea(body, physical, hole, spatial: true)).IsEqualTo(-2d).Within(1e-8);
        await Assert.That(body.GetFaceArea(faceId)).IsEqualTo(94d).Within(1e-8);
        var included = ToUv(1, 1);
        var excluded = ToUv(3.5, 2.5);
        await Assert.That(body.ClassifyFaceUv(faceId, included).Location).IsEqualTo(BrepFacePointLocation.Interior);
        await Assert.That(body.ClassifyFaceUv(faceId, excluded).Location).IsEqualTo(BrepFacePointLocation.Outside);
        if (!body.TryGetFaceNormalAtUv(physical, included, out var normal))
            throw new InvalidOperationException("The physical sheet side must have a regular normal.");
        await Assert.That(normal.Direction).IsEqualTo(new Vector3d(0, 0, 1));

        Point2d ToUv(double x, double y) =>
            new((x - origin.X) * axisU.X + (y - origin.Y) * axisU.Y, (x - origin.X) * axisV.X + (y - origin.Y) * axisV.Y);
    }

    private static double BoundaryArea(Brep body, BrepFaceUse side, BrepLoopId loop, bool spatial)
    {
        var area = 0d;
        for (var i = 0; i < body.GetLoop(loop).TrimCount; i++)
        {
            var trim = body.GetLoopTrim(side, loop, i);
            if (trim.Edge is not { } edgeId)
                throw new InvalidOperationException("The polygon side must have an edge.");
            var edge = body.GetEdge(edgeId);
            var curve = spatial ? edge.Curve : trim.ParameterCurve;
            var from = curve.Evaluate(trim.IsReversed ? edge.Interval.Max : edge.Interval.Min);
            var to = curve.Evaluate(trim.IsReversed ? edge.Interval.Min : edge.Interval.Max);
            area += from.X * to.Y - from.Y * to.X;
        }
        return area / 2;
    }
}
