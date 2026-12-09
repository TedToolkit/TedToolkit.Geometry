using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepStraightEdgeLoopInferredChartTests
{
    /// <summary>Retains the chart from the last of two tied native straight-edge stations and the corresponding physical face.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_infer_a_straight_edge_loop_chart_in_authored_traversal(bool forward)
    {
        var boundSense = forward ? ".T." : ".F.";
        var text = $$"""
            ISO-10303-21;HEADER;FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));ENDSEC;DATA;
            #6=FACE('',(#7));#7=FACE_OUTER_BOUND('',#8,{{boundSense}});#8=EDGE_LOOP('',(#50,#51,#52,#53,#54,#55));
            #10=CARTESIAN_POINT('',(10.,20.,2.));#11=CARTESIAN_POINT('',(14.,20.,2.));
            #12=CARTESIAN_POINT('',(14.,23.,2.));#13=CARTESIAN_POINT('',(6.,23.,2.));
            #14=CARTESIAN_POINT('',(6.,19.,2.));#15=CARTESIAN_POINT('',(10.,19.,2.));
            #20=VERTEX_POINT('',#10);#21=VERTEX_POINT('',#11);#22=VERTEX_POINT('',#12);
            #23=VERTEX_POINT('',#13);#24=VERTEX_POINT('',#14);#25=VERTEX_POINT('',#15);
            #26=DIRECTION('',(1.,0.,0.));#27=DIRECTION('',(0.,1.,0.));
            #28=VECTOR('',#26,2.);#29=VECTOR('',#27,0.5);
            #30=LINE('',#10,#28);#31=LINE('',#11,#29);#32=LINE('',#13,#28);
            #33=LINE('',#14,#29);#34=LINE('',#14,#28);#35=LINE('',#15,#29);
            #40=EDGE_CURVE('',#20,#21,#30,.T.);#41=EDGE_CURVE('',#21,#22,#31,.T.);
            #42=EDGE_CURVE('',#23,#22,#32,.T.);#43=EDGE_CURVE('',#24,#23,#33,.T.);
            #44=EDGE_CURVE('',#24,#25,#34,.T.);#45=EDGE_CURVE('',#25,#20,#35,.T.);
            #50=ORIENTED_EDGE('',*,*,#40,.T.);#51=ORIENTED_EDGE('',*,*,#41,.T.);
            #52=ORIENTED_EDGE('',*,*,#42,.F.);#53=ORIENTED_EDGE('',*,*,#43,.F.);
            #54=ORIENTED_EDGE('',*,*,#44,.T.);#55=ORIENTED_EDGE('',*,*,#45,.T.);
            ENDSEC;END-ISO-10303-21;
            """;
        var reader = new StepGeometryReader(StepPart21.Parse(text));
        var origin = new Coordinate3(10, 20, 2);
        var axisU = new Coordinate3(forward ? -.8 : .8, .6, 0);
        var axisV = new Coordinate3(forward ? -.6 : .6, -.8, 0);

        foreach (var record in new[] { reader.ReadPlanarFace(6), reader.ReadBody(6).Single() })
        {
            record.ValidateTopology(requireMatchingTrimParameters: true);
            await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((1, 6, 6));
            var face = record.Faces[0];
            if (face.Plane is not PlaneSurfaceRecord plane)
                throw new InvalidOperationException("The straight edge loop must retain its inferred plane.");
            await Assert.That(plane.Origin).IsEqualTo(origin);
            await Assert.That(plane.AxisU.X).IsEqualTo(axisU.X).Within(2e-15);
            await Assert.That(plane.AxisU.Y).IsEqualTo(axisU.Y).Within(2e-15);
            await Assert.That(plane.AxisU.Z).IsEqualTo(axisU.Z);
            await Assert.That(plane.AxisV.X).IsEqualTo(axisV.X).Within(2e-15);
            await Assert.That(plane.AxisV.Y).IsEqualTo(axisV.Y).Within(2e-15);
            await Assert.That(plane.AxisV.Z).IsEqualTo(axisV.Z);
            await Assert.That(face.FirstSideIsReversed).IsFalse();
            var shellUse = record.Shells.Single().Faces.Single();
            await Assert.That(shellUse.IsReversed).IsFalse();

            var body = BrepConverter.ToKernel(record, validateTopology: true);
            var report = body.CheckBrep(BrepValidationLevel.Full);
            await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
            var faceId = new BrepFaceId(shellUse.Face);
            var side = new BrepFaceUse(faceId, shellUse.IsReversed);
            var modeledFace = body.GetFace(faceId);
            await Assert.That(modeledFace.Loops.Length).IsEqualTo(1);
            var outer = modeledFace.Loops[0];
            await Assert.That(body.GetFaceArea(faceId)).IsEqualTo(28d).Within(1e-8);
            var included = ToUv(12, 21);
            await Assert.That(body.ClassifyFaceUv(faceId, included).Location).IsEqualTo(BrepFacePointLocation.Interior);
            await Assert.That(body.ClassifyFaceUv(faceId, ToUv(12, 19.5)).Location).IsEqualTo(BrepFacePointLocation.Outside);
            if (!body.TryGetFaceNormalAtUv(side, included, out var normal))
                throw new InvalidOperationException("The inferred physical face must have a regular normal.");
            await Assert.That(normal.Direction).IsEqualTo(new Vector3d(0, 0, forward ? 1 : -1));

            var visited = new HashSet<BrepEdgeId>();
            for (var index = 0; index < body.GetLoop(outer).TrimCount; index++)
            {
                var trim = body.GetLoopTrim(side, outer, index);
                if (trim.Edge is not { } edgeId)
                    throw new InvalidOperationException("Every polygon side must retain its authored edge.");
                visited.Add(edgeId);
                var edge = body.GetEdge(edgeId);
                await Assert.That((edge.Interval.Min, edge.Interval.Max)).IsEqualTo((0d, 1d));
                foreach (var parameter in new[] { 0d, .375, 1d })
                {
                    var point = edge.Curve.Evaluate(parameter);
                    var expectedUv = ToUv(point.X, point.Y);
                    var uv = trim.ParameterCurve.Evaluate(parameter);
                    await Assert.That(uv.X).IsEqualTo(expectedUv.X).Within(1e-12);
                    await Assert.That(uv.Y).IsEqualTo(expectedUv.Y).Within(1e-12);
                }
            }
            await Assert.That(visited.Count).IsEqualTo(6);
        }

        Point2d ToUv(double x, double y) =>
            new((x - origin.X) * axisU.X + (y - origin.Y) * axisU.Y, (x - origin.X) * axisV.X + (y - origin.Y) * axisV.Y);
    }
}
