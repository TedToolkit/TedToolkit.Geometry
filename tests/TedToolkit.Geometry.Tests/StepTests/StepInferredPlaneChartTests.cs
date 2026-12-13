using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepInferredPlaneChartTests
{
    /// <summary>Retains the inferred chart and paired UVs from the last tied farthest polygon point in either traversal.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_choose_the_last_equidistant_corner_of_an_implicit_polygon_face(bool forward)
    {
        var flag = forward ? ".T." : ".F.";
        var text = $$"""
            ISO-10303-21;HEADER;FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));ENDSEC;DATA;
            #6=FACE('',(#7));#7=FACE_OUTER_BOUND('',#8,{{flag}});#8=POLY_LOOP('',(#9,#10,#11));
            #9=CARTESIAN_POINT('',(10.,-6.,3.));#10=CARTESIAN_POINT('',(14.,-6.,3.));#11=CARTESIAN_POINT('',(10.,-2.,3.));
            ENDSEC;END-ISO-10303-21;
            """;
        var reader = new StepGeometryReader(StepPart21.Parse(text));
        var origin = new Coordinate3(10, -6, 3);
        var axisU = forward ? new Coordinate3(0, 1, 0) : new Coordinate3(1, 0, 0);
        var axisV = forward ? new Coordinate3(-1, 0, 0) : new Coordinate3(0, -1, 0);
        foreach (var record in new[] { reader.ReadPlanarFace(6), reader.ReadBody(6).Single() })
        {
            record.ValidateTopology(requireMatchingTrimParameters: true);
            await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((1, 3, 3));
            if (record.Faces[0].Plane is not PlaneSurfaceRecord plane)
                throw new InvalidOperationException("The implicit polygon must retain its inferred affine support.");
            await Assert.That(plane.Origin).IsEqualTo(origin);
            await Assert.That(plane.AxisU).IsEqualTo(axisU);
            await Assert.That(plane.AxisV).IsEqualTo(axisV);

            var body = BrepConverter.ToKernel(record, validateTopology: true);
            var loop = body.GetFace(new(0)).Loops[0];
            for (var index = 0; index < 3; index++)
            {
                var trim = body.GetLoopTrim(new(new(0), false), loop, index);
                if (trim.Edge is not { } edgeId)
                    throw new InvalidOperationException("A nondegenerate triangle side must use an edge.");
                var edge = body.GetEdge(edgeId);
                foreach (var (vertexId, parameter) in new[] { (edge.StartVertex, edge.Interval.Min), (edge.EndVertex, edge.Interval.Max) })
                {
                    if (vertexId is not { } vertex)
                        throw new InvalidOperationException("A nondegenerate triangle side must have two vertices.");
                    var point = body.GetVertex(vertex).Point;
                    var x = point.X - origin.X;
                    var y = point.Y - origin.Y;
                    var uv = trim.ParameterCurve.Evaluate(parameter);
                    await Assert.That(uv).IsEqualTo(forward ? new Point3d(y, -x, 0) : new Point3d(x, -y, 0));
                }
            }
        }
    }

    /// <summary>Uses the native raw distance at an interior polygon sample where rounded vertex distances would select a different chart.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_infer_the_plane_from_the_raw_eight_station_polygon_clock(bool forward)
    {
        var flag = forward ? ".T." : ".F.";
        var text = $$"""
            ISO-10303-21;HEADER;FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));ENDSEC;DATA;
            #6=FACE('',(#7));#7=FACE_OUTER_BOUND('',#8,{{flag}});#8=POLY_LOOP('',(#9,#10,#11));
            #9=CARTESIAN_POINT('',(0.,0.,0.));#10=CARTESIAN_POINT('',(128.,0.,0.));
            #11=CARTESIAN_POINT('',(127.99999999999999,0.000001,0.));
            #30=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
            #31=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0000001),#30,'distance_accuracy_value','');
            #32=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#31))
                GLOBAL_UNIT_ASSIGNED_CONTEXT((#30)) REPRESENTATION_CONTEXT('',''));
            ENDSEC;END-ISO-10303-21;
            """;
        var reader = new StepGeometryReader(StepPart21.Parse(text), 32);
        // Along the forward second edge, its midpoint is the last raw-distance maximum.
        // The reverse visit reaches P after the tied interior stations.
        var expectedU = new Coordinate3(1, forward ? .0000005 / 128 : 0, 0);
        var expectedV = forward ? new Coordinate3(-expectedU.Y, 1, 0) : new Coordinate3(0, -1, 0);
        foreach (var record in new[] { reader.ReadPlanarFace(6), reader.ReadBody(6).Single() })
        {
            record.ValidateTopology(requireMatchingTrimParameters: true);
            await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((1, 3, 3));
            if (record.Faces[0].Plane is not PlaneSurfaceRecord plane)
                throw new InvalidOperationException("The implicit polygon must retain its inferred affine support.");
            await Assert.That(plane.Origin).IsEqualTo(default(Coordinate3));
            await Assert.That(plane.AxisU).IsEqualTo(expectedU);
            await Assert.That(plane.AxisV).IsEqualTo(expectedV);
        }
    }
}
