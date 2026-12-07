// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cylinder_with_bottom_vertices_shifted in the pinned kernel's step_in/tests.rs.

using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepNearRimSeamTests
{
    private const double FileTolerance = 1e-6;

    /// <summary>Keeps the quarter-line seam and the original circular carriers with both aligned and nearly aligned rim vertices.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(3.5e-8)]
    public async Task Should_seat_the_nearby_rim_vertex_on_the_original_quarter_ruling(double shift)
    {
        var exchange = ShiftedRimCylinder(shift);
        var result = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(failure => failure.Message)));
        await Assert.That(result.Bodies.Length).IsEqualTo(1);
        var imported = result.Bodies[0];
        var record = imported.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(imported.EntityId).IsEqualTo(98UL);
        await Assert.That(imported.ToleranceMillimeters).IsEqualTo(FileTolerance);
        await Assert.That(record.Faces.Length).IsEqualTo(3);
        await Assert.That(record.Edges.Length).IsEqualTo(6);
        await Assert.That(record.Vertices.Length).IsEqualTo(5);

        var wall = imported.FaceOrigins.IndexOf(85UL);
        var top = imported.FaceOrigins.IndexOf(89UL);
        var bottom = imported.FaceOrigins.IndexOf(96UL);
        var wallFace = new BrepFaceSurface3d(body.GetFace(new(wall)));
        var wallTrims = record.Loops[record.Faces[wall].Loops.Single()].Trims;
        var seamTrims = wallTrims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2).ToArray();
        var seamId = new BrepEdgeId(seamTrims[0].Edge!.Value);
        var radial = body.GetRadialEdgeUses(seamId).ToArray();
        await Assert.That(radial.Length).IsEqualTo(2);
        await Assert.That(radial.All(use => use.Face.Index == wall)).IsTrue();
        await Assert.That(seamTrims[0].IsReversed).IsNotEqualTo(seamTrims[1].IsReversed);

        var seam = body.GetEdge(seamId);
        var low = body.GetVertex(seam.StartVertex!.Value);
        var high = body.GetVertex(seam.EndVertex!.Value);
        await Assert.That(low.Point.OffsetFrom(new(2, 0, 0)).Length).IsLessThan(1e-12);
        await Assert.That(high.Point.OffsetFrom(new(2, 0, 3)).Length).IsLessThan(1e-12);
        var source = new StepGeometryReader(exchange, imported.RepresentationContextId);
        var inputPoint = source.ReadEdge(60).Start.Point;
        if (shift != 0)
        {
            var displacement = inputPoint.OffsetFrom(low.Point).Length;
            await Assert.That(displacement).IsEqualTo(7e-8).Within(1e-13);
            await Assert.That(low.Tolerance).IsGreaterThanOrEqualTo(1.5 * displacement);
            await Assert.That(low.Tolerance).IsLessThan(1.1e-7);
        }
        else
            await Assert.That(low.Point).IsEqualTo(inputPoint);

        var periods = seamTrims.Select(trim => UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve)).ToArray();
        for (var i = 0; i <= 8; i++)
        {
            var parameter = seam.Interval.Evaluate(i / 8d);
            var a = periods[0].Evaluate(parameter);
            var b = periods[1].Evaluate(parameter);
            await Assert.That(Math.Min(a.X, b.X)).IsEqualTo(wallFace.Domain.U.Min);
            await Assert.That(Math.Max(a.X, b.X)).IsEqualTo(wallFace.Domain.U.Max);
            await Assert.That(a.Y).IsEqualTo(b.Y);
            var exact = new Point3d(2, 0, 3 * (i / 8d));
            await Assert.That(seam.Curve.Evaluate(parameter).OffsetFrom(exact).Length).IsLessThan(1e-12);
            await Assert.That(wallFace.Evaluate(a).OffsetFrom(exact).Length).IsLessThan(1e-12);
            await Assert.That(wallFace.Evaluate(b).OffsetFrom(exact).Length).IsLessThan(1e-12);
        }

        var bottomTrims = record.Loops[record.Faces[bottom].Loops.Single()].Trims;
        await Assert.That(bottomTrims.Length).IsEqualTo(4);
        foreach (var edgeId in Enumerable.Range(60, 4))
            await CheckRim(source.ReadEdge((ulong)edgeId), bottom, bottomTrims);
        var topTrims = record.Loops[record.Faces[top].Loops.Single()].Trims;
        await Assert.That(topTrims.Length).IsEqualTo(1);
        await CheckRim(source.ReadEdge(23), top, topTrims);

        var measured = BrepOperations.Measure(record);
        await Assert.That(Math.Abs(measured.Volume / (12 * Math.PI) - 1)).IsLessThan(1e-6);
        await Assert.That(Math.Abs(measured.SurfaceArea / (20 * Math.PI) - 1)).IsLessThan(1e-6);

        async Task CheckRim(StepEdgeCurve authored, int capIndex, System.Collections.Immutable.ImmutableArray<TrimRecord> capTrims)
        {
            var start = authored.Curve.Evaluate(authored.Interval.Min);
            var capTrim = capTrims.Single(trim =>
            {
                var candidate = body.GetEdge(new(trim.Edge!.Value));
                return candidate.Curve.Evaluate(candidate.Interval.Min).OffsetFrom(start).Length < 1e-9;
            });
            var id = new BrepEdgeId(capTrim.Edge!.Value);
            var edge = body.GetEdge(id);
            var uses = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses.Count(use => use.Face.Index == wall || use.Face.Index == capIndex)).IsEqualTo(2);
            await Assert.That(edge.Tolerance).IsEqualTo(0);
            var wallTrim = wallTrims.Single(trim => trim.Edge == id.Index);
            var parameters = UvCurveConverter.ToKernel((UvCurveRecord)wallTrim.ParameterCurve);
            for (var i = 0; i <= 16; i++)
            {
                var t = edge.Interval.Evaluate(i / 16d);
                var side = i == 16 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var point = edge.Curve.Evaluate(t, side);
                var angle = ConicSplineForm.AngleAtParameter(t);
                await Assert.That(point.OffsetFrom(authored.Curve.Evaluate(angle)).Length).IsLessThan(1e-11);
                await Assert.That(wallFace.Evaluate(parameters.Evaluate(t, side)).OffsetFrom(point).Length).IsLessThan(FileTolerance);
            }
        }
    }

    private static StepExchange ShiftedRimCylinder(double shift)
    {
        var text = new StringBuilder("""
            ISO-10303-21;
            HEADER;
            FILE_DESCRIPTION((''),'2;1');
            FILE_NAME('near-rim-seam.stp','',(''),(''),'','','');
            FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
            ENDSEC;
            DATA;
            #10=CARTESIAN_POINT('',(0.,0.,0.));
            #11=CARTESIAN_POINT('',(0.,0.,3.));
            #12=DIRECTION('',(0.,0.,1.));
            #13=DIRECTION('',(1.,0.,0.));
            #14=AXIS2_PLACEMENT_3D('',#10,#12,#13);
            #15=AXIS2_PLACEMENT_3D('',#11,#12,#13);
            #16=CYLINDRICAL_SURFACE('',#14,2.);
            #17=PLANE('',#14);
            #18=PLANE('',#15);
            #20=CARTESIAN_POINT('',(2.,0.,3.));
            #21=VERTEX_POINT('',#20);
            #22=CIRCLE('',#15,2.);
            #23=EDGE_CURVE('',#21,#21,#22,.T.);
            """).AppendLine();
        for (var i = 0; i < 4; i++)
        {
            var (sin, cos) = Math.SinCos(shift + i * Math.PI / 2);
            text.AppendLine($"#{30 + i}=CARTESIAN_POINT('',({Real(2 * cos)},{Real(2 * sin)},0.));");
            text.AppendLine($"#{40 + i}=VERTEX_POINT('',#{30 + i});");
            text.AppendLine($"#{50 + i}=CIRCLE('',#14,2.);");
            text.AppendLine($"#{60 + i}=EDGE_CURVE('',#{40 + i},#{40 + (i + 1) % 4},#{50 + i},.T.);");
            text.AppendLine($"#{70 + i}=ORIENTED_EDGE('',*,*,#{60 + i},.T.);");
        }
        text.AppendLine("""
            #80=ORIENTED_EDGE('',*,*,#23,.F.);
            #81=EDGE_LOOP('',(#80));
            #82=FACE_OUTER_BOUND('',#81,.T.);
            #83=EDGE_LOOP('',(#70,#71,#72,#73));
            #84=FACE_BOUND('',#83,.T.);
            #85=ADVANCED_FACE('',(#82,#84),#16,.T.);
            #86=ORIENTED_EDGE('',*,*,#23,.T.);
            #87=EDGE_LOOP('',(#86));
            #88=FACE_OUTER_BOUND('',#87,.T.);
            #89=ADVANCED_FACE('',(#88),#18,.T.);
            #90=ORIENTED_EDGE('',*,*,#63,.F.);
            #91=ORIENTED_EDGE('',*,*,#62,.F.);
            #92=ORIENTED_EDGE('',*,*,#61,.F.);
            #93=ORIENTED_EDGE('',*,*,#60,.F.);
            #94=EDGE_LOOP('',(#90,#91,#92,#93));
            #95=FACE_OUTER_BOUND('',#94,.T.);
            #96=ADVANCED_FACE('',(#95),#17,.F.);
            #97=CLOSED_SHELL('',(#85,#89,#96));
            #98=MANIFOLD_SOLID_BREP('Cyl',#97);
            #99=SHAPE_REPRESENTATION('',(#98),#100);
            #100=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#101))GLOBAL_UNIT_ASSIGNED_CONTEXT((#102,#103))REPRESENTATION_CONTEXT('',''));
            #101=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#102,'','');
            #102=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
            #103=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
            ENDSEC;
            END-ISO-10303-21;
            """);
        return StepPart21.Parse(text.ToString());

        static string Real(double value) => StepPart21Writer.FormatReal(value);
    }
}
