// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/write.rs::named_interval and carrier.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrImportedConeBandParityTests
{
    [Test]
    public async Task Should_round_trip_both_STEP_quarter_charts_on_their_named_cone()
    {
        // E100 authored STEP sheet. The .002 mm taper is significant in
        // STEP, and the CADIR record keeps it even at .005 mm uncertainty.
        const double angle = 2e-4;
        var shell = new StepGeometryReader(Band(angle)).ReadShell(104);
        var rims = shell.Edges.Where(edge => edge.CurveLabel is CircleRecord).ToArray();
        await Assert.That(rims.Length).IsEqualTo(2);
        foreach (var rim in rims)
        {
            await Assert.That(rim.Curve).IsTypeOf<HomogeneousSplineCurveRecord>();
            await Assert.That(rim.End - rim.Start).IsEqualTo(4d);
        }
        var bytes = CadIrGeometryWriter.WriteBodies([new(shell, "toolkit:taper")], .005);
        var model = JsonNode.Parse(bytes)!["model"]!;
        var wall = model["surfaces"]!.AsArray().Single()!["geometry"]!;
        await Assert.That(wall["kind"]!.GetValue<string>()).IsEqualTo("cone");
        await Assert.That(wall["half_angle"]!.GetValue<double>()).IsEqualTo(angle);
        await Assert.That(model["coedges"]!.AsArray().Count).IsEqualTo(2);
        await Assert.That(model["curves"]!.AsArray().Count).IsEqualTo(2);
        foreach (var curve in model["curves"]!.AsArray())
            await Assert.That(curve!["geometry"]!["kind"]!.GetValue<string>()).IsEqualTo("circle");

        var imported = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(imported.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", imported.Failures.Select(f => f.Message)));
        var restored = imported.Regions.Single().Record;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var face = restored.Faces.Single();
        var label = (ConeSurfaceRecord)face.SurfaceLabel!;
        await Assert.That(label.HalfAngleRadians).IsEqualTo(angle);
        await Assert.That(label.RadiusAtOrigin).IsEqualTo(5d);
        await Assert.That((restored.Vertices.Length, restored.Edges.Length)).IsEqualTo((2, 3));
        var trims = restored.Loops[face.Loops.Single()].Trims;
        await Assert.That(trims.Length).IsEqualTo(4);
        var seam = trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var heights = restored.Vertices.Select(vertex => vertex.Point.Z).Order().ToArray();
        await Assert.That(heights[1] - heights[0]).IsEqualTo(10d).Within(1e-12);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_retain_both_spline_clocks_if_either_circle_is_unproven(bool upper)
    {
        var shell = new StepGeometryReader(Band(2e-4)).ReadShell(104);
        var indices = Enumerable.Range(0, shell.Edges.Length).Where(i => shell.Edges[i].CurveLabel is CircleRecord).ToArray();
        var index = indices[upper ? 1 : 0];
        var edge = shell.Edges[index];
        var circle = (CircleRecord)edge.CurveLabel!;
        // Keep the endpoints, chart and authored control net. A misleading
        // radius lies inside the file allowance but exceeds the proof budget.
        var stale = edge with { CurveLabel = circle with { Radius = circle.Radius + .004 } };
        var refused = shell with { Edges = shell.Edges.SetItem(index, stale) };
        var unnamed = shell with { Edges = [.. shell.Edges.Select(e => e with { CurveLabel = null })] };
        var expected = CadIrGeometryWriter.WriteBodies([new(unnamed, "toolkit:taper")], .005);
        var bytes = CadIrGeometryWriter.WriteBodies([new(refused, "toolkit:taper")], .005);
        var identical = bytes.AsSpan().SequenceEqual(expected);
        await Assert.That(identical).IsTrue();
        var model = JsonNode.Parse(bytes)!["model"]!;
        var face = model["surfaces"]!.AsArray().Single()!["geometry"]!;
        await Assert.That(face["kind"]!.GetValue<string>()).IsEqualTo("nurbs");
        await Assert.That(model["coedges"]!.AsArray().Count).IsEqualTo(4);
    }


    private static StepExchange Band(double angle, double radius = 5, double height = 10, double? composedRadius = null)
    {
        var baseRadius = composedRadius ?? radius;
        var upper = baseRadius + height * Math.Tan(angle);
        var support = composedRadius.HasValue
            ? "#200=OFFSET_SURFACE('',#8,40.,.F.);#9=OFFSET_SURFACE('',#200,60.,.F.);"
            : "#9=SURFACE_REPLICA('',#8,#10);";
        return StepPart21.Parse(FormattableString.Invariant($"""
            ISO-10303-21;
            HEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
            DATA;
            #1=CARTESIAN_POINT('',(0.,0.,0.));
            #2=CARTESIAN_POINT('',(0.,0.,{height:R}));
            #3=DIRECTION('',(0.,0.,1.));
            #4=DIRECTION('',(1.,0.,0.));
            #5=AXIS2_PLACEMENT_3D('',#1,#3,#4);
            #6=AXIS2_PLACEMENT_3D('',#2,#3,#4);
            #7=DIRECTION('',(0.,1.,0.));
            #8=CONICAL_SURFACE('',#5,{radius:R},{angle:R});
            #10=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#4,#7,#1,1.,#3);
            {support}
            #20=CARTESIAN_POINT('',({baseRadius:R},0.,0.));
            #21=VERTEX_POINT('',#20);
            #24=CIRCLE('',#5,{baseRadius:R});
            #25=EDGE_CURVE('',#21,#21,#24,.T.);
            #30=CARTESIAN_POINT('',({upper:R},0.,{height:R}));
            #31=VERTEX_POINT('',#30);
            #34=CIRCLE('',#6,{upper:R});
            #35=EDGE_CURVE('',#31,#31,#34,.T.);
            #60=ORIENTED_EDGE('',*,*,#25,.T.);
            #61=EDGE_LOOP('',(#60));
            #62=FACE_OUTER_BOUND('',#61,.T.);
            #63=ORIENTED_EDGE('',*,*,#35,.F.);
            #64=EDGE_LOOP('',(#63));
            #65=FACE_BOUND('',#64,.T.);
            #66=ADVANCED_FACE('',(#62,#65),#9,.T.);
            #104=OPEN_SHELL('',(#66));
            ENDSEC;
            END-ISO-10303-21;
            """));
    }
}
