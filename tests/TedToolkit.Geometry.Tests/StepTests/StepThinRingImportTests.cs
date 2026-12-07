// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts thin_ring in the pinned kernel's step_in/tests.rs (#20514).

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepThinRingImportTests
{
    private const double Height = 10;

    /// <summary>Classifies both planar annuli by geometry when ring subdivisions or the declared outer bound differ.</summary>
    [Test]
    [Arguments(15.5, 15.4, false, false)]
    [Arguments(1550d, 1549.95, true, false)]
    [Arguments(15.5, 15.4, true, true)]
    public async Task Should_keep_both_caps_in_the_area_of_a_thin_tube(double outerRadius, double innerRadius, bool splitInner,
        bool markInnerAsOuter)
    {
        var fixture = BuildTube(outerRadius, innerRadius, splitInner, markInnerAsOuter);
        var result = StepGeometryReader.ReadSolids(fixture.Exchange);
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(failure => failure.Message)));
        await Assert.That(result.Bodies.Length).IsEqualTo(1);

        var imported = result.Bodies[0];
        var record = imported.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(record.Faces.Length).IsEqualTo(4);
        await Assert.That(record.Loops.Length).IsEqualTo(6);

        var capArea = Math.PI * (outerRadius - innerRadius) * (outerRadius + innerRadius);
        await CheckCap(fixture.TopCap, Height, reversed: false);
        await CheckCap(fixture.BottomCap, 0, reversed: true);

        var measured = BrepOperations.Measure(record);
        var totalArea = 2 * Math.PI * (outerRadius + innerRadius) * Height + 2 * capArea;
        await Assert.That(Math.Abs(measured.Volume / (capArea * Height) - 1)).IsLessThan(1e-4);
        await Assert.That(Math.Abs(measured.SurfaceArea / totalArea - 1)).IsLessThan(1e-4);

        async Task CheckCap(ulong sourceId, double z, bool reversed)
        {
            var faceIndex = imported.FaceOrigins.IndexOf(sourceId);
            var face = record.Faces[faceIndex];
            await Assert.That(face.FirstSideIsReversed).IsEqualTo(reversed);
            await Assert.That(face.Loops.Length).IsEqualTo(2);
            var plane = body.GetFace(new(faceIndex)).Plane!;
            await CheckRing(face.Loops[0], outerRadius, fixture.OuterWall, split: false);
            await CheckRing(face.Loops[1], innerRadius, fixture.InnerWall, splitInner);
            await Assert.That(Math.Abs(body.GetFaceArea(new(faceIndex)) / capArea - 1)).IsLessThan(1e-4);

            async Task CheckRing(int loop, double radius, ulong wall, bool split)
            {
                var trims = record.Loops[loop].Trims;
                await Assert.That(trims.Length).IsGreaterThanOrEqualTo(split ? 2 : 1);
                var turn = 0d;
                foreach (var trim in trims)
                {
                    var edgeId = new BrepEdgeId(trim.Edge!.Value);
                    var label = (CircleRecord)record.Edges[edgeId.Index].CurveLabel!;
                    await Assert.That(label.Radius).IsEqualTo(radius);
                    var uses = body.GetRadialEdgeUses(edgeId).ToArray();
                    await Assert.That(uses.Length).IsEqualTo(2);
                    await Assert.That(uses.Select(use => imported.FaceOrigins[use.Face.Index]).Order().SequenceEqual(new[] { sourceId, wall }.Order())).IsTrue();
                    var edge = body.GetEdge(edgeId);
                    var uv = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
                    turn += ConicSplineForm.AngleAtParameter(edge.Interval.Max) - ConicSplineForm.AngleAtParameter(edge.Interval.Min);
                    for (var i = 0; i <= 4; i++)
                    {
                        var parameter = edge.Interval.Evaluate(i / 4d);
                        var side = i == 4 ? SplineKnotSide.Left : SplineKnotSide.Right;
                        var point = edge.Curve.Evaluate(parameter, side);
                        var lifted = uv.Evaluate(parameter, side);
                        await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(radius).Within(1e-8);
                        await Assert.That(point.Z).IsEqualTo(z).Within(1e-8);
                        await Assert.That(plane.Evaluate(lifted.X, lifted.Y).OffsetFrom(point).Length).IsLessThan(1e-8);
                    }
                }
                await Assert.That(turn).IsEqualTo(Math.Tau).Within(1e-9);
            }
        }
    }

    private static (StepExchange Exchange, ulong TopCap, ulong BottomCap, ulong OuterWall, ulong InnerWall) BuildTube(
        double outerRadius, double innerRadius, bool splitInner, bool markInnerAsOuter)
    {
        var entities = new List<string>();
        var bottomOuter = Ring(0, outerRadius, outerRadius, split: false);
        var topOuter = Ring(Height, outerRadius, outerRadius, split: false);
        var bottomInner = Ring(0, innerRadius, innerRadius, splitInner);
        var topInner = Ring(Height, innerRadius, -innerRadius, splitInner);
        var topPlane = Add($"PLANE('',#{Axis(Height)})");
        var bottomPlane = Add($"PLANE('',#{Axis(0)})");
        var outsideCylinder = Add($"CYLINDRICAL_SURFACE('',#{Axis(0)},{Real(outerRadius)})");
        var insideCylinder = Add($"CYLINDRICAL_SURFACE('',#{Axis(0)},{Real(innerRadius)})");
        var top = Face(topPlane, true, Bound(topOuter, true, outer: !markInnerAsOuter),
            Bound(topInner, false, outer: markInnerAsOuter));
        var bottom = Face(bottomPlane, false, Bound(bottomOuter, false, outer: true), Bound(bottomInner, true));
        var outside = Face(outsideCylinder, true, Bound(bottomOuter, true), Bound(topOuter, false));
        var inside = Face(insideCylinder, false, Bound(bottomInner, false), Bound(topInner, true));
        var shell = Add($"CLOSED_SHELL('',{References([top, bottom, outside, inside])})");
        var solid = Add($"MANIFOLD_SOLID_BREP('part',#{shell})");
        var millimeters = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        var radians = Add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        var precision = Add($"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-3),#{millimeters},'','')");
        var context = Add($"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{precision}))" +
            $"GLOBAL_UNIT_ASSIGNED_CONTEXT((#{millimeters},#{radians}))REPRESENTATION_CONTEXT('',''))");
        Add($"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{solid}),#{context})");

        const string header = """
            ISO-10303-21;
            HEADER;
            FILE_DESCRIPTION((''),'2;1');
            FILE_NAME('thin-ring.stp','',(''),(''),'','','');
            FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
            ENDSEC;
            DATA;
            """;
        var data = string.Join('\n', entities.Select((definition, i) => $"#{i + 1}={definition};"));
        return (StepPart21.Parse($"{header}\n{data}\nENDSEC;\nEND-ISO-10303-21;\n"), top, bottom, outside, inside);

        ulong Add(string entity)
        {
            entities.Add(entity);
            return (ulong)entities.Count;
        }

        ulong Point(double x, double z) => Add($"CARTESIAN_POINT('',({Real(x)},0.0,{Real(z)}))");

        ulong Axis(double z)
        {
            var point = Point(0, z);
            var up = Add("DIRECTION('',(0.0,0.0,1.0))");
            var right = Add("DIRECTION('',(1.0,0.0,0.0))");
            return Add($"AXIS2_PLACEMENT_3D('',#{point},#{up},#{right})");
        }

        ulong Vertex(double x, double z) => Add($"VERTEX_POINT('',#{Point(x, z)})");

        ulong Edge(ulong start, ulong end, ulong circle) => Add($"EDGE_CURVE('',#{start},#{end},#{circle},.T.)");

        ulong[] Ring(double z, double radius, double x, bool split)
        {
            var circle = Add($"CIRCLE('',#{Axis(z)},{Real(radius)})");
            var first = Vertex(x, z);
            if (!split)
                return [Edge(first, first, circle)];
            var second = Vertex(-x, z);
            return [Edge(first, second, circle), Edge(second, first, circle)];
        }

        ulong Bound(ulong[] edges, bool forward, bool outer = false)
        {
            var ordered = forward ? edges : edges.Reverse();
            var uses = ordered.Select(edge => Add($"ORIENTED_EDGE('',*,*,#{edge},{Truth(forward)})"));
            var loop = Add($"EDGE_LOOP('',{References(uses)})");
            var kind = outer ? "FACE_OUTER_BOUND" : "FACE_BOUND";
            return Add($"{kind}('',#{loop},.T.)");
        }

        ulong Face(ulong surface, bool sameSense, params ulong[] bounds) =>
            Add($"ADVANCED_FACE('',{References(bounds)},#{surface},{Truth(sameSense)})");

        static string Truth(bool value) => value ? ".T." : ".F.";
        static string Real(double value) => StepPart21Writer.FormatReal(value);
        static string References(IEnumerable<ulong> ids) => $"({string.Join(',', ids.Select(id => $"#{id}"))})";
    }
}
