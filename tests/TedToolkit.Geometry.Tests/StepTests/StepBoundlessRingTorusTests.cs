// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the boundless ring torus cases in solidcore-step/src/topology_tests.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepBoundlessRingTorusTests
{
    private const ulong FaceId = 10012;
    private const ulong SolidId = 10013;
    private const ulong ContextId = 10017;

    /// <summary>Builds two naturally directed seams for a placed ring or an inward toroidal cavity.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_close_a_boundless_ring_in_strict_and_file_reads(bool cavity)
    {
        var major = cavity ? 3d : 11d;
        var exchange = MakeRing(major, 1, cavity);
        var strict = new StepGeometryReader(exchange, ContextId).ReadSolid(SolidId);
        var recovering = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(recovering.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var imported = recovering.Bodies.Single(body => body.SourceEntityId == SolidId);
        await Assert.That(imported.FaceOrigins.Contains(FaceId)).IsTrue();

        foreach (var record in new[] { strict, imported.Record })
        {
            var counts = (record.Regions.Length, record.Shells.Length, record.Faces.Length, record.Edges.Length, record.Vertices.Length);
            await Assert.That(counts).IsEqualTo(cavity ? (3, 2, 7, 14, 9) : (2, 1, 1, 2, 1));
            var faceIndex = Enumerable.Range(0, record.Faces.Length).Single(i => record.Faces[i].SurfaceLabel is TorusSurfaceRecord);
            var face = record.Faces[faceIndex];
            var torus = (TorusSurfaceRecord)face.SurfaceLabel!;
            var origin = cavity ? new Coordinate3(0, 0, 0) : new Coordinate3(3, -4, 2);
            var reference = cavity ? new Coordinate3(1, 0, 0) : new Coordinate3(0, 0, 1);
            var tangent = cavity ? new Coordinate3(0, 1, 0) : new Coordinate3(1, 0, 0);
            await Assert.That(torus.Frame).IsEqualTo(new FrameRecord(origin, reference, tangent));
            await Assert.That((torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians)).IsEqualTo((major, 1d, 0d));
            await Assert.That(face.FirstSideIsReversed).IsEqualTo(cavity);

            var trims = record.Loops[face.Loops.Single()].Trims;
            await Assert.That(trims.Length).IsEqualTo(4);
            await Assert.That(trims.Select(trim => trim.IsReversed).SequenceEqual(new[] { false, false, true, true })).IsTrue();
            var ring = trims[0].Edge!.Value;
            var tube = trims[1].Edge!.Value;
            await Assert.That(ring != tube && trims[2].Edge == ring && trims[3].Edge == tube).IsTrue();
            var seamVertex = record.Edges[ring].StartVertex!.Value;
            await Assert.That(record.Edges[ring].EndVertex == seamVertex && record.Edges[tube].StartVertex == seamVertex &&
                record.Edges[tube].EndVertex == seamVertex).IsTrue();
            var expectedCorner = cavity ? new Coordinate3(4, 0, 0) : new Coordinate3(3, -4, 14);
            await Assert.That(record.Vertices[seamVertex].Point).IsEqualTo(expectedCorner);
            var tubeCenter = cavity ? new Coordinate3(3, 0, 0) : new Coordinate3(3, -4, 13);
            var tubeAxis = cavity ? new Coordinate3(0, 0, 1) : new Coordinate3(0, 1, 0);
            await Assert.That(record.Edges[ring].CurveLabel).IsEqualTo(new CircleRecord(origin, reference, tangent, major + 1));
            await Assert.That(record.Edges[tube].CurveLabel).IsEqualTo(new CircleRecord(tubeCenter, reference, tubeAxis, 1));
            record.ValidateTopology(requireMatchingTrimParameters: true);

            var body = BrepConverter.ToKernel(record, validateTopology: true);
            await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(body.IsManifoldSolid).IsTrue();
            await Assert.That(body.GetMaterialCensus()).IsEqualTo(cavity ? (1, 1) : (1, 0));
            foreach (var edge in new[] { ring, tube })
            {
                var row = record.Edges[edge];
                await Assert.That(row.Curve is SplineCurveRecord { Degree: 2, Controls.Length: 9, Weights.Length: 9 }).IsTrue();
                await Assert.That((row.Start, row.End)).IsEqualTo((0d, 4d));
                var lifted = body.GetEdge(new(edge));
                var circle = (Circle3d)lifted.CurveLabel!;
                for (var i = 0; i <= 8; i++)
                {
                    var t = i * .5;
                    var gap = lifted.Curve.Evaluate(t).OffsetFrom(circle.Evaluate(ConicSplineForm.AngleAtParameter(t))).Length;
                    await Assert.That(gap).IsLessThanOrEqualTo(1e-10);
                }
                var uses = body.GetRadialEdgeUses(new(edge)).ToArray();
                await Assert.That(uses.Length).IsEqualTo(2);
                await Assert.That(uses.All(use => use.Face.Index == faceIndex) && uses[0].IsUpper != uses[1].IsUpper).IsTrue();
            }
            var ringVolume = 2 * major * Math.PI * Math.PI;
            var expectedVolume = cavity ? 1000 - ringVolume : ringVolume;
            await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expectedVolume).Within(1e-6 * expectedVolume);
            var inTube = cavity ? new Point3d(3, 0, 0) : new Point3d(3, -4, 13);
            var inHole = cavity ? default : new Point3d(3, -4, 2);
            await Assert.That(ReadVoid(body, inTube) == cavity && ReadVoid(body, inHole) == !cavity).IsTrue();
        }
    }

    /// <summary>Requires an ordinary ring with positive authored radii and no vertex marker.</summary>
    [Test]
    [Arguments(1d, 1d, false, false)]
    [Arguments(.5, 1d, false, false)]
    [Arguments(-3d, 1d, false, false)]
    [Arguments(3d, -1d, false, false)]
    [Arguments(3d, 1d, true, false)]
    [Arguments(3d, 1d, false, true)]
    public async Task Should_refuse_ineligible_tori_without_edge_seams(double major, double minor, bool vertexBound, bool degenerate)
    {
        var exchange = MakeRing(major, minor, cavity: false, vertexBound, degenerate);
        var reader = new StepGeometryReader(exchange, ContextId);
        await Assert.That(() => reader.ReadSolid(SolidId)).Throws<StepGeometryException>();
        var result = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(result.Bodies.IsEmpty).IsTrue();
        await Assert.That(result.Failures.Single().SourceEntityId).IsEqualTo(SolidId);
    }

    private static bool? ReadVoid(Brep body, Point3d point)
    {
        var classification = body.ClassifyPoint(point);
        return classification.Region is { } region ? body.GetRegion(region).IsVoid : null;
    }

    private static StepExchange MakeRing(double major, double minor, bool cavity, bool vertexBound = false, bool degenerate = false)
    {
        var outerPart = "";
        ulong outerShell = 0;
        if (cavity)
        {
            var writer = new StepPart21Writer();
            var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-5, -5, -5)), 10, 10, 10);
            var items = new StepGeometryWriter(writer).AddBrep(BrepConverter.ToRecordWithRadialUses(box), "outer box");
            var compiled = StepPart21.Parse(writer.WriteFile("outer-box.step", "AUTOMOTIVE_DESIGN"));
            outerShell = ((StepParameter.Reference)compiled.Entities[items.Solids.Single()].Parameters[1]).Id;
            outerPart = writer.WriteData();
        }

        var placed = !cavity && major == 11;
        var origin = placed ? "(3.,-4.,2.)" : "(0.,0.,0.)";
        var axis = placed ? "(0.,1.,0.)" : "(0.,0.,1.)";
        var reference = placed ? "(0.,0.,1.)" : "(1.,0.,0.)";
        var surfaceType = degenerate ? "DEGENERATE_TOROIDAL_SURFACE" : "TOROIDAL_SURFACE";
        var surfaceChoice = degenerate ? ",.T." : "";
        var bound = vertexBound ? "#10008" : "";
        var orientation = cavity ? ".F." : ".T.";
        var solid = cavity ? $"BREP_WITH_VOIDS('',#{outerShell},(#10011))" : "MANIFOLD_SOLID_BREP('',#10010)";
        return StepPart21.Parse($$"""
            ISO-10303-21;
            HEADER;
            FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
            ENDSEC;
            DATA;
            {{outerPart}}
            #10001=CARTESIAN_POINT('',{{origin}});
            #10002=DIRECTION('',{{axis}});
            #10003=DIRECTION('',{{reference}});
            #10004=AXIS2_PLACEMENT_3D('',#10001,#10002,#10003);
            #10005={{surfaceType}}('',#10004,{{StepPart21Writer.FormatReal(major)}},{{StepPart21Writer.FormatReal(minor)}}{{surfaceChoice}});
            #10006=CARTESIAN_POINT('',(4.,0.,0.));
            #10007=VERTEX_POINT('',#10006);
            #10008=FACE_BOUND('',#10009,.T.);
            #10009=VERTEX_LOOP('',#10007);
            #10012=ADVANCED_FACE('',({{bound}}),#10005,{{orientation}});
            #10010=CLOSED_SHELL('',(#10012));
            #10011=ORIENTED_CLOSED_SHELL('',*,#10010,.T.);
            #10013={{solid}};
            #10014=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
            #10015=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
            #10016=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());
            #10017=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#10014,#10015,#10016))REPRESENTATION_CONTEXT('',''));
            #10018=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#10013),#10017);
            ENDSEC;
            END-ISO-10303-21;
            """);
    }
}
