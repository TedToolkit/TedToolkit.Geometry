// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bore tangent to a floor in the pinned kernel's step_in/tests.rs (#20534).

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepTangentBorePairingTests
{
    /// <summary>Imports both pairings of a tangent bore with the same closed topology and volume.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_close_tangent_bore_with_either_pairing(bool perSide)
    {
        var (exchange, upper, lower, bore) = CreateFixture(perSide);
        var result = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(failure => failure.Message)));
        await Assert.That(result.Bodies.Length).IsEqualTo(1);

        var body = result.Bodies[0];
        var record = body.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var kernel = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(kernel.IsManifoldSolid).IsTrue();
        await Assert.That(record.Faces.Length).IsEqualTo(12);
        await Assert.That(record.Edges.Length).IsEqualTo(30);
        await Assert.That(record.Vertices.Length).IsEqualTo(20);
        await Assert.That(record.Loops.Length).IsEqualTo(14);

        var contact = Enumerable.Range(0, record.Edges.Length).Where(i =>
        {
            var edge = kernel.GetEdge(new(i));
            return AtContact(edge.Curve.Evaluate(edge.Interval.Min)) && AtContact(edge.Curve.Evaluate(edge.Interval.Max));
        }).ToArray();
        await Assert.That(contact.Length).IsEqualTo(1);
        var contactUses = kernel.GetRadialEdgeUses(new(contact[0])).ToArray();
        await Assert.That(contactUses.Length).IsEqualTo(2);
        await Assert.That(contactUses.Select(use => body.FaceOrigins[use.Face.Index]).Order().SequenceEqual(new[] { upper, lower })).IsTrue();

        var boreIndex = body.FaceOrigins.IndexOf(bore);
        var boreLoop = record.Loops[record.Faces[boreIndex].Loops.Single()];
        await Assert.That(boreLoop.Trims.Length).IsEqualTo(4);
        var seamTrims = boreLoop.Trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2).ToArray();
        var seamId = new BrepEdgeId(seamTrims[0].Edge!.Value);
        await Assert.That(seamId.Index).IsNotEqualTo(contact[0]);
        await Assert.That(seamTrims[0].IsReversed).IsNotEqualTo(seamTrims[1].IsReversed);
        var seamUses = kernel.GetRadialEdgeUses(seamId).ToArray();
        await Assert.That(seamUses.Length).IsEqualTo(2);
        await Assert.That(seamUses.All(use => use.Face.Index == boreIndex)).IsTrue();
        var seam = kernel.GetEdge(seamId);
        var first = seam.Curve.Evaluate(seam.Interval.Min);
        var last = seam.Curve.Evaluate(seam.Interval.Max);
        var rim0 = new Point3d(0, 0, -5);
        var rim30 = new Point3d(0, 30, -5);
        await Assert.That(Math.Min(first.OffsetFrom(rim0).Length + last.OffsetFrom(rim30).Length,
            first.OffsetFrom(rim30).Length + last.OffsetFrom(rim0).Length)).IsLessThan(1e-8);

        // The pinned source subtracts the through bore and the clipped slot from the block.
        var expected = 30 * 30 * 12 - Math.PI * 25 * 30 - 20 * (SlotSegment(5.5) - SlotSegment(-6.5));
        await Assert.That(Math.Abs(BrepOperations.Measure(record).Volume / expected - 1)).IsLessThan(1e-4);

        static bool AtContact(Point3d point) => Math.Abs(point.X - 5) <= 1e-8 && Math.Abs(point.Z) <= 1e-8;

        static double SlotSegment(double height) =>
            .5 * (height * Math.Sqrt(64 - height * height) + 64 * Math.Asin(height / 8));
    }

    private static (StepExchange Exchange, ulong Upper, ulong Lower, ulong Bore) CreateFixture(bool perSide)
    {
        const double slotCenter = .5;
        const double slotRadius = 8;
        var top = HalfSlot(6);
        var bottom = HalfSlot(-6);
        var middle = HalfSlot(0);
        var definitions = new List<string>();
        var lowFrontLeft = Vertex(-15, 0, -6);
        var highFrontLeft = Vertex(-15, 0, 6);
        var lowBackLeft = Vertex(-15, 30, -6);
        var highBackLeft = Vertex(-15, 30, 6);
        var lowFrontRight = Vertex(15, 0, -6);
        var highFrontRight = Vertex(15, 0, 6);
        var lowBackRight = Vertex(15, 30, -6);
        var highBackRight = Vertex(15, 30, 6);
        var floorLowFront = Vertex(5, 15 - bottom, -6);
        var floorHighFront = Vertex(5, 15 - top, 6);
        var floorLowBack = Vertex(5, 15 + bottom, -6);
        var floorHighBack = Vertex(5, 15 + top, 6);
        var rimLowFront = Vertex(15, 15 - bottom, -6);
        var rimHighFront = Vertex(15, 15 - top, 6);
        var rimLowBack = Vertex(15, 15 + bottom, -6);
        var rimHighBack = Vertex(15, 15 + top, 6);
        var contactFront = Vertex(5, 15 - middle, 0);
        var contactBack = Vertex(5, 15 + middle, 0);
        var boreStart = Vertex(0, 0, -5);
        var boreEnd = Vertex(0, 30, -5);

        var slotFloorAxis = Axis(new(5, 15, slotCenter), new(1, 0, 0), new(0, 1, 0));
        var floorCircle = Add($"CIRCLE('',#{slotFloorAxis},8.0)");
        var slotRimAxis = Axis(new(15, 15, slotCenter), new(1, 0, 0), new(0, 1, 0));
        var rimCircle = Add($"CIRCLE('',#{slotRimAxis},8.0)");
        var boreStartAxis = Axis(new(0, 0, 0), new(0, 1, 0), new(0, 0, -1));
        var boreEndAxis = Axis(new(0, 30, 0), new(0, 1, 0), new(0, 0, -1));
        var boreStartCircle = Add($"CIRCLE('',#{boreStartAxis},5.0)");
        var boreEndCircle = Add($"CIRCLE('',#{boreEndAxis},5.0)");
        var contactA = Line(contactFront, contactBack);
        var contactB = Line(contactFront, contactBack);
        var highFloorLine = Line(floorHighBack, floorHighFront);
        var highBackFloorArc = Edge(contactBack.Id, floorHighBack.Id, floorCircle);
        var highFrontFloorArc = Edge(floorHighFront.Id, contactFront.Id, floorCircle);
        var lowFloorLine = Line(floorLowBack, floorLowFront);
        var lowFrontFloorArc = Edge(contactFront.Id, floorLowFront.Id, floorCircle);
        var lowBackFloorArc = Edge(floorLowBack.Id, contactBack.Id, floorCircle);
        var highFront = Line(highFrontLeft, highFrontRight);
        var highFrontRim = Line(highFrontRight, rimHighFront);
        var highFrontSlot = Line(rimHighFront, floorHighFront);
        var highBackSlot = Line(rimHighBack, floorHighBack);
        var highBackRim = Line(highBackRight, rimHighBack);
        var highBack = Line(highBackLeft, highBackRight);
        var highLeft = Line(highFrontLeft, highBackLeft);
        var lowFront = Line(lowFrontLeft, lowFrontRight);
        var lowFrontRim = Line(lowFrontRight, rimLowFront);
        var lowFrontSlot = Line(rimLowFront, floorLowFront);
        var lowBackSlot = Line(rimLowBack, floorLowBack);
        var lowBackRim = Line(lowBackRight, rimLowBack);
        var lowBack = Line(lowBackLeft, lowBackRight);
        var lowLeft = Line(lowFrontLeft, lowBackLeft);
        var frontRight = Line(lowFrontRight, highFrontRight);
        var frontRimArc = Edge(rimHighFront.Id, rimLowFront.Id, rimCircle);
        var backRight = Line(lowBackRight, highBackRight);
        var backRimArc = Edge(rimLowBack.Id, rimHighBack.Id, rimCircle);
        var backLeft = Line(lowBackLeft, highBackLeft);
        var frontLeft = Line(lowFrontLeft, highFrontLeft);
        var startRing = Edge(boreStart.Id, boreStart.Id, boreStartCircle);
        var endRing = Edge(boreEnd.Id, boreEnd.Id, boreEndCircle);

        var floor = Plane(new(5, 15, 0), new(1, 0, 0), new(0, 1, 0));
        var upper = Face(floor, true, [(contactA, true), (highBackFloorArc, true), (highFloorLine, true), (highFrontFloorArc, true)]);
        var lower = Face(floor, true, [(perSide ? contactB : contactA, false), (lowFrontFloorArc, true),
            (lowFloorLine, false), (lowBackFloorArc, true)]);
        var topFace = Face(Plane(new(0, 0, 6), new(0, 0, 1), new(1, 0, 0)), true,
            [(highFront, true), (highFrontRim, true), (highFrontSlot, true), (highFloorLine, false),
                (highBackSlot, false), (highBackRim, false), (highBack, false), (highLeft, false)]);
        var bottomFace = Face(Plane(new(0, 0, -6), new(0, 0, -1), new(1, 0, 0)), true,
            [(lowLeft, true), (lowBack, true), (lowBackRim, true), (lowBackSlot, true),
                (lowFloorLine, true), (lowFrontSlot, false), (lowFrontRim, false), (lowFront, false)]);
        var rightFront = Face(Plane(new(15, 0, 0), new(1, 0, 0), new(0, 1, 0)), true,
            [(lowFrontRim, true), (frontRimArc, false), (highFrontRim, false), (frontRight, false)]);
        var rightBack = Face(Plane(new(15, 30, 0), new(1, 0, 0), new(0, 1, 0)), true,
            [(backRight, true), (highBackRim, true), (backRimArc, false), (lowBackRim, false)]);
        var left = Face(Plane(new(-15, 0, 0), new(-1, 0, 0), new(0, 1, 0)), true,
            [(frontLeft, true), (highLeft, true), (backLeft, false), (lowLeft, false)]);
        var front = Face(Plane(new(0, 0, 0), new(0, -1, 0), new(1, 0, 0)), true,
            [(lowFront, true), (frontRight, true), (highFront, false), (frontLeft, false)], [(startRing, true)]);
        var back = Face(Plane(new(0, 30, 0), new(0, 1, 0), new(1, 0, 0)), true,
            [(backLeft, true), (highBack, true), (backRight, false), (lowBack, false)], [(endRing, false)]);
        var backSlot = Face(Add($"CYLINDRICAL_SURFACE('',#{slotFloorAxis},8.0)"), false,
            [(lowBackFloorArc, false), (lowBackSlot, false), (backRimArc, true), (highBackSlot, true), (highBackFloorArc, false)]);
        var frontSlot = Face(Add($"CYLINDRICAL_SURFACE('',#{slotFloorAxis},8.0)"), false,
            [(highFrontFloorArc, false), (highFrontSlot, false), (frontRimArc, true), (lowFrontSlot, true), (lowFrontFloorArc, false)]);
        (ulong Edge, bool Forward)[] slit = perSide ? [(contactA, false), (contactB, true)] : [(contactB, true), (contactB, false)];
        var bore = Face(Add($"CYLINDRICAL_SURFACE('',#{boreStartAxis},5.0)"), false, [(startRing, false)], slit, [(endRing, true)]);
        var shell = Add($"CLOSED_SHELL('',{References([upper, lower, topFace, bottomFace, rightFront, rightBack, left, front, back, backSlot, frontSlot, bore])})");
        var solid = Add($"MANIFOLD_SOLID_BREP('part',#{shell})");
        var millimeters = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        var radians = Add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        var uncertainty = Add($"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-3),#{millimeters},'','')");
        var context = Add($"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{uncertainty}))" +
            $"GLOBAL_UNIT_ASSIGNED_CONTEXT((#{millimeters},#{radians}))REPRESENTATION_CONTEXT('',''))");
        Add($"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{solid}),#{context})");

        const string header = """
            ISO-10303-21;
            HEADER;
            FILE_DESCRIPTION((''),'2;1');
            FILE_NAME('tangent-bore.stp','',(''),(''),'','','');
            FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
            ENDSEC;
            DATA;
            """;
        var data = string.Join('\n', definitions.Select((definition, i) => $"#{i + 1}={definition};"));
        return (StepPart21.Parse($"{header}\n{data}\nENDSEC;\nEND-ISO-10303-21;\n"), upper, lower, bore);

        static double HalfSlot(double z) => Math.Sqrt(slotRadius * slotRadius - (z - slotCenter) * (z - slotCenter));

        ulong Add(string entity)
        {
            definitions.Add(entity);
            return (ulong)definitions.Count;
        }

        ulong Point(Point3d point) => Add($"CARTESIAN_POINT('',{Coordinates(point.X, point.Y, point.Z)})");

        ulong Direction(Vector3d vector) => Add($"DIRECTION('',{Coordinates(vector.X, vector.Y, vector.Z)})");

        ulong Axis(Point3d origin, Vector3d z, Vector3d x) =>
            Add($"AXIS2_PLACEMENT_3D('',#{Point(origin)},#{Direction(z)},#{Direction(x)})");

        ulong Plane(Point3d origin, Vector3d z, Vector3d x) => Add($"PLANE('',#{Axis(origin, z, x)})");

        (Point3d Point, ulong Id) Vertex(double x, double y, double z)
        {
            var point = new Point3d(x, y, z);
            return (point, Add($"VERTEX_POINT('',#{Point(point)})"));
        }

        ulong Edge(ulong start, ulong end, ulong curve) => Add($"EDGE_CURVE('',#{start},#{end},#{curve},.T.)");

        ulong Line((Point3d Point, ulong Id) start, (Point3d Point, ulong Id) end)
        {
            var delta = end.Point.OffsetFrom(start.Point);
            var length = delta.Length;
            var vector = Add($"VECTOR('',#{Direction(delta.Scale(1 / length))},{StepPart21Writer.FormatReal(length)})");
            return Edge(start.Id, end.Id, Add($"LINE('',#{Point(start.Point)},#{vector})"));
        }

        ulong Face(ulong surface, bool sense, (ulong Edge, bool Forward)[] first,
            (ulong Edge, bool Forward)[]? second = null, (ulong Edge, bool Forward)[]? third = null)
        {
            var bounds = new List<ulong> { Bound(first) };
            if (second is not null)
                bounds.Add(Bound(second));
            if (third is not null)
                bounds.Add(Bound(third));
            return Add($"ADVANCED_FACE('',{References(bounds)},#{surface},{Truth(sense)})");

            ulong Bound((ulong Edge, bool Forward)[] loop)
            {
                var edges = loop.Select(use => Add($"ORIENTED_EDGE('',*,*,#{use.Edge},{Truth(use.Forward)})"));
                var wire = Add($"EDGE_LOOP('',{References(edges)})");
                return Add($"FACE_BOUND('',#{wire},.T.)");
            }
        }

        static string Coordinates(double x, double y, double z) =>
            $"({StepPart21Writer.FormatReal(x)},{StepPart21Writer.FormatReal(y)},{StepPart21Writer.FormatReal(z)})";

        static string References(IEnumerable<ulong> ids) => $"({string.Join(',', ids.Select(id => $"#{id}"))})";

        static string Truth(bool value) => value ? ".T." : ".F.";
    }
}
