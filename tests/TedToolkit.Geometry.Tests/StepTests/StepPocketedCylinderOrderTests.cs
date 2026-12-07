// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts a_pocketed_cylinder_imports_the_same_whatever_order_its_bounds_are_listed_in
// in the pinned kernel's step_in/tests.rs (#20527).

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepPocketedCylinderOrderTests
{
    private const double Radius = 30;
    private const double Floor = 26;
    private const double HalfPocket = 4 * Math.PI / 180;
    private const double Bottom = -12;
    private const double Top = -3;
    private static readonly double[] PocketCenters = [Math.PI / 2, 7 * Math.PI / 6, 11 * Math.PI / 6];

    /// <summary>Keeps every radial pocket and the closed cylinder volume in the five authored boundary and shell orders.</summary>
    [Test]
    [Arguments("01234", false)]
    [Arguments("34012", false)]
    [Arguments("01234", true)]
    [Arguments("01243", false)]
    [Arguments("13042", true)]
    public async Task Should_keep_three_pockets_in_any_of_the_pinned_orders(string order, bool cylinderFirst)
    {
        var (exchange, collar, cone, pocketWalls) = CreateFixture(order, cylinderFirst);
        var result = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(failure => failure.Message)));
        await Assert.That(result.Bodies.Length).IsEqualTo(1);

        var imported = result.Bodies[0];
        var record = imported.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(record.Faces.Length).IsEqualTo(19);
        await Assert.That(record.Loops.Length).IsEqualTo(22);

        var collarIndex = imported.FaceOrigins.IndexOf(collar);
        var collarFace = record.Faces[collarIndex];
        await Assert.That(collarFace.SurfaceLabel is CylinderSurfaceRecord { Radius: Radius }).IsTrue();
        await Assert.That(collarFace.Loops.Length).IsEqualTo(4);
        var outer = record.Loops[collarFace.Loops[0]].Trims;
        var pair = outer.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2).ToArray();
        var seamId = new BrepEdgeId(pair[0].Edge!.Value);
        await Assert.That(pair[0].IsReversed).IsNotEqualTo(pair[1].IsReversed);
        var seamUses = body.GetRadialEdgeUses(seamId).ToArray();
        await Assert.That(seamUses.Length).IsEqualTo(2);
        await Assert.That(seamUses.All(use => use.Face.Index == collarIndex)).IsTrue();
        var seam = body.GetEdge(seamId);
        var a = seam.Curve.Evaluate(seam.Interval.Min);
        var b = seam.Curve.Evaluate(seam.Interval.Max, SplineKnotSide.Left);
        await Assert.That(Math.Min(a.Z, b.Z)).IsEqualTo(-15).Within(1e-8);
        await Assert.That(Math.Max(a.Z, b.Z)).IsEqualTo(0).Within(1e-8);
        await Assert.That(double.Hypot(a.X - b.X, a.Y - b.Y)).IsLessThan(1e-8);
        await Assert.That(double.Hypot(a.X, a.Y)).IsEqualTo(Radius).Within(1e-8);
        var seamAngle = Math.Atan2(a.Y, a.X);
        await Assert.That(PocketCenters.All(center => Math.Abs(Math.IEEERemainder(seamAngle - center, Math.Tau)) > HalfPocket)).IsTrue();

        var surface = new BrepFaceSurface3d(body.GetFace(new(collarIndex)));
        var useCurves = pair.Select(trim => UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve)).ToArray();
        for (var i = 0; i <= 8; i++)
        {
            var parameter = seam.Interval.Evaluate(i / 8d);
            var point = seam.Curve.Evaluate(parameter);
            var first = useCurves[0].Evaluate(parameter);
            var second = useCurves[1].Evaluate(parameter);
            await Assert.That(Math.Min(first.X, second.X)).IsEqualTo(surface.Domain.U.Min).Within(1e-10);
            await Assert.That(Math.Max(first.X, second.X)).IsEqualTo(surface.Domain.U.Max).Within(1e-10);
            await Assert.That(surface.Evaluate(first).OffsetFrom(point).Length).IsLessThan(1e-8);
            await Assert.That(surface.Evaluate(second).OffsetFrom(point).Length).IsLessThan(1e-8);
        }

        var coneIndex = imported.FaceOrigins.IndexOf(cone);
        var commonEdges = outer.Where(trim => trim.Edge != seamId.Index).Count(trim =>
            body.GetRadialEdgeUses(new(trim.Edge!.Value)).ToArray().Any(use => use.Face.Index == coneIndex));
        await Assert.That(commonEdges).IsGreaterThanOrEqualTo(2);

        var matched = new HashSet<int>();
        foreach (var hole in collarFace.Loops.Skip(1))
        {
            var trims = record.Loops[hole].Trims;
            await Assert.That(trims.Length).IsEqualTo(4);
            await Assert.That(trims.Select(trim => trim.Edge).Distinct().Count()).IsEqualTo(4);
            await Assert.That(trims.All(trim => outer.All(bound => bound.Edge != trim.Edge))).IsTrue();
            var neighbors = new HashSet<ulong>();
            foreach (var trim in trims)
            {
                var uses = body.GetRadialEdgeUses(new(trim.Edge!.Value)).ToArray();
                await Assert.That(uses.Length).IsEqualTo(2);
                await Assert.That(uses.Count(use => use.Face.Index == collarIndex)).IsEqualTo(1);
                neighbors.Add(imported.FaceOrigins[uses.Single(use => use.Face.Index != collarIndex).Face.Index]);
            }
            var pocket = Enumerable.Range(0, pocketWalls.Length).Single(i => neighbors.SetEquals(pocketWalls[i]));
            await Assert.That(matched.Add(pocket)).IsTrue();
        }
        await Assert.That(matched.Count).IsEqualTo(3);

        var cylinder = Math.PI * Radius * Radius * 15;
        var frustum = Math.PI * 4 / 3 * (Radius * Radius + Radius * 40 + 40 * 40);
        var pockets = 3 * HalfPocket * (Radius * Radius - Floor * Floor) * (Top - Bottom);
        var expected = cylinder + frustum - pockets;
        await Assert.That(Math.Abs(BrepOperations.Measure(record).Volume / expected - 1)).IsLessThan(1e-4);
    }

    private static (StepExchange Exchange, ulong Collar, ulong Cone, ulong[][] PocketWalls) CreateFixture(string order, bool cylinderFirst)
    {
        var file = new Part21Fixture();
        var zAxis = new Vector3d(0, 0, 1);
        var down = zAxis.Scale(-1);
        var yAxis = new Vector3d(0, 1, 0);
        var xAxis = new Vector3d(1, 0, 0);
        var bottomRim = Ring(-15, Radius);
        var topRim = Ring(0, Radius);
        var outerRim = Ring(4, 40);
        var bottomFace = file.Face(file.Plane(new(0, 0, -15), down, xAxis), file.Bound([(bottomRim, false)]));
        var topFace = file.Face(file.Plane(new(0, 0, 4), zAxis, xAxis), file.Bound([(outerRim, true)]));
        var coneAxis = file.Axis(default, zAxis, yAxis);
        var coneForm = file.Add($"CONICAL_SURFACE('',#{coneAxis},30.0,{Real(Math.Atan(2.5))})");
        var cone = file.Face(coneForm, file.Bound([(topRim, true)]), file.Bound([(outerRim, false)]));
        var faces = new List<ulong> { cone, bottomFace, topFace };
        var bounds = new List<ulong>();
        var pocketWalls = new List<ulong[]>();
        foreach (var center in PocketCenters)
        {
            var angles = new[] { center - HalfPocket, center + HalfPocket };
            var radial = Radial(center);
            var corners = new Vertex[2, 2, 2];
            for (var side = 0; side < 2; side++)
            for (var shell = 0; shell < 2; shell++)
            for (var height = 0; height < 2; height++)
                corners[side, shell, height] = file.Vertex(At(shell == 0 ? Floor : Radius, angles[side], height == 0 ? Bottom : Top));

            var arcTop = Arc(1, 1);
            var arcBottom = Arc(1, 0);
            var floorTop = Arc(0, 1);
            var floorBottom = Arc(0, 0);
            var riseA = file.Line(corners[0, 1, 0], corners[0, 1, 1]);
            var riseB = file.Line(corners[1, 1, 0], corners[1, 1, 1]);
            var floorRiseA = file.Line(corners[0, 0, 0], corners[0, 0, 1]);
            var floorRiseB = file.Line(corners[1, 0, 0], corners[1, 0, 1]);
            var outBottomA = file.Line(corners[0, 0, 0], corners[0, 1, 0]);
            var outBottomB = file.Line(corners[1, 0, 0], corners[1, 1, 0]);
            var outTopA = file.Line(corners[0, 0, 1], corners[0, 1, 1]);
            var outTopB = file.Line(corners[1, 0, 1], corners[1, 1, 1]);

            bounds.Add(file.Bound([(arcTop, true), (riseB, false), (arcBottom, false), (riseA, true)]));
            var floorForm = file.Cylinder(default, zAxis, radial, Floor);
            faces.Add(file.Face(floorForm, file.Bound([(floorRiseA, false), (floorBottom, true), (floorRiseB, true), (floorTop, false)])));
            var low = file.Face(file.Plane(At(Radius, center, Bottom), zAxis, radial),
                file.Bound([(arcBottom, true), (outBottomB, false), (floorBottom, false), (outBottomA, true)]));
            var high = file.Face(file.Plane(At(Radius, center, Top), down, radial),
                file.Bound([(outTopA, false), (floorTop, true), (outTopB, true), (arcTop, false)]));
            var sideA = file.Face(file.Plane(At(Radius, angles[0], Bottom), zAxis.Cross(Radial(angles[0])), Radial(angles[0])),
                file.Bound([(outBottomA, false), (floorRiseA, true), (outTopA, true), (riseA, false)]));
            var sideB = file.Face(file.Plane(At(Radius, angles[1], Bottom), Radial(angles[1]).Cross(zAxis), Radial(angles[1])),
                file.Bound([(riseB, true), (outTopB, false), (floorRiseB, false), (outBottomB, true)]));
            faces.AddRange([low, high, sideA, sideB]);
            pocketWalls.Add([low, high, sideA, sideB]);

            ulong Arc(int shell, int height)
            {
                var radius = shell == 0 ? Floor : Radius;
                var z = height == 0 ? Bottom : Top;
                var circle = file.Circle(new(0, 0, z), zAxis, radial, radius);
                return file.Edge(corners[0, shell, height], corners[1, shell, height], circle);
            }
        }

        bounds.Add(file.Bound([(bottomRim, true)]));
        bounds.Add(file.Bound([(topRim, false)]));
        var collarForm = file.Cylinder(new(0, 0, -7.5), down, yAxis, Radius);
        var collar = file.Face(collarForm, order.Select(digit => bounds[digit - '0']).ToArray());
        faces.Insert(cylinderFirst ? 0 : 1, collar);
        return (file.Solid(faces), collar, cone, [.. pocketWalls]);

        ulong Ring(double z, double radius)
        {
            var circle = file.Circle(new(0, 0, z), zAxis, yAxis, radius);
            var vertex = file.Vertex(new(0, radius, z));
            return file.Edge(vertex, vertex, circle);
        }

        static Vector3d Radial(double angle) => new(Math.Cos(angle), Math.Sin(angle), 0);
        static Point3d At(double radius, double angle, double z) => new(radius * Math.Cos(angle), radius * Math.Sin(angle), z);
    }

    private static string Real(double value) => StepPart21Writer.FormatReal(value);

    private readonly record struct Vertex(ulong Id, Point3d Point);

    private sealed class Part21Fixture
    {
        private readonly List<string> _entities = [];

        internal ulong Add(string definition)
        {
            _entities.Add(definition);
            return (ulong)_entities.Count;
        }

        internal ulong Axis(Point3d origin, Vector3d z, Vector3d x) =>
            Add($"AXIS2_PLACEMENT_3D('',#{Point(origin)},#{Direction(z)},#{Direction(x)})");

        internal ulong Plane(Point3d origin, Vector3d z, Vector3d x) => Add($"PLANE('',#{Axis(origin, z, x)})");

        internal ulong Circle(Point3d origin, Vector3d z, Vector3d x, double radius) =>
            Add($"CIRCLE('',#{Axis(origin, z, x)},{Real(radius)})");

        internal ulong Cylinder(Point3d origin, Vector3d z, Vector3d x, double radius) =>
            Add($"CYLINDRICAL_SURFACE('',#{Axis(origin, z, x)},{Real(radius)})");

        internal Vertex Vertex(Point3d point) => new(Add($"VERTEX_POINT('',#{Point(point)})"), point);

        internal ulong Edge(Vertex start, Vertex end, ulong curve) => Add($"EDGE_CURVE('',#{start.Id},#{end.Id},#{curve},.T.)");

        internal ulong Line(Vertex start, Vertex end)
        {
            var delta = end.Point.OffsetFrom(start.Point);
            var vector = Add($"VECTOR('',#{Direction(delta.Scale(1 / delta.Length))},1.)");
            return Edge(start, end, Add($"LINE('',#{Point(start.Point)},#{vector})"));
        }

        internal ulong Bound((ulong Edge, bool Forward)[] uses)
        {
            var ids = uses.Select(use => Add($"ORIENTED_EDGE('',*,*,#{use.Edge},{(use.Forward ? ".T." : ".F.")})"));
            var loop = Add($"EDGE_LOOP('',{References(ids)})");
            return Add($"FACE_BOUND('',#{loop},.T.)");
        }

        internal ulong Face(ulong surface, params ulong[] bounds) => Add($"ADVANCED_FACE('',{References(bounds)},#{surface},.T.)");

        internal StepExchange Solid(IReadOnlyList<ulong> faces)
        {
            var shell = Add($"CLOSED_SHELL('',{References(faces)})");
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
                FILE_NAME('pocketed-cylinder.stp','',(''),(''),'','','');
                FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
                ENDSEC;
                DATA;
                """;
            var data = string.Join('\n', _entities.Select((definition, i) => $"#{i + 1}={definition};"));
            return StepPart21.Parse($"{header}\n{data}\nENDSEC;\nEND-ISO-10303-21;\n");
        }

        private ulong Point(Point3d point) => Add($"CARTESIAN_POINT('',{Coordinates(point.X, point.Y, point.Z)})");

        private ulong Direction(Vector3d vector) => Add($"DIRECTION('',{Coordinates(vector.X, vector.Y, vector.Z)})");

        private static string Coordinates(double x, double y, double z) => $"({Real(x)},{Real(y)},{Real(z)})";

        private static string References(IEnumerable<ulong> ids) => $"({string.Join(',', ids.Select(id => $"#{id}"))})";
    }
}
