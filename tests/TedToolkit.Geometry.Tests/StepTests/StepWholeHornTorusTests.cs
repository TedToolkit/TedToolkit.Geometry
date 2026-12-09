// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the equator-start cases in solidcore-step/src/topology_tests.rs::full_horn_torus_face.

using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepWholeHornTorusTests
{
    private const double Radius = 5;

    /// <summary>Imports the full horn on its revolution chart with one shared pinch and a split meridian.</summary>
    [Test]
    [Arguments(true, false, 0d, false)]
    [Arguments(true, true, 0d, false)]
    [Arguments(true, false, .7, false)]
    [Arguments(true, false, 0d, true)]
    [Arguments(false, false, .4, false)]
    public async Task Should_close_an_equator_start_horn_with_its_authored_meridian(bool parallel, bool tipped,
        double longitude, bool degenerate)
    {
        var (text, frame, faceId) = MakeHorn(parallel, tipped, longitude, degenerate);
        var result = StepGeometryReader.ReadSolids(StepPart21.Parse(text));
        await Assert.That(result.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var imported = result.Bodies.Single();
        var record = imported.Record;
        await Assert.That(imported.FaceOrigins.SequenceEqual(new[] { faceId })).IsTrue();
        await Assert.That((record.Regions.Length, record.Shells.Length, record.Faces.Length, record.Edges.Length, record.Vertices.Length))
            .IsEqualTo((2, 1, 1, 2, 2));

        var face = record.Faces.Single();
        var domain = face.ModeledDomain ?? throw new InvalidOperationException("The horn torus has no modeled chart.");
        await Assert.That(face.SurfaceLabel is PlacedRevolutionSurfaceRecord).IsTrue();
        var trims = record.Loops.Single().Trims;
        var poles = trims.Where(trim => trim.SingularVertex.HasValue).ToArray();
        await Assert.That(poles.Length).IsEqualTo(2);
        var pole = poles[0].SingularVertex!.Value;
        await Assert.That(poles[1].SingularVertex).IsEqualTo((int?)pole);
        var point = record.Vertices[pole].Point;
        await Assert.That(double.Hypot(double.Hypot(point.X - frame.Origin.X, point.Y - frame.Origin.Y),
            point.Z - frame.Origin.Z)).IsLessThanOrEqualTo(1e-12);
        var poleEnds = poles.Select(trim => ((SplineCurve2dRecord)trim.ParameterCurve).Controls[0].Y).Order().ToArray();
        await Assert.That(poleEnds.SequenceEqual(new[] { domain.VStart, domain.VEnd })).IsTrue();

        for (var i = 0; i < record.Edges.Length; i++)
        {
            var edge = record.Edges[i];
            var uses = trims.Where(trim => trim.Edge == i).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses.Count(trim => trim.IsReversed)).IsEqualTo(1);
            await Assert.That(edge.StartVertex == pole || edge.EndVertex == pole).IsTrue();
            var longitudes = uses.Select(trim => ((SplineCurve2dRecord)trim.ParameterCurve).Controls[0].X).Order().ToArray();
            await Assert.That(longitudes.SequenceEqual(new[] { domain.UStart, domain.UEnd })).IsTrue();
        }
        record.ValidateTopology(requireMatchingTrimParameters: true);

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckTopology()).IsEmpty();
        var area = 4 * Math.PI * Math.PI * Radius * Radius;
        var volume = 2 * Math.PI * Math.PI * Radius * Radius * Radius;
        await Assert.That(body.GetSurfaceArea(1e-6)).IsEqualTo(area).Within(1e-6 * area);
        await Assert.That(body.GetVolume(1e-6)).IsEqualTo(volume).Within(1e-6 * volume);
    }

    /// <summary>Rejects a false equator match hidden by rounding the translated meridian and vertex.</summary>
    [Test]
    public async Task Should_not_rebuild_a_horn_from_a_world_rounding_match()
    {
        const double originX = 1 << 29;
        const double tolerance = 1e-7;
        var radius = Radius + 3 * Math.ScaleB(1, -27);
        var (text, _, _) = MakeHorn(parallel: false, tipped: false, longitude: 0, degenerate: false,
            originX, radius, tolerance);
        var exchange = StepPart21.Parse(text);
        var records = new StepGeometryRecordReader(exchange);
        await Assert.That(records.ReadPoint(1).X).IsEqualTo(originX + 10);
        await Assert.That(records.ReadPoint(3).X).IsEqualTo(originX + 5);
        await Assert.That(2 * radius - 10).IsGreaterThan(tolerance / 4);
        await Assert.That(radius - 5).IsLessThan(tolerance);

        var result = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(result.Bodies.Any(imported => imported.Record is { Vertices.Length: 2, Edges.Length: 2 } record &&
            record.Loops.Any(loop => loop.Trims.Count(trim => trim.SingularVertex.HasValue) == 2))).IsFalse();
    }

    private static (string Text, Frame3d Frame, ulong Face) MakeHorn(bool parallel, bool tipped, double longitude, bool degenerate,
        double originX = 0, double radius = Radius, double? uncertainty = null)
    {
        var frame = Frame3d.Identity.Translate(new(originX, 0, 0));
        if (tipped && !Frame3d.TryCreate(new(17.3, -9.4, 5.2), new(2, -1, 0), new(3, 6, -5), out frame))
            throw new InvalidOperationException("The horn torus fixture frame is invalid.");

        var axis = frame.ZAxis;
        var radial = AddVector(Scale(frame.XAxis, Math.Cos(longitude)), Scale(frame.YAxis, Math.Sin(longitude)));
        var tangent = Cross(axis, radial);
        var data = new StringBuilder();
        var next = 1UL;
        var equatorPoint = AddPoint(Along(frame.Origin, radial, 2 * radius));
        var vertex = Add($"VERTEX_POINT('',#{equatorPoint})");
        var meridianPlacement = Placement(Along(frame.Origin, radial, radius), Scale(tangent, -1), radial);
        var meridian = Add($"CIRCLE('',#{meridianPlacement},{Real(radius)})");
        var meridianEdge = Add($"EDGE_CURVE('',#{vertex},#{vertex},#{meridian},.T.)");
        var uses = new List<ulong> { Use(meridianEdge, forward: false) };
        if (parallel)
        {
            var ringPlacement = Placement(frame.Origin, axis, radial);
            var ring = Add($"CIRCLE('',#{ringPlacement},{Real(2 * radius)})");
            var ringEdge = Add($"EDGE_CURVE('',#{vertex},#{vertex},#{ring},.T.)");
            uses.Add(Use(ringEdge, forward: true));
            uses.Add(Use(meridianEdge, forward: true));
            uses.Add(Use(ringEdge, forward: false));
        }
        else
        {
            uses.Add(Use(meridianEdge, forward: true));
        }

        var loop = Add($"EDGE_LOOP('',({References(uses)}))");
        var bound = Add($"FACE_OUTER_BOUND('',#{loop},.T.)");
        var support = Placement(frame.Origin, axis, frame.XAxis);
        var surface = degenerate
            ? Add($"DEGENERATE_TOROIDAL_SURFACE('',#{support},{Real(radius)},{Real(radius)},.T.)")
            : Add($"TOROIDAL_SURFACE('',#{support},{Real(radius)},{Real(radius)})");
        var face = Add($"ADVANCED_FACE('',(#{bound}),#{surface},.T.)");
        var shell = Add($"CLOSED_SHELL('',(#{face}))");
        var solid = Add($"MANIFOLD_SOLID_BREP('Ring',#{shell})");
        var length = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        var angle = Add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        var solidAngle = Add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
        var accuracy = Add($"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({Real(uncertainty ?? (tipped || longitude != 0 ? 1e-7 : 2e-5))}),#{length},'distance_accuracy_value','')");
        var context = Add($"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{accuracy}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle},#{solidAngle}))REPRESENTATION_CONTEXT('',''))");
        Add($"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{solid}),#{context})");
        return ("ISO-10303-21;\nHEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n" + data +
            "ENDSEC;\nEND-ISO-10303-21;\n", frame, face);

        ulong Add(string entity)
        {
            var id = next++;
            data.Append('#').Append(id).Append('=').Append(entity).Append(";\n");
            return id;
        }

        ulong Placement(Point3d center, Vector3d normal, Vector3d x) =>
            Add($"AXIS2_PLACEMENT_3D('',#{AddPoint(center)},#{AddDirection(normal)},#{AddDirection(x)})");
        ulong AddPoint(Point3d point) => Add($"CARTESIAN_POINT('',({Real(point.X)},{Real(point.Y)},{Real(point.Z)}))");
        ulong AddDirection(Vector3d vector) => Add($"DIRECTION('',({Real(vector.X)},{Real(vector.Y)},{Real(vector.Z)}))");
        ulong Use(ulong edge, bool forward) => Add($"ORIENTED_EDGE('',*,*,#{edge},{(forward ? ".T." : ".F.")})");
        static Vector3d AddVector(Vector3d a, Vector3d b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        static Vector3d Scale(Vector3d vector, double factor) => new(vector.X * factor, vector.Y * factor, vector.Z * factor);
        static Vector3d Cross(Vector3d a, Vector3d b) =>
            new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
        static Point3d Along(Point3d point, Vector3d vector, double amount) =>
            new(point.X + vector.X * amount, point.Y + vector.Y * amount, point.Z + vector.Z * amount);
        static string References(IEnumerable<ulong> ids) => string.Join(",", ids.Select(id => $"#{id}"));
        static string Real(double value) => StepPart21Writer.FormatReal(value);
    }
}
