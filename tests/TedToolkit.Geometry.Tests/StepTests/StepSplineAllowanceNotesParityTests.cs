// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/assembly.rs::raise_edges and its body notes.

using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSplineAllowanceNotesParityTests
{
    private const double Stated = 1e-5;
    private const double Bow = 8e-6;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_distinguish_a_fitted_pcurve_allowance_from_a_producer_gap(bool authored)
    {
        // The spatial edge bows 8e-6 mm below the lower boundary of the patch.
        // At the midpoint 1.5 × gap exceeds the file tolerance, yet the fit holds it.
        var imported = StepGeometryReader.ReadSolids(BowedSheet(authored, adjacent: false));
        await Assert.That(imported.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", imported.Failures.Select(f => f.Message)));
        var body = imported.Bodies.Single();
        await Assert.That(body.ToleranceMillimeters).IsEqualTo(Stated).Within(1e-14);
        await Assert.That(body.Record.Edges.Length).IsEqualTo(4);
        var edge = body.Record.Edges.Single(e => e.Tolerance > Stated * 1.01);
        await Assert.That(edge.Tolerance).IsGreaterThanOrEqualTo(2 * Bow - 1e-12);
        await Assert.That(edge.Tolerance).IsLessThanOrEqualTo(2 * Bow + .02 * Stated);
        var trim = body.Record.Loops.Single().Trims.Single(t => t.Edge == body.Record.Edges.IndexOf(edge));
        var parameters = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve!);
        var uv = parameters.Evaluate(.5);
        var point = CurveConverter.ToKernel(edge.Curve).Evaluate(.5);
        var lifted = new Point3d(10 * uv.X, 10 * uv.Y, 5 + uv.X * uv.Y);
        var gap = lifted.OffsetFrom(point).Length;
        await Assert.That(gap).IsEqualTo(Bow).Within(1e-10);
        await Assert.That(1.5 * gap).IsGreaterThan(Stated);
        await Assert.That(gap).IsLessThanOrEqualTo(2 * Stated);
        if (authored)
            await CheckSingleNote(body, edge.Tolerance);
        else
            await Assert.That(body.Notes.Any(n => n.Contains("edges lie off", StringComparison.Ordinal))).IsFalse();
    }

    [Test]
    public async Task Should_keep_the_reported_shared_edge_and_use_its_final_allowance_after_fitting()
    {
        // The first patch supplies a pcurve 7e-6 mm from its edge at t=.5. The second
        // patch fits its own trim at 8e-6. The new gap is inside the fitting allowance,
        // yet it raises an edge already named by the preceding face.
        var result = StepGeometryReader.ReadSolids(BowedSheet(authored: true, adjacent: true));
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(f => f.Message)));
        var body = result.Bodies.Single();
        await Assert.That((body.Record.Faces.Length, body.Record.Edges.Length)).IsEqualTo((2, 7));
        var shared = body.Record.Loops.SelectMany(loop => loop.Trims).GroupBy(use => use.Edge!.Value).Single(group => group.Count() == 2);
        var edge = body.Record.Edges[shared.Key];
        await Assert.That(edge.Tolerance).IsGreaterThanOrEqualTo(2 * Bow - 1e-12);
        await Assert.That(edge.Tolerance).IsLessThanOrEqualTo(2 * Bow + .02 * Stated);
        await Assert.That(body.Record.Edges.Count(e => e.Tolerance > Stated * 1.01)).IsEqualTo(1);
        await CheckSingleNote(body, edge.Tolerance);
    }

    private static async Task CheckSingleNote(StepImportedBody body, double reach)
    {
        // The proof can conservatively round up. Compare the note with the committed
        // edge value at the pin's three decimal places and unpadded exponent.
        var expected = FormattableString.Invariant(
            $"1 edges lie off their faces' surfaces by more than 0.00001 mm: their tolerances are the gaps they have (up to {reach * 1e5:F3}e-5 mm)");
        await Assert.That(body.Notes.Single(n => n.Contains("edges lie off", StringComparison.Ordinal))).IsEqualTo(expected);
    }

    private static StepExchange BowedSheet(bool authored, bool adjacent)
    {
        var data = new StringBuilder();
        var id = 0UL;
        var a = Point(0, 0, 5);
        var b = Point(10, 0, 5);
        var c = Point(10, 10, 6);
        var d = Point(0, 10, 5);
        var av = Vertex(a);
        var bv = Vertex(b);
        var cv = Vertex(c);
        var dv = Vertex(d);
        var patch = adjacent
            ? Add($"B_SPLINE_SURFACE_WITH_KNOTS('',2,1,((#{a},#{d}),(#{Point(5, 0, 5 - 2e-6)},#{Point(5, 10, 5.5)}),(#{b},#{c})),.UNSPECIFIED.,.F.,.F.,.F.,(3,3),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.)")
            : Bilinear(a, d, b, c);
        var uvContext = Add("(GEOMETRIC_REPRESENTATION_CONTEXT(2)REPRESENTATION_CONTEXT('',''))");
        var middle = Point(5, 0, 5 - 2 * Bow);
        var spatial = Add($"B_SPLINE_CURVE_WITH_KNOTS('',2,(#{a},#{middle},#{b}),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.)");
        var bottom = Edge(av, bv, spatial, (0, 0), (1, 0));
        var right = Edge(bv, cv, Straight(b, c), (1, 0), (1, 1));
        var top = Edge(cv, dv, Straight(c, d), (1, 1), (0, 1));
        var left = Edge(dv, av, Straight(d, a), (0, 1), (0, 0));
        var face = Face(patch, Use(bottom), Use(right), Use(top), Use(left));
        var faces = $"#{face}";
        if (adjacent)
        {
            var e = Point(0, -10, 5);
            var f = Point(10, -10, 6);
            var ev = Vertex(e);
            var fv = Vertex(f);
            var neighbor = Bilinear(e, a, f, b);
            var start = Edge(av, ev, Straight(a, e));
            var across = Edge(ev, fv, Straight(e, f));
            var end = Edge(fv, bv, Straight(f, b));
            var next = Face(neighbor, Use(bottom, reverse: true), Use(start), Use(across), Use(end));
            faces += $",#{next}";
        }

        var shell = Add($"OPEN_SHELL('',({faces}))");
        var model = Add($"SHELL_BASED_SURFACE_MODEL('strip',(#{shell}))");
        var length = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        var angle = Add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        var solid = Add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
        var stated = Add($"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({Real(Stated)}),#{length},'distance_accuracy_value','')");
        var context = Add($"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{stated}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle},#{solid}))REPRESENTATION_CONTEXT('',''))");
        Add($"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{model}),#{context})");
        return StepPart21.Parse("ISO-10303-21;\nHEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n" +
            data + "ENDSEC;\nEND-ISO-10303-21;\n");

        ulong Add(string entity)
        {
            var next = ++id;
            data.Append('#').Append(next).Append('=').Append(entity).Append(";\n");
            return next;
        }

        ulong Point(double x, double y, double z) => Add($"CARTESIAN_POINT('',({Real(x)},{Real(y)},{Real(z)}))");
        ulong Vertex(ulong p) => Add($"VERTEX_POINT('',#{p})");
        ulong Bilinear(ulong low, ulong high, ulong nextLow, ulong nextHigh) =>
            Add($"B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#{low},#{high}),(#{nextLow},#{nextHigh})),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.)");
        ulong Straight(ulong start, ulong end) =>
            Add($"B_SPLINE_CURVE_WITH_KNOTS('',1,(#{start},#{end}),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.)");

        ulong Edge(ulong start, ulong end, ulong support, (int U, int V)? lo = null, (int U, int V)? hi = null)
        {
            if (authored && lo is { } first && hi is { } last)
            {
                var uv0 = Add($"CARTESIAN_POINT('',({first.U}.,{first.V}.))");
                var uv1 = Add($"CARTESIAN_POINT('',({last.U}.,{last.V}.))");
                var guide = Straight(uv0, uv1);
                var definition = Add($"DEFINITIONAL_REPRESENTATION('',(#{guide}),#{uvContext})");
                var trim = Add($"PCURVE('',#{patch},#{definition})");
                support = Add($"SURFACE_CURVE('',#{support},(#{trim}),.CURVE_3D.)");
            }
            return Add($"EDGE_CURVE('',#{start},#{end},#{support},.T.)");
        }

        ulong Use(ulong edge, bool reverse = false) =>
            Add($"ORIENTED_EDGE('',*,*,#{edge},{(reverse ? ".F." : ".T.")})");

        ulong Face(ulong support, ulong first, ulong second, ulong third, ulong fourth)
        {
            var loop = Add($"EDGE_LOOP('',(#{first},#{second},#{third},#{fourth}))");
            var bound = Add($"FACE_OUTER_BOUND('',#{loop},.T.)");
            return Add($"ADVANCED_FACE('',(#{bound}),#{support},.T.)");
        }

        static string Real(double value) => StepPart21Writer.FormatReal(value);
    }
}
