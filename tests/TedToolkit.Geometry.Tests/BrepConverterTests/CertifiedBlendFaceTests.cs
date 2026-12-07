using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tests.BrepPrimitivesTests;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class CertifiedBlendFaceTests
{
    private static readonly BrepFaceId FaceId = new(0);
    private const double Bound = 1e-7;
    private const double Radius = .47;

    [Test]
    public async Task Should_write_a_certified_blend_net_and_its_deviation_to_cadir()
    {
        var definition = CreateSplineSupportRound("polynomial");
        await Assert.That(definition.TryCreateSplineForm(Bound, out var certified)).IsTrue();
        var form = certified!.NurbsForm;
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(body) with { Tolerance = Bound / 10 };
        var face = record.Faces.Single();
        var blend = face.ProceduralBlend!;
        var bytes = CadIrGeometryWriter.WriteBody(record, "toolkit:blend");
        using var document = JsonDocument.Parse(bytes);
        var wireFace = document.RootElement.GetProperty("model").GetProperty("faces")[0];
        await Assert.That(wireFace.GetProperty("tolerance").GetDouble()).IsEqualTo(Bound);
        var imported = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var restored = imported.Regions.Single().Record;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var surface = SurfaceConverter.ToKernel(restored.Faces.Single().Surface!);
        await Assert.That(surface.Evaluate(.4, .6).OffsetFrom(form.Evaluate(.4, .6)).Length).IsLessThan(1e-12);
        await Assert.That(restored.Tolerance!.Value).IsEqualTo(Bound);

        var wrongMap = blend.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var forged = record with { Faces = [face with { ProceduralBlend = blend with { Map = wrongMap } }] };
        await Assert.That(() => CadIrGeometryWriter.WriteBody(forged, "toolkit:invalid")).Throws<ArgumentException>();
    }

    /// <summary>Checks the certified jump and the face query's outgoing point and normal at the support knot.</summary>
    [Test]
    [Arguments("jump-knot", 3)]
    [Arguments("c1-knot", 2)]
    [Arguments("c1-knot", 3)]
    public async Task Should_bound_both_positions_when_the_section_jumps_at_a_support_knot(string mode, int order)
    {
        const double across = .42;
        var key = $"face-spline-support-{mode}-g{order}";
        var definition = CreateHighOrderSplineSupportRound(mode, order, .3);
        var native = await SolidCoreReference.ReadObservations("spline_round_knot_crossing", "TEDTOOLKIT_SPLINE_ROUND_KNOT_CROSSING_REFERENCE");
        var tolerance = mode == "c1-knot" ? native[$"{key}-bound"].Single() : 5e-6;
        var station = native[$"{key}-crossing"].Single();
        var limits = native[$"{key}-limits"];
        var incoming = new Point3d(limits[0], limits[1], limits[2]);
        var outgoing = new Point3d(limits[9], limits[10], limits[11]);
        await Assert.That(incoming.OffsetFrom(outgoing).Length).IsGreaterThan(1e-7);
        if (mode == "c1-knot")
            await AssertOffsetJacobianJump(definition, station);
        await Assert.That(definition.TryCreateSplineForm(tolerance, out var certified)).IsTrue();
        var form = certified!.NurbsForm;
        var knot = form.KnotsU.ToArray().MinBy(parameter => Math.Abs(parameter - station));
        await Assert.That(Math.Abs(knot - station)).IsLessThan(1e-11);
        var shared = form.Evaluate(knot, across);
        await Assert.That(shared.OffsetFrom(outgoing).Length).IsLessThan(1e-8);
        await Assert.That(shared.OffsetFrom(incoming).Length).IsLessThan(tolerance);
        await Assert.That(definition.TryCreateSplineForm(1e-9, out _)).IsFalse();

        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, tolerance);
        var record = BrepConverter.ToRecord(body);
        var restored = BrepConverter.ToKernel(record, validateTopology: true).GetFace(FaceId).ProceduralBlend!;
        var surface = BrepOperations.GetFaceSurface(record, FaceId);
        var uv = new Point2d(station, across);
        await Assert.That(surface.Evaluate(uv).OffsetFrom(outgoing).Length).IsLessThan(1e-9);
        await Assert.That(surface.TryGetNormal(uv, out var normal)).IsTrue();
        var nativeCross = new Vector3d(limits[12], limits[13], limits[14]).Cross(new(limits[15], limits[16], limits[17]));
        await Assert.That(nativeCross.TryNormalizeDirection(out var expectedNormal)).IsTrue();
        await Assert.That(normal.Subtract(expectedNormal).Length).IsLessThan(1e-8);
        for (var i = 0; i < 2; i++)
        {
            var j = 9 * i;
            var side = i == 0 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var (point, du, dv) = restored.EvaluateWithDerivatives(station, across, side);
            await Assert.That(point.OffsetFrom(i == 0 ? incoming : outgoing).Length).IsLessThan(1e-9);
            await Assert.That(du.Subtract(new(limits[j + 3], limits[j + 4], limits[j + 5])).Length).IsLessThan(1e-8);
            await Assert.That(dv.Subtract(new(limits[j + 6], limits[j + 7], limits[j + 8])).Length).IsLessThan(1e-8);
        }
        var row = native[key];
        for (var i = 0; i < row.Length; i += 11)
        {
            var (point, du, dv) = restored.EvaluateWithDerivatives(row[i], row[i + 1]);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-9);
            await Assert.That(du.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-8);
            await Assert.That(dv.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-8);
        }
        foreach (var s in new[] { station - 1e-6, station - 1e-9, station + 1e-9, station + 1e-6 })
            await Assert.That(restored.Evaluate(s, across).OffsetFrom(form.Evaluate(s, across)).Length).IsLessThan(tolerance);

        var cropped = form.Extract(new Bounds2d(.25, .2, .75, .8)).ReverseU().SwapUV();
        var map = new ProceduralBlendParameterMap(new(1, 0), new(-1, 1), SwapAxes: true);
        var mapped = BrepPrimitives.CreateRectangularSplineSheet(cropped, null).WithProceduralBlend(FaceId, definition, tolerance, map);
        var imported = BrepConverter.ToKernel(BrepConverter.ToRecord(mapped), validateTopology: true).GetFace(FaceId).ProceduralBlend!;
        var mappedBefore = imported.Evaluate(across, 1 - station, SplineKnotSide.Left);
        var mappedAfter = imported.Evaluate(across, 1 - station, SplineKnotSide.Right);
        await Assert.That(mappedBefore.OffsetFrom(outgoing).Length).IsLessThan(1e-9);
        await Assert.That(mappedAfter.OffsetFrom(incoming).Length).IsLessThan(1e-9);
        await Assert.That(mappedAfter.OffsetFrom(cropped.Evaluate(across, 1 - station)).Length).IsLessThan(tolerance);

        await Assert.That(native[$"{key}-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attach = face.ProceduralBlend!;
        var tightFace = face with { ProceduralBlend = attach with { FormDeviationBound = 1e-9 } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, tightFace) }))
            .Throws<ArgumentException>();
        var wrongMap = attach.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = attach with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrongFace) }))
            .Throws<ArgumentException>();
    }

    private static async Task AssertOffsetJacobianJump(HighOrderRoundSurface3d definition, double station)
    {
        var first = definition.First;
        var foot = ReadSplineSupportStation(first, definition.Second, definition.Leader, station).First.Parameters;
        var support = (BSplineSurface)first.Surface;
        const double knot = .5;
        const double step = 1e-6;
        var left = Offset(knot, SplineKnotSide.Left);
        var right = Offset(knot, SplineKnotSide.Right);
        var leftColumn = left.OffsetFrom(Offset(knot - step, SplineKnotSide.Left)).Divide(step);
        var rightColumn = Offset(knot + step, SplineKnotSide.Right).OffsetFrom(right).Divide(step);
        await Assert.That(left.OffsetFrom(right).Length).IsLessThan(1e-12);
        await Assert.That(leftColumn.Subtract(rightColumn).Length).IsGreaterThan(1e-3);

        Point3d Offset(double v, SplineKnotSide side)
        {
            var (point, du, dv) = support.EvaluateWithDerivatives(foot.X, v, SplineKnotSide.Right, side);
            var normal = du.Cross(dv);
            return point.Along(normal, first.SignedOffset / normal.Length);
        }
    }

    [Test]
    [Arguments("smooth-knot")]
    [Arguments("split-knot")]
    [Arguments("jump-knot")]
    public async Task Should_certify_a_round_when_the_contact_crosses_a_support_knot(string mode)
    {
        var definition = CreateHighOrderSplineSupportRound(mode, 2, .3);
        await Assert.That(definition.TryCreateSplineForm(Bound, out var certified)).IsTrue();
        var form = certified!.NurbsForm;
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(body);
        var restored = BrepConverter.ToKernel(record, validateTopology: true).GetFace(FaceId).ProceduralBlend!;
        var native = await SolidCoreReference.ReadObservations("spline_round_knot_crossing", "TEDTOOLKIT_SPLINE_ROUND_KNOT_CROSSING_REFERENCE");
        var name = $"face-spline-support-{mode}-g2";
        var knotStation = native[$"{name}-crossing"].Single();
        if (mode != "smooth-knot")
        {
            var join = form.KnotsU.ToArray().MinBy(k => Math.Abs(k - knotStation));
            await Assert.That(Math.Abs(join - knotStation)).IsLessThan(1e-11);
            if (mode == "jump-knot")
            {
                var limits = native[$"{name}-limits"];
                var leftRate = new Vector3d(limits[3], limits[4], limits[5]);
                var rightRate = new Vector3d(limits[12], limits[13], limits[14]);
                await Assert.That(leftRate.Subtract(rightRate).Length).IsGreaterThan(4e-5);
                for (var i = 0; i < 2; i++)
                {
                    var j = i * 9;
                    var side = i == 0 ? SplineKnotSide.Left : SplineKnotSide.Right;
                    var oneSided = restored.EvaluateWithDerivatives(knotStation, .42, side);
                    var expectedRate = i == 0 ? leftRate : rightRate;
                    await Assert.That(oneSided.Point.OffsetFrom(new(limits[j], limits[j + 1], limits[j + 2])).Length).IsLessThan(1e-9);
                    await Assert.That(oneSided.DerivativeU.Subtract(expectedRate).Length).IsLessThan(1e-8);
                    await Assert.That(oneSided.DerivativeV.Subtract(new(limits[j + 6], limits[j + 7], limits[j + 8])).Length).IsLessThan(1e-8);
                    var splineSide = form.EvaluateWithDerivatives(join, .42, side, SplineKnotSide.Right);
                    await Assert.That(splineSide.DerivativeU.Subtract(expectedRate).Length).IsLessThan(1e-7);
                }
            }
            var cropped = form.Extract(new Bounds2d(.25, .2, .75, .8)).ReverseU().SwapUV();
            var map = new ProceduralBlendParameterMap(new(1, 0), new(-1, 1), SwapAxes: true);
            var reversed = BrepPrimitives.CreateRectangularSplineSheet(cropped, null).WithProceduralBlend(FaceId, definition, Bound, map);
            var imported = BrepConverter.ToKernel(BrepConverter.ToRecord(reversed), validateTopology: true).GetFace(FaceId).ProceduralBlend!;
            var actual = imported.EvaluateWithDerivatives(.42, 1 - knotStation);
            var expected = definition.EvaluateWithDerivatives(knotStation, .42, SplineKnotSide.Left);
            await Assert.That(actual.Point.OffsetFrom(expected.Point).Length).IsLessThan(1e-12);
            await Assert.That(actual.DerivativeU.Subtract(expected.DerivativeV).Length).IsLessThan(1e-12);
            await Assert.That(actual.DerivativeV.Add(expected.DerivativeU).Length).IsLessThan(1e-12);
            await Assert.That(actual.Point.OffsetFrom(cropped.Evaluate(.42, 1 - knotStation)).Length).IsLessThan(Bound);
        }
        var crossing = ReadSplineSupportStation(definition.First, definition.Second, definition.Leader, knotStation);
        await Assert.That(crossing.First.Parameters.Y).IsEqualTo(.5).Within(1e-10);
        foreach (var parameter in new[] { knotStation - 1e-6, knotStation, knotStation + 1e-6 })
        {
            var point = restored.Evaluate(parameter, .4);
            await Assert.That(point.OffsetFrom(form.Evaluate(parameter, .4)).Length).IsLessThan(Bound);
        }
        var row = native[name];
        for (var i = 0; i < row.Length; i += 11)
        {
            var (point, du, dv) = restored.EvaluateWithDerivatives(row[i], row[i + 1]);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-9);
            await Assert.That(du.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-8);
            await Assert.That(dv.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-8);
        }
        await Assert.That(native[$"{name}-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attach = face.ProceduralBlend!;
        var wrongMap = attach.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = attach with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrongFace) }))
            .Throws<ArgumentException>();
    }

    [Test]
    [Arguments("polynomial", 2)]
    [Arguments("curved-leader", 3)]
    [Arguments("two-splines", 4)]
    public async Task Should_certify_and_reload_varying_equal_area_spline_rounds_like_solidcore(string mode, int order)
    {
        var definition = CreateHighOrderSplineSupportRound(mode, order, null);
        await Assert.That(definition.TryCreateSplineForm(Bound, out var certified)).IsTrue();
        var form = certified!.NurbsForm;
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(body);
        var json = JsonSerializer.Serialize(record);
        var rebuilt = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(rebuilt))).IsEqualTo(json);
        var restored = rebuilt.GetFace(FaceId).ProceduralBlend!;
        var native = await SolidCoreReference.ReadObservations("equal_area_spline_rounds", "TEDTOOLKIT_EQUAL_AREA_SPLINE_ROUNDS_REFERENCE");
        var name = $"face-spline-support-{mode}-g{order}-equal-area";
        var weights = native[$"{name}-weights"];
        await Assert.That(Math.Abs(weights[0] - weights[1])).IsGreaterThan(1e-4);
        for (var i = 0; i < 2; i++)
        {
            var station = ReadSplineSupportStation(definition.First, definition.Second, definition.Leader, i);
            var first = station.First.Normal;
            var second = station.Second.Normal;
            var wedge = Math.PI - Math.Atan2(first.Cross(second).Length, first.Dot(second));
            await Assert.That(ExactRoundBuilder.GetEqualAreaThumbweight(order, wedge)).IsEqualTo(weights[i]).Within(1e-10);
        }

        var row = native[name];
        for (var i = 0; i < row.Length; i += 11)
        {
            var (point, du, dv) = restored.EvaluateWithDerivatives(row[i], row[i + 1]);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-9);
            await Assert.That(du.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-8);
            await Assert.That(dv.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-8);
            await Assert.That(point.OffsetFrom(form.Evaluate(row[i], row[i + 1])).Length).IsLessThan(Bound);
        }
        var firstSection = form.CreateIsoCurveAtU(0);
        var lastSection = form.CreateIsoCurveAtU(1);
        var index = firstSection.Weights.Length / 2;
        await Assert.That(Math.Abs(firstSection.Weights[index] / firstSection.Weights[0] -
            lastSection.Weights[index] / lastSection.Weights[0])).IsGreaterThan(1e-4);

        await Assert.That(native[$"{name}-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attach = face.ProceduralBlend!;
        var wrongMap = attach.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = attach with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrongFace) }))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_recertify_a_cropped_and_reversed_equal_area_spline_round()
    {
        var definition = CreateHighOrderSplineSupportRound("curved-leader", 3, null);
        await Assert.That(definition.TryCreateSplineForm(new(.22, .78), Bound, out var certified)).IsTrue();
        var form = certified!.NurbsForm.Extract(new Bounds2d(.22, .17, .78, .83)).SwapUV().ReverseU();
        var map = new ProceduralBlendParameterMap(new(0, 1), new(1, -1), SwapAxes: true);
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound, map);
        var restored = BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true).GetFace(FaceId).ProceduralBlend!;
        var actual = restored.EvaluateWithDerivatives(.38, .54);
        var expected = definition.EvaluateWithDerivatives(.54, .62);
        await Assert.That(actual.Point.OffsetFrom(expected.Point).Length).IsLessThan(1e-12);
        await Assert.That(actual.DerivativeU.Add(expected.DerivativeV).Length).IsLessThan(1e-12);
        await Assert.That(actual.DerivativeV.Subtract(expected.DerivativeU).Length).IsLessThan(1e-12);
        await Assert.That(actual.Point.OffsetFrom(form.Evaluate(.38, .54)).Length).IsLessThan(Bound);
    }

    [Test]
    [Arguments("polynomial", 2, .3)]
    [Arguments("two-splines", 3, -.35)]
    [Arguments("curved-leader", 4, .3)]
    public async Task Should_certify_and_reload_high_order_spline_support_rounds_like_solidcore(string mode, int order, double weight)
    {
        var definition = CreateHighOrderSplineSupportRound(mode, order, weight);
        await Assert.That(definition.TryCreateSplineForm(Bound, out var certified)).IsTrue();
        var form = certified!.NurbsForm;
        await Assert.That(form.DegreeU).IsEqualTo(3);
        await Assert.That(form.DegreeV).IsEqualTo(3 * order + 1);
        if (mode == "curved-leader")
            await Assert.That(form.KnotsU.Contains(.57)).IsTrue();
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(body);
        var json = JsonSerializer.Serialize(record);
        var imported = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(imported))).IsEqualTo(json);
        var restored = imported.GetFace(FaceId).ProceduralBlend!;
        var native = await ReadNative();
        var name = $"face-spline-support-{mode}-g{order}";
        var row = native[name];
        for (var i = 0; i < row.Length; i += 11)
        {
            var (point, du, dv) = restored.EvaluateWithDerivatives(row[i], row[i + 1]);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-9);
            await Assert.That(du.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-8);
            await Assert.That(dv.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-8);
            await Assert.That(point.OffsetFrom(form.Evaluate(row[i], row[i + 1])).Length).IsLessThan(Bound);
        }

        var station = ReadSplineSupportStation(definition.First, definition.Second, definition.Leader, .37);
        foreach (var (v, contact) in new[] { (0d, station.First), (1d, station.Second) })
        {
            var (point, _, dv) = restored.EvaluateWithDerivatives(.37, v);
            await Assert.That(point.OffsetFrom(contact.Point).Length).IsLessThan(1e-12);
            await Assert.That(dv.Dot(contact.Normal)).IsEqualTo(0d).Within(1e-12);
        }
        await Assert.That(native[$"{name}-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attach = face.ProceduralBlend!;
        var wrongMap = attach.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = attach with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrongFace) }))
            .Throws<ArgumentException>();
    }

    [Test]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_preserve_high_order_contact_with_a_polynomial_spline(int order)
    {
        var definition = CreateHighOrderSplineSupportRound("polynomial", order, .3);
        await Assert.That(definition.TryCreateSplineForm(Bound, out var certified)).IsTrue();
        // The first Hermite row is the exact section. Compose its derivatives
        // with the independent quadratic graph to check each contact order.
        var section = certified!.NurbsForm.CreateIsoCurveAtU(0);
        var derivatives = new Vector3d[order];
        var foot = section.EvaluateDerivatives(0, derivatives);
        var coefficients = new Vector3d[order + 1];
        coefficients[0] = foot.OffsetFrom(default);
        var factorial = 1d;
        for (var k = 1; k <= order; k++)
        {
            factorial *= k;
            coefficients[k] = derivatives[k - 1].Divide(factorial);
        }
        var tangent = coefficients[1];
        await Assert.That(GraphProduct(tangent, tangent)).IsGreaterThan(.0005);
        for (var k = 0; k <= order; k++)
        {
            var height = 0d;
            for (var j = 0; j <= k; j++)
                height += GraphProduct(coefficients[j], coefficients[k - j]);
            await Assert.That(coefficients[k].Z - height).IsEqualTo(0d).Within(2e-8);
        }

        static double GraphProduct(Vector3d a, Vector3d b) => .1375 * a.X * b.X + .024 * a.X * b.Y + .00625 * a.Y * b.Y;
    }

    [Test]
    public async Task Should_recertify_a_cropped_reversed_g4_spline_round()
    {
        var definition = CreateHighOrderSplineSupportRound("curved-leader", 4, .3);
        await Assert.That(definition.TryCreateSplineForm(new(.2, .8), Bound, out var blend)).IsTrue();
        var clipped = blend!.NurbsForm.Extract(new Bounds2d(.2, .17, .8, .83)).SwapUV().ReverseU();
        var map = new ProceduralBlendParameterMap(new(0, 1), new(1, -1), SwapAxes: true);
        var body = BrepPrimitives.CreateRectangularSplineSheet(clipped, null).WithProceduralBlend(FaceId, definition, Bound, map);
        var restored = BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true).GetFace(FaceId).ProceduralBlend!;
        var actual = restored.EvaluateWithDerivatives(.38, .54);
        var expected = definition.EvaluateWithDerivatives(.54, .62);
        await Assert.That(actual.Point.OffsetFrom(expected.Point).Length).IsLessThan(1e-12);
        await Assert.That(actual.DerivativeU.Add(expected.DerivativeV).Length).IsLessThan(1e-12);
        await Assert.That(actual.DerivativeV.Subtract(expected.DerivativeU).Length).IsLessThan(1e-12);
        await Assert.That(actual.Point.OffsetFrom(clipped.Evaluate(.38, .54)).Length).IsLessThan(Bound);
    }

    [Test]
    [Arguments("polynomial")]
    [Arguments("rational")]
    [Arguments("two-splines")]
    [Arguments("curved-leader")]
    [Arguments("radius-law")]
    [Arguments("curved-radius-law")]
    public async Task Should_certify_and_reload_rounds_on_curved_spline_supports_like_solidcore(string mode)
    {
        var definition = CreateSplineSupportRound(mode);
        await Assert.That(definition.TryCreateSplineForm(Bound, out var certified)).IsTrue();
        var form = certified!.NurbsForm;
        await Assert.That(form.DegreeU).IsEqualTo(3);
        await Assert.That(form.DegreeV).IsEqualTo(2);
        if (definition.RadiusLaw is not null)
            await Assert.That(form.KnotsU.Contains(.46)).IsTrue();
        if (mode is "curved-leader" or "curved-radius-law")
        {
            await Assert.That(definition.TryCreateStraightSplineForm(Bound, out _)).IsFalse();
            await Assert.That(form.KnotsU.Contains(.57)).IsTrue();
        }
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(sheet);
        var json = JsonSerializer.Serialize(record);
        var imported = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(imported))).IsEqualTo(json);
        var restored = imported.GetFace(FaceId).ProceduralBlend!;
        var native = await ReadNative();
        var name = $"face-spline-support-{mode}";
        var row = native[name];
        for (var i = 0; i < row.Length; i += 11)
        {
            var (point, du, dv) = restored.EvaluateWithDerivatives(row[i], row[i + 1]);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-9);
            await Assert.That(du.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-8);
            await Assert.That(dv.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-8);
        }

        for (var i = 0; i <= 17; i++)
        {
            var u = i / 17d;
            var law = definition.RadiusLaw;
            var station = ReadSplineSupportStation(definition.First, definition.Second, definition.Leader, u, law);
            var center = station.Center;
            var radius = .25;
            var velocity = default(Vector3d);
            var checkCircle = law is null || i is > 0 and < 17;
            if (law is not null && checkCircle)
            {
                const double step = 1e-5;
                var before = ReadSplineSupportStation(definition.First, definition.Second, definition.Leader, u - step, law).Center;
                var after = ReadSplineSupportStation(definition.First, definition.Second, definition.Leader, u + step, law).Center;
                velocity = after.OffsetFrom(before).Divide(2 * step);
                var (point, derivative) = law.EvaluateWithDerivative(u);
                var fraction = derivative.X * derivative.X / velocity.Dot(velocity);
                radius = point.X * Math.Sqrt(1 - fraction);
                center = station.Center.Along(velocity, -point.X * derivative.X / velocity.Dot(velocity));
            }
            foreach (var v in new[] { 0d, .27, .61, 1d })
            {
                var (point, _, across) = restored.EvaluateWithDerivatives(u, v);
                if (checkCircle)
                {
                    var radial = point.OffsetFrom(center);
                    await Assert.That(radial.Length).IsEqualTo(radius).Within(1e-9);
                    await Assert.That(radial.Dot(velocity)).IsEqualTo(0d).Within(1e-9);
                    await Assert.That(radial.Dot(across)).IsEqualTo(0d).Within(1e-9);
                }
                await Assert.That(point.OffsetFrom(form.Evaluate(u, v)).Length).IsLessThan(Bound);
            }
        }
        await Assert.That(Math.Abs(restored.Evaluate(.9, .5).Z - restored.Evaluate(.1, .5).Z)).IsGreaterThan(.01);

        await Assert.That(native[$"{name}-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attach = face.ProceduralBlend!;
        var wrongMap = attach.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = attach with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrongFace) }))
            .Throws<ArgumentException>();
    }

    [Test]
    [Arguments("polynomial")]
    [Arguments("curved-radius-law")]
    public async Task Should_recertify_a_cropped_and_swapped_spline_support_round(string mode)
    {
        var definition = CreateSplineSupportRound(mode);
        await Assert.That(definition.TryCreateSplineForm(new(.2, .8), Bound, out var certified)).IsTrue();
        var form = certified!.NurbsForm.Extract(new Bounds2d(.2, .17, .8, .83)).SwapUV().ReverseU();
        var map = new ProceduralBlendParameterMap(new(0, 1), new(1, -1), SwapAxes: true);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound, map);
        var imported = BrepConverter.ToKernel(BrepConverter.ToRecord(sheet), validateTopology: true);
        var restored = imported.GetFace(FaceId).ProceduralBlend!;
        var actual = restored.EvaluateWithDerivatives(.38, .54);
        var expected = definition.EvaluateWithDerivatives(.54, .62);
        await Assert.That(actual.Point.OffsetFrom(expected.Point).Length).IsLessThan(1e-12);
        await Assert.That(actual.DerivativeU.Add(expected.DerivativeV).Length).IsLessThan(1e-12);
        await Assert.That(actual.DerivativeV.Subtract(expected.DerivativeU).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_refuse_a_spline_round_without_a_unique_contact_pair()
    {
        var source = CreateSplineSupportRound("polynomial");
        var definition = ExactRoundBuilder.CreateCircularRoundSurface(source.First, source.First, source.Leader,
            source.FirstSeed, source.FirstSeed);
        await Assert.That(definition.TryCreateStraightSplineForm(Bound, out _)).IsFalse();
    }

    [Test]
    public async Task Should_clip_radius_law_rounds_to_either_side_of_a_curved_leader_second_derivative_jump()
    {
        var source = CreateSplineSupportRound("radius-law");
        var guide = new BSplineCurve(2, [new(1, .4, .4), new(1, .65, .45), new(1, 1.15, .43), new(1, 1.4, .4)],
            [0, 0, 0, .5, 1, 1, 1]);
        var definition = ExactRoundBuilder.CreateCircularRoundSurface(source.First, source.Second, guide, source.FirstSeed,
            source.SecondSeed, source.RadiusLaw);
        await Assert.That(definition.TryCreateSplineForm(Bound, out _)).IsFalse();
        await Assert.That(definition.TryCreateSplineForm(new(.23, .5), Bound, out var first)).IsTrue();
        await Assert.That(definition.TryCreateSplineForm(new(.5, .77), Bound, out var second)).IsTrue();
        var left = definition.Evaluate(.5, .44, SplineKnotSide.Left);
        var right = definition.Evaluate(.5, .44, SplineKnotSide.Right);
        await Assert.That(first!.NurbsForm.Evaluate(.5, .44).OffsetFrom(left).Length).IsLessThan(Bound);
        await Assert.That(second!.NurbsForm.Evaluate(.5, .44).OffsetFrom(right).Length).IsLessThan(Bound);
        foreach (var (clipped, expected) in new[] { (first!, left), (second!, right) })
        {
            var sheet = BrepPrimitives.CreateRectangularSplineSheet(clipped.NurbsForm, null)
                .WithProceduralBlend(FaceId, definition, Bound);
            var restored = BrepConverter.ToKernel(BrepConverter.ToRecord(sheet)).GetFace(FaceId).ProceduralBlend!;
            await Assert.That(restored.Evaluate(.5, .44).OffsetFrom(expected).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_certify_and_reload_a_cylindrical_radius_law_like_solidcore(bool paired, bool rational)
    {
        var (definition, law) = CreateCylindricalRadiusLaw(paired, rational);
        await ProceduralBlendJetTests.CheckPartials(definition, .38, .61, SplineKnotSide.Right);
        await Assert.That(definition.TryCreateStraightSplineForm(Bound, out var built)).IsTrue();
        var form = built!.NurbsForm;
        await Assert.That(form.DegreeU).IsEqualTo(3);
        await Assert.That(form.DegreeV).IsEqualTo(2);
        if (rational)
            await Assert.That(form.KnotsU.Contains(.47)).IsTrue();
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(body);
        var json = JsonSerializer.Serialize(record);
        var rebuilt = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(rebuilt))).IsEqualTo(json);
        var restored = rebuilt.GetFace(FaceId).ProceduralBlend!;
        var native = await ReadNative();
        var name = $"face-{(paired ? "cylinders" : "plane-cylinder")}-radius-{(rational ? "rational" : "linear")}";
        var row = native[name];
        for (var i = 0; i < row.Length; i += 11)
        {
            var (point, du, dv) = restored.EvaluateWithDerivatives(row[i], row[i + 1]);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-9);
            await Assert.That(du.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-8);
            await Assert.That(dv.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-8);
        }

        var q = 1.6 * Math.Sqrt(.5);
        for (var i = 0; i <= 31; i++)
        {
            var u = i / 31d;
            var (radiusPoint, radiusRate) = law.EvaluateWithDerivative(u);
            var r = radiusPoint.X;
            var dr = radiusRate.X;
            var offset = 2 - r;
            var y = paired ? Math.Sqrt(offset * offset - q * q) : q - .4 + r;
            var x = paired ? q : Math.Sqrt(offset * offset - y * y);
            var ball = new Point3d(x, y, .2 + .6 * u);
            var velocity = paired ? new Vector3d(0, -offset * dr / y, .6) : new(-(offset + y) * dr / x, dr, .6);
            var shift = -r * dr / velocity.Dot(velocity);
            var touch = ball.Along(velocity, shift);
            var envelopeRadius = r * Math.Sqrt(1 - dr * dr / velocity.Dot(velocity));
            foreach (var v in new[] { 0d, .29, .57, 1d })
            {
                var (point, _, dv) = restored.EvaluateWithDerivatives(u, v);
                var radial = point.OffsetFrom(touch);
                await Assert.That(radial.Length).IsEqualTo(envelopeRadius).Within(1e-11);
                await Assert.That(radial.Dot(velocity)).IsEqualTo(0d).Within(1e-11);
                await Assert.That(radial.Dot(dv)).IsEqualTo(0d).Within(1e-11);
                await Assert.That(point.OffsetFrom(form.Evaluate(u, v)).Length).IsLessThan(Bound);
            }
        }

        await Assert.That(native[$"{name}-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attach = face.ProceduralBlend!;
        var wrongMap = attach.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = attach with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrongFace) }))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_certify_the_sides_of_a_cylindrical_radius_kink_separately()
    {
        var (circular, _) = CreateCylindricalRound(paired: false, positive: false);
        var law = new BSplineCurve(1, [new(.39, 0, 0), new(.43, 0, 0), new(.41, 0, 0)], [0, 0, .5, 1, 1]);
        var definition = ExactRoundBuilder.CreateCircularRoundSurface(circular.First, circular.Second, circular.Leader,
            circular.FirstSeed, circular.SecondSeed, law);
        await Assert.That(definition.TryCreateStraightSplineForm(Bound, out _)).IsFalse();
        await Assert.That(definition.TryCreateStraightSplineForm(new(0, .5), Bound, out var first)).IsTrue();
        await Assert.That(definition.TryCreateStraightSplineForm(new(.5, 1), Bound, out var second)).IsTrue();
        var left = definition.Evaluate(.5, .43, SplineKnotSide.Left);
        var right = definition.Evaluate(.5, .43, SplineKnotSide.Right);
        await Assert.That(left.OffsetFrom(right).Length).IsGreaterThan(1e-3);
        await Assert.That(first!.NurbsForm.Evaluate(.5, .43).OffsetFrom(left).Length).IsLessThan(Bound);
        await Assert.That(second!.NurbsForm.Evaluate(.5, .43).OffsetFrom(right).Length).IsLessThan(Bound);
    }

    [Test]
    public async Task Should_refuse_a_cylindrical_radius_law_past_the_offset_tangency()
    {
        var (circular, _) = CreateCylindricalRound(paired: false, positive: true);
        var law = new BSplineCurve(1, [new(.4, 0, 0), new(.67, 0, 0)], [0, 0, 1, 1]);
        var definition = ExactRoundBuilder.CreateCircularRoundSurface(circular.First, circular.Second, circular.Leader,
            circular.FirstSeed, circular.SecondSeed, law);
        await Assert.That(definition.TryCreateStraightSplineForm(new(0, .12), Bound, out _)).IsTrue();
        await Assert.That(definition.TryCreateStraightSplineForm(new(.94, 1), Bound, out _)).IsFalse();
        await Assert.That(() => definition.Evaluate(.97, .43)).Throws<ArithmeticException>();
    }

    [Test]
    public async Task Should_certify_a_mapped_oblique_cylindrical_radius_form()
    {
        var (source, law) = CreateCylindricalRadiusLaw(paired: true, rational: true);
        var check = new LineSegment3d(new(.07, .03, .2), new(.15, -.02, .8));
        var definition = ExactRoundBuilder.CreateCircularRoundSurface(source.First, source.Second, check,
            source.FirstSeed, source.SecondSeed, law);
        await Assert.That(definition.TryCreateStraightSplineForm(new(.12, .86), Bound, out var built)).IsTrue();
        var map = new ProceduralBlendParameterMap(new(0, 1), new(1, -1), SwapAxes: true);
        var form = built!.NurbsForm.Extract(new Bounds2d(.12, .17, .86, .83)).SwapUV().ReverseU();
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound, map);
        var imported = BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true).GetFace(FaceId).ProceduralBlend!;
        var a = source.FirstSeed.Evaluate(0);
        var b = source.FirstSeed.Evaluate(1);
        var moving = new BSplineCurve2d(1, [new(a.X - .02, a.Y), new(b.X + .03, b.Y)], [0, 0, 1, 1]);
        var numerical = ExactRoundBuilder.CreateCircularRoundSurface(source.First, source.Second, check,
            moving, source.SecondSeed, law);
        foreach (var u in new[] { .18, .42, .79 })
        foreach (var v in new[] { .16, .46, .8 })
        {
            var exact = numerical.EvaluateWithDerivatives(v, 1 - u);
            var actual = imported.EvaluateWithDerivatives(u, v);
            await Assert.That(actual.Point.OffsetFrom(exact.Point).Length).IsLessThan(1e-10);
            await Assert.That(actual.DerivativeU.Add(exact.DerivativeV).Length).IsLessThan(1e-9);
            await Assert.That(actual.DerivativeV.Subtract(exact.DerivativeU).Length).IsLessThan(1e-9);
        }
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_certify_unequal_chamfer_offsets_on_parallel_cylindrical_supports(bool paired, bool positive)
    {
        var (circular, center) = CreateCylindricalRound(paired, positive);
        ISurface3d second = circular.Second.Surface switch
        {
            CylinderSurface3d cylinder => new CylinderSurface3d(cylinder.Frame, 1.9),
            PlanarSurface3d plane => new PlanarSurface3d(new(0, center.Y - .3, 0), plane.AxisU, plane.AxisV),
            _ => throw new InvalidOperationException("Unexpected test support."),
        };
        var definition = ExactRoundBuilder.CreateChamferSurface(circular.First.Surface, second, circular.Leader,
            circular.FirstSeed, circular.SecondSeed, ExactChamfer.FromNormalOffsets(.4, .3, Math.PI / 2),
            reverseFirstNormal: true, reverseSecondNormal: paired);
        await Assert.That(definition.TryCreateStraightSplineForm(Bound, out var built)).IsTrue();
        var form = built!.NurbsForm;
        await Assert.That(form.DegreeU).IsEqualTo(1);
        await Assert.That(form.DegreeV).IsEqualTo(1);
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(body);
        var json = JsonSerializer.Serialize(record);
        var rebuilt = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(rebuilt))).IsEqualTo(json);
        var restored = rebuilt.GetFace(FaceId).ProceduralBlend!;
        var native = await ReadNative();
        var name = $"face-{(paired ? "cylinders" : "plane-cylinder")}-chamfer-{(positive ? "positive" : "negative")}";
        var row = native[name];
        for (var i = 0; i < row.Length; i += 11)
        {
            var (point, du, dv) = restored.EvaluateWithDerivatives(row[i], row[i + 1]);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-11);
            await Assert.That(du.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-10);
            await Assert.That(dv.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-10);
        }

        var a = circular.FirstSeed.Evaluate(.35);
        var b = circular.SecondSeed.Evaluate(.35);
        var start = circular.First.Surface.Evaluate(a.X, a.Y);
        var end = second.Evaluate(b.X, b.Y);
        var chord = end.OffsetFrom(start);
        var (midpoint, along, across) = restored.EvaluateWithDerivatives(.35, .5);
        await Assert.That(midpoint.OffsetFrom(start.Along(chord, .5)).Length).IsLessThan(1e-12);
        await Assert.That(along.Subtract(new(0, 0, .6)).Length).IsLessThan(1e-12);
        await Assert.That(across.Subtract(chord).Length).IsLessThan(1e-12);

        await Assert.That(native[$"{name}-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attach = face.ProceduralBlend!;
        var wrongMap = attach.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = attach with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrongFace) }))
            .Throws<ArgumentException>();
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_certify_both_parallel_cylindrical_branches_like_solidcore(bool paired, bool positive)
    {
        var (definition, center) = CreateCylindricalRound(paired, positive);
        await Assert.That(definition.TryCreateStraightSplineForm(Bound, out var built)).IsTrue();
        var form = built!.NurbsForm;
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(body);
        var json = JsonSerializer.Serialize(record);
        await Assert.That(record.Faces[0].ProceduralBlend!.Definition.First.Surface is CylinderSurfaceRecord).IsTrue();
        var rebuilt = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(rebuilt))).IsEqualTo(json);
        var restored = rebuilt.GetFace(FaceId).ProceduralBlend!;
        var native = await ReadNative();
        var name = $"face-{(paired ? "cylinders" : "plane-cylinder")}-{(positive ? "positive" : "negative")}";
        var row = native[name];
        for (var i = 0; i < row.Length; i += 11)
        {
            var u = row[i];
            var v = row[i + 1];
            var (point, du, dv) = restored.EvaluateWithDerivatives(u, v);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-11);
            await Assert.That(du.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-10);
            await Assert.That(dv.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-10);
            var radial = point.OffsetFrom(center.Along(new(0, 0, .6), u));
            await Assert.That(radial.Length).IsEqualTo(.4).Within(1e-12);
            await Assert.That(radial.Dot(dv)).IsEqualTo(0d).Within(1e-12);
        }
        var atRail = restored.Evaluate(.35, 0);
        var nextRail = restored.Evaluate(.35, 1);
        await Assert.That(Math.Sqrt(atRail.X * atRail.X + atRail.Y * atRail.Y)).IsEqualTo(2d).Within(1e-12);
        if (paired)
        {
            var x = nextRail.X - 2 * center.X;
            await Assert.That(Math.Sqrt(x * x + nextRail.Y * nextRail.Y)).IsEqualTo(2d).Within(1e-12);
        }
        else
            await Assert.That(nextRail.Y).IsEqualTo(center.Y - .4).Within(1e-12);

        var transform = new Transform3d(new(4, -5, 1), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 2));
        var moved = BrepConverter.ToKernel(BrepConverter.ToRecord(body.Transform(transform))).GetFace(FaceId).ProceduralBlend!;
        await Assert.That(moved.Evaluate(.35, .42).OffsetFrom(transform.Transform(restored.Evaluate(.35, .42))).Length)
            .IsLessThan(1e-12);

        await Assert.That(native[$"{name}-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attach = face.ProceduralBlend!;
        var wrongMap = attach.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = attach with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrongFace) }))
            .Throws<ArgumentException>();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_solve_analytic_cylinder_contacts_when_angular_seeds_move(bool oblique)
    {
        var (reference, center) = CreateCylindricalRound(paired: true, positive: true);
        var leader = oblique
            ? new LineSegment3d(new(center.X + .03, center.Y, .2), new(center.X + .11, center.Y, .8))
            : reference.Leader;
        var source = ExactRoundBuilder.CreateCircularRoundSurface(reference.First, reference.Second, leader,
            reference.FirstSeed, reference.SecondSeed);
        await Assert.That(source.TryCreateStraightSplineForm(Bound, out _)).IsTrue();
        var a = source.FirstSeed.Evaluate(0);
        var b = source.FirstSeed.Evaluate(1);
        var moving = new BSplineCurve2d(1, [new(a.X - .012, a.Y), new(b.X + .02, b.Y)], [0, 0, 1, 1]);
        var nonlinear = ExactRoundBuilder.CreateCircularRoundSurface(source.First, source.Second, source.Leader,
            moving, source.SecondSeed);
        await Assert.That(nonlinear.TryCreateStraightSplineForm(Bound, out _)).IsFalse();
        var expected = source.EvaluateWithDerivatives(.41, .3);
        var actual = nonlinear.EvaluateWithDerivatives(.41, .3);
        await Assert.That(actual.Point.OffsetFrom(expected.Point).Length).IsLessThan(1e-12);
        await Assert.That(actual.DerivativeU.Subtract(expected.DerivativeU).Length).IsLessThan(1e-12);
        await Assert.That(actual.DerivativeV.Subtract(expected.DerivativeV).Length).IsLessThan(1e-12);
        var travel = oblique ? .6 + .08 * .08 / .6 : .6;
        await Assert.That(actual.DerivativeU.Subtract(new(0, 0, travel)).Length).IsLessThan(1e-12);
    }

    [Test]
    [Arguments(2, false, false)]
    [Arguments(3, false, false)]
    [Arguments(4, false, false)]
    [Arguments(2, false, true)]
    [Arguments(3, false, true)]
    [Arguments(4, false, true)]
    [Arguments(2, true, false)]
    [Arguments(3, true, false)]
    [Arguments(4, true, false)]
    [Arguments(2, true, true)]
    [Arguments(3, true, true)]
    [Arguments(4, true, true)]
    public async Task Should_rebuild_certified_high_order_cylindrical_faces_like_solidcore(int order, bool paired, bool equalArea)
    {
        var (circular, _) = CreateCylindricalRound(paired, positive: !equalArea);
        var definition = ExactRoundBuilder.CreateHighOrderRoundSurface(circular.First, circular.Second, circular.Leader,
            circular.FirstSeed, circular.SecondSeed, order, equalArea ? null : .3);
        await Assert.That(definition.TryCreateStraightSplineForm(Bound, out var built)).IsTrue();
        var form = built!.NurbsForm;
        await Assert.That(form.DegreeU).IsEqualTo(1);
        await Assert.That(form.DegreeV).IsEqualTo(3 * order + 1);
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(body);
        var json = JsonSerializer.Serialize(record);
        var rebuilt = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(rebuilt))).IsEqualTo(json);
        var restored = rebuilt.GetFace(FaceId).ProceduralBlend!;
        var native = await ReadNative();
        var name = $"face-{(paired ? "cylinders" : "plane-cylinder")}-{order}-{(equalArea ? "equal-area" : "fixed")}";
        var row = native[name];
        for (var i = 0; i < row.Length; i += 11)
        {
            var (point, du, dv) = restored.EvaluateWithDerivatives(row[i], row[i + 1]);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-10);
            await Assert.That(du.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-10);
            await Assert.That(dv.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-9);
            await Assert.That(point.OffsetFrom(form.Evaluate(row[i], row[i + 1])).Length).IsLessThan(1e-11);
        }

        foreach (var v in new[] { 0d, 1d })
        {
            var support = v == 0 ? circular.First : circular.Second;
            var seed = (v == 0 ? circular.FirstSeed : circular.SecondSeed).Evaluate(.35);
            var (point, _, dv) = restored.EvaluateWithDerivatives(.35, v);
            var contact = support.Surface.EvaluateWithDerivatives(seed.X, seed.Y);
            await Assert.That(point.OffsetFrom(contact.Point).Length).IsLessThan(1e-12);
            await Assert.That(dv.Dot(contact.DerivativeU.Cross(contact.DerivativeV))).IsEqualTo(0d).Within(1e-11);
        }

        var transform = new Transform3d(new(4, -5, 1), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 2));
        var reflected = BrepConverter.ToKernel(BrepConverter.ToRecord(body.Transform(transform))).GetFace(FaceId).ProceduralBlend!;
        await Assert.That(reflected.Evaluate(.35, .42).OffsetFrom(transform.Transform(restored.Evaluate(.35, .42))).Length)
            .IsLessThan(1e-12);

        await Assert.That(native[$"{name}-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attach = face.ProceduralBlend!;
        var wrongMap = attach.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = attach with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrongFace) }))
            .Throws<ArgumentException>();
    }

    [Test]
    [Arguments(2, false, false)]
    [Arguments(3, true, false)]
    [Arguments(4, false, false)]
    [Arguments(4, true, false)]
    [Arguments(3, true, true)]
    [Arguments(4, true, true)]
    public async Task Should_match_the_oblique_high_order_station_solver(int order, bool paired, bool outwardSecond)
    {
        var (circular, center) = CreateCylindricalRound(paired, positive: true);
        var leader = new LineSegment3d(new(center.X + .03, center.Y + .01, .2), new(center.X + .11, center.Y - .03, .8));
        // In the mixed case the plane comes first to exercise both support orders.
        var first = paired ? circular.First : circular.Second;
        var second = paired ? circular.Second : circular.First;
        var firstSeed = paired ? circular.FirstSeed : circular.SecondSeed;
        var secondSeed = paired ? circular.SecondSeed : circular.FirstSeed;
        if (outwardSecond)
        {
            var cylinder = (CylinderSurface3d)second.Surface;
            second = new(new CylinderSurface3d(cylinder.Frame, cylinder.Radius + 2 * second.SignedOffset), -second.SignedOffset);
        }
        var weight = outwardSecond ? -.3 : (double?)null;
        var certified = ExactRoundBuilder.CreateHighOrderRoundSurface(first, second, leader, firstSeed, secondSeed, order, weight);
        await Assert.That(certified.TryCreateStraightSplineForm(Bound, out _)).IsTrue();
        var a = circular.FirstSeed.Evaluate(0);
        var b = circular.FirstSeed.Evaluate(1);
        var moving = new BSplineCurve2d(1, [new(a.X - .012, a.Y), new(b.X + .02, b.Y)], [0, 0, 1, 1]);
        var numerical = ExactRoundBuilder.CreateHighOrderRoundSurface(first, second, leader, paired ? moving : firstSeed,
            paired ? secondSeed : moving, order, weight);
        await Assert.That(numerical.TryCreateStraightSplineForm(Bound, out _)).IsFalse();
        foreach (var v in new[] { .17, .42, .77 })
        {
            var expected = numerical.EvaluateWithDerivatives(.41, v);
            var actual = certified.EvaluateWithDerivatives(.41, v);
            await Assert.That(actual.Point.OffsetFrom(expected.Point).Length).IsLessThan(1e-10);
            await Assert.That(actual.DerivativeU.Subtract(expected.DerivativeU).Length).IsLessThan(1e-10);
            await Assert.That(actual.DerivativeV.Subtract(expected.DerivativeV).Length).IsLessThan(1e-9);
        }
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_certify_nonlinear_radius_and_rebuild_its_face(bool rational, bool multipleSpans)
    {
        const double knot = .43;
        var law = multipleSpans
            ? new BSplineCurve(2, [new(.32, 0, 0), new(.38, 0, 0), new(.48, 0, 0), new(.53, 0, 0)],
                [0, 0, 0, knot, 1, 1, 1], rational ? [1, .84, 1.07, .95] : [])
            : new BSplineCurve(2, [new(.32, 0, 0), new(.38, 0, 0), new(.53, 0, 0)], [0, 0, 0, 1, 1, 1],
                rational ? [1, .84, 1.07] : []);
        var definition = CreateVariableDefinition(law);
        await Assert.That(definition.TryCreatePlanarSplineForm(Bound, out var built)).IsTrue();
        var form = built!.NurbsForm;
        await Assert.That(form.DegreeU).IsEqualTo(14);
        await Assert.That(form.DegreeV).IsEqualTo(2);
        if (multipleSpans)
        {
            const double v = .42;
            await Assert.That(form.KnotsU.Contains(knot)).IsTrue();
            var left = definition.EvaluateWithDerivatives(knot, v, SplineKnotSide.Left);
            var right = definition.EvaluateWithDerivatives(knot, v, SplineKnotSide.Right);
            await Assert.That(left.Point.OffsetFrom(right.Point).Length).IsLessThan(1e-12);
            await Assert.That(left.DerivativeU.Subtract(right.DerivativeU).Length).IsGreaterThan(1e-4);
            await Assert.That(form.Evaluate(knot, v).OffsetFrom(left.Point).Length).IsLessThan(Bound);
        }
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(body);
        var json = JsonSerializer.Serialize(record);
        var imported = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(imported))).IsEqualTo(json);
        var restored = imported.GetFace(FaceId).ProceduralBlend!;
        for (var s = 0; s <= 20; s++)
        for (var t = 0; t <= 8; t++)
        {
            var u = s / 20d;
            var v = t / 8d;
            var (r, dr) = law.EvaluateWithDerivative(u);
            var radius = r.X;
            var velocity = new Vector3d(dr.X, .6, dr.X);
            var point = restored.Evaluate(u, v);
            var radial = point.OffsetFrom(new(radius, .2 + .6 * u, radius));
            await Assert.That(point.OffsetFrom(form.Evaluate(u, v)).Length).IsLessThan(Bound);
            await Assert.That(radial.Length).IsEqualTo(radius).Within(1e-12);
            await Assert.That(radial.Dot(velocity)).IsEqualTo(-dr.X * radius).Within(1e-12);
        }

        if (rational)
        {
            var parameters = new Bounds2d(2, 3, 4, 6.4);
            var cropped = form.Extract(new Bounds2d(.125, .25, .875, .75)).SwapUV().ReverseU().ReverseV()
                .Reparameterize(parameters);
            var alongScale = .75 / parameters.V.Length;
            var map = new ProceduralBlendParameterMap(new(.875 + 3 * alongScale, 1.25), new(-alongScale, -.25), SwapAxes: true);
            var clipped = BrepPrimitives.CreateRectangularSplineSheet(cropped, null).WithProceduralBlend(FaceId, definition, Bound, map);
            var rebuilt = BrepConverter.ToKernel(BrepConverter.ToRecord(clipped)).GetFace(FaceId).ProceduralBlend!;
            var at = (map.Offset.X - knot) / alongScale;
            foreach (var v in new[] { 3.1, at - 1e-9, at + 1e-9, 6.2 })
            {
                var mapped = rebuilt.Evaluate(2.6, v);
                var variables = map.ToDefinition(2.6, v);
                await Assert.That(mapped.OffsetFrom(definition.Evaluate(variables.X, variables.Y)).Length).IsLessThan(1e-12);
                await Assert.That(mapped.OffsetFrom(cropped.Evaluate(2.6, v)).Length).IsLessThan(Bound);
            }
            return;
        }

        var native = await ReadNative();
        var name = multipleSpans ? "face-multispan-radius" : "face-quadratic-radius";
        var row = native[name];
        for (var i = 0; i < row.Length; i += 11)
        {
            var (point, du, dv) = restored.EvaluateWithDerivatives(row[i], row[i + 1]);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-11);
            await Assert.That(du.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-10);
            await Assert.That(dv.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-10);
        }
        await Assert.That(native[$"{name}-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attached = face.ProceduralBlend!;
        var wrong = face with { ProceduralBlend = attached with { Map = attached.Map with { Offset = new(0, .1), Scale = new(1, .8) } } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrong) }))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_build_and_reload_a_certified_affine_radius_face_like_solidcore()
    {
        var law = new BSplineCurve(1, [new(.32, 0, 0), new(.53, 0, 0)], [0, 0, 1, 1]);
        var definition = CreateVariableDefinition(law);
        await Assert.That(definition.TryCreatePlanarSplineForm(Bound, out var built)).IsTrue();
        var form = built!.NurbsForm;
        await Assert.That(form.DegreeU).IsEqualTo(1);
        await Assert.That(form.DegreeV).IsEqualTo(2);
        await Assert.That(form.Weights[1]).IsEqualTo(form.Weights[4]).Within(1e-14);

        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(body);
        var json = JsonSerializer.Serialize(record);
        var restoredBody = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(restoredBody))).IsEqualTo(json);
        var restored = restoredBody.GetFace(FaceId).ProceduralBlend!;
        var native = await ReadNative();
        var values = native["face-affine-radius"];
        var velocity = new Vector3d(.21, .6, .21);
        for (var i = 0; i < values.Length; i += 11)
        {
            var u = values[i];
            var v = values[i + 1];
            var (point, du, dv) = restored.EvaluateWithDerivatives(u, v);
            await Assert.That(point.OffsetFrom(new(values[i + 2], values[i + 3], values[i + 4])).Length).IsLessThan(1e-11);
            await Assert.That(du.Subtract(new(values[i + 5], values[i + 6], values[i + 7])).Length).IsLessThan(1e-10);
            await Assert.That(dv.Subtract(new(values[i + 8], values[i + 9], values[i + 10])).Length).IsLessThan(1e-10);
            await Assert.That(point.OffsetFrom(form.Evaluate(u, v)).Length).IsLessThan(1e-12);
            var radius = .32 + .21 * u;
            var radial = point.OffsetFrom(new(radius, .2 + .6 * u, radius));
            await Assert.That(radial.Length).IsEqualTo(radius).Within(1e-12);
            await Assert.That(radial.Dot(velocity)).IsEqualTo(-.21 * radius).Within(1e-12);
            await Assert.That(radial.Dot(du)).IsEqualTo(0d).Within(1e-12);
        }

        await Assert.That(native["face-affine-radius-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attached = face.ProceduralBlend!;
        var wrongMap = attached.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = attached with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrongFace) }))
            .Throws<ArgumentException>();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_either_side_of_a_radius_kink_and_keep_the_mapped_face_limit(bool oblique)
    {
        var law = new BSplineCurve(1, [new(.32, 0, 0), new(.53, 0, 0), new(.41, 0, 0)], [0, 0, .5, 1, 1]);
        var guide = oblique ? new LineSegment3d(new(.1, .2, .2), new(.2, .8, -.05)) : (LineSegment3d?)null;
        var definition = CreateVariableDefinition(law, reverseFirstNormal: true, guide);
        await Assert.That(definition.TryCreatePlanarSplineForm(Bound, out _)).IsFalse();
        await Assert.That(definition.TryCreatePlanarSplineForm(new(0, .5), Bound, out var before)).IsTrue();
        await Assert.That(definition.TryCreatePlanarSplineForm(new(.5, 1), Bound, out var after)).IsTrue();
        const double t = .42;
        var left = definition.EvaluateWithDerivatives(.5, t, SplineKnotSide.Left);
        var right = definition.EvaluateWithDerivatives(.5, t, SplineKnotSide.Right);
        await Assert.That(left.Point.OffsetFrom(right.Point).Length).IsGreaterThan(1e-3);
        await Assert.That(before!.Evaluate(.5, t).OffsetFrom(left.Point).Length).IsLessThan(1e-12);
        await Assert.That(after!.Evaluate(.5, t).OffsetFrom(right.Point).Length).IsLessThan(1e-12);

        var form = before.NurbsForm.SwapUV().ReverseV();
        var map = new ProceduralBlendParameterMap(new(.5, 0), new(-1, 1), SwapAxes: true);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound, map);
        var restored = BrepConverter.ToKernel(BrepConverter.ToRecord(sheet), validateTopology: true).GetFace(FaceId).ProceduralBlend!;
        var jet = restored.EvaluateWithDerivatives(t, 0);
        await Assert.That(jet.Point.OffsetFrom(left.Point).Length).IsLessThan(1e-12);
        await Assert.That(jet.DerivativeU.Subtract(left.DerivativeV).Length).IsLessThan(1e-12);
        await Assert.That(jet.DerivativeV.Add(left.DerivativeU).Length).IsLessThan(1e-12);

        var similarity = new Transform3d(new(4, -5, 1), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 2));
        var transformed = BrepConverter.ToKernel(BrepConverter.ToRecord(sheet.Transform(similarity))).GetFace(FaceId).ProceduralBlend!;
        await Assert.That(transformed.Evaluate(t, 0).OffsetFrom(similarity.Transform(jet.Point)).Length).IsLessThan(1e-12);
    }

    [Test]
    [Arguments(2, false)]
    [Arguments(2, true)]
    [Arguments(3, false)]
    [Arguments(3, true)]
    [Arguments(4, false)]
    [Arguments(4, true)]
    public async Task Should_build_certify_and_reload_a_high_order_round_like_solidcore(int order, bool equalArea)
    {
        var guide = new LineSegment3d(new(Radius, .2, Radius), new(Radius, .8, Radius));
        var definition = CreateHighOrderDefinition(guide, 0, 1, order, equalArea ? null : .3);
        await Assert.That(definition.TryCreatePlanarSplineForm(Bound, out var blend)).IsTrue();
        var form = blend!.NurbsForm;
        await Assert.That(form.DegreeU).IsEqualTo(1);
        await Assert.That(form.DegreeV).IsEqualTo(3 * order + 1);
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(body);
        var json = JsonSerializer.Serialize(record);
        var rebuilt = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(rebuilt))).IsEqualTo(json);
        var restored = rebuilt.GetFace(FaceId).ProceduralBlend!;
        var native = await ReadNative();
        var name = $"face-high-order-{order}-{(equalArea ? "equal-area" : "fixed")}";
        var row = native[name];
        for (var i = 0; i < row.Length; i += 11)
        {
            var (point, du, dv) = restored.EvaluateWithDerivatives(row[i], row[i + 1]);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-10);
            await Assert.That(du.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-10);
            await Assert.That(dv.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-9);
            await Assert.That(point.OffsetFrom(form.Evaluate(row[i], row[i + 1])).Length).IsLessThan(1e-11);
        }

        await Assert.That(native[$"{name}-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attach = face.ProceduralBlend!;
        var wrongMap = attach.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = attach with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrongFace) }))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_certify_an_oblique_high_order_round_after_degree_elevation_and_chart_reversal()
    {
        const int order = 4;
        const double weight = -.35;
        var guide = new BSplineCurve(1, [new(Radius + .1, .2, Radius + .2), new(Radius + .4, .8, Radius + .3)], [2, 2, 6, 6]);
        var definition = CreateHighOrderDefinition(guide, 3, 5, order, weight);
        await Assert.That(definition.TryCreatePlanarSplineForm(Bound, out var blend)).IsTrue();
        var form = blend!.NurbsForm.Extract(new Bounds2d(3.25, .25, 4.75, .75)).ElevateDegreeV(45).SwapUV().ReverseU();
        var map = new ProceduralBlendParameterMap(new(0, 1), new(1, -1), SwapAxes: true);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound, map);
        var restored = sheet.GetFace(FaceId).ProceduralBlend!;
        // Independently intersect both offset planes with the moving station plane.
        // Changing the radius at a fixed station shifts the center in Y as well.
        var deltaY = -Radius * (.3 + .1) / .6;
        foreach (var u in new[] { .25, .47, .75 })
        foreach (var v in new[] { 3.25, 3.56, 4.75 })
        {
            var t = 1 - u;
            var y = .2 + (.3 * .1 + .1 * .2 + .46 * (v - 2) / 4) / .6;
            var a = new Point3d(Radius, y, 0).Along(new(Radius, deltaY, 0), -t / (1 - weight * (1 - t)));
            var b = new Point3d(0, y, Radius).Along(new(0, deltaY, Radius), -(1 - t) / (1 - weight * t));
            var wa = Math.Pow(1 - t, order + 1);
            var wb = Math.Pow(t, order + 1);
            var expected = a.Along(b.OffsetFrom(a), wb / (wa + wb));
            var (point, _, dv) = restored.EvaluateWithDerivatives(u, v);
            await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(1e-12);
            await Assert.That(point.OffsetFrom(form.Evaluate(u, v)).Length).IsLessThan(1e-11);
            await Assert.That(dv.Subtract(new(0, .46 / (.6 * 4), 0)).Length).IsLessThan(1e-12);
        }

        var transform = new Transform3d(new(4, -5, 1), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 2));
        var moved = sheet.Transform(transform).GetFace(FaceId).ProceduralBlend!;
        await Assert.That(moved.Evaluate(.47, 3.56).OffsetFrom(transform.Transform(restored.Evaluate(.47, 3.56))).Length)
            .IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_build_certify_and_reload_a_circular_round_like_solidcore()
    {
        var definition = CreateCircularDefinition(new LineSegment3d(new(Radius, .2, Radius), new(Radius, .8, Radius)), 0, 1);
        await Assert.That(definition.TryCreatePlanarSplineForm(Bound, out var blend)).IsTrue();
        var form = blend!.NurbsForm;
        await Assert.That(form.DegreeU).IsEqualTo(1);
        await Assert.That(form.DegreeV).IsEqualTo(2);
        await Assert.That(form.Weights[1]).IsEqualTo(Math.Sqrt(.5)).Within(1e-14);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(FaceId, definition, Bound);
        var record = BrepConverter.ToRecord(sheet);
        var json = JsonSerializer.Serialize(record);
        var rebuilt = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(rebuilt))).IsEqualTo(json);
        await Assert.That(rebuilt.GetFaceArea(FaceId, relativeTolerance: 1e-10))
            .IsEqualTo(.6 * Radius * Math.PI / 2).Within(1e-10);
        var native = await ReadNative();
        var row = native["face-circular-round"];
        var restored = rebuilt.GetFace(FaceId).ProceduralBlend!;
        for (var i = 0; i < row.Length; i += 11)
        {
            var (point, along, across) = restored.EvaluateWithDerivatives(row[i], row[i + 1]);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-12);
            await Assert.That(along.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-12);
            await Assert.That(across.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-12);
            await Assert.That(point.OffsetFrom(form.Evaluate(row[i], row[i + 1])).Length).IsLessThan(1e-12);
        }

        await Assert.That(native["face-circular-round-refusal"].Single()).IsEqualTo(1d);
        var face = record.Faces[0];
        var attach = face.ProceduralBlend!;
        var wrongMap = attach.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = attach with { Map = wrongMap } };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(0, wrongFace) }))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_certify_a_clipped_transposed_circular_round_with_an_oblique_leader()
    {
        var guide = new BSplineCurve(1, [new(Radius + .1, .2, Radius + .2), new(Radius + .4, .8, Radius + .3)], [2, 2, 6, 6]);
        var definition = CreateCircularDefinition(guide, 3, 5);
        await Assert.That(definition.TryCreatePlanarSplineForm(Bound, out var blend)).IsTrue();
        await Assert.That(blend!.Domain).IsEqualTo(new Bounds2d(3, 0, 5, 1));
        var clipped = blend.NurbsForm.InsertKnotsV([.4, .6])
            .Extract(new Bounds2d(3.125, .25, 4.875, .75)).SwapUV().ReverseU();
        var map = new ProceduralBlendParameterMap(new(0, 1), new(1, -1), SwapAxes: true);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(clipped, null).WithProceduralBlend(FaceId, definition, Bound, map);
        foreach (var u in new[] { .25, .47, .75 })
        foreach (var v in new[] { 3.125, 3.56, 4.875 })
        {
            var (point, du, dv) = sheet.GetFace(FaceId).ProceduralBlend!.EvaluateWithDerivatives(u, v);
            var center = new Point3d(Radius, .2 + (.3 * .1 + .1 * .2 + .46 * (v - 2) / 4) / .6, Radius);
            var radial = point.OffsetFrom(center);
            await Assert.That(point.OffsetFrom(clipped.Evaluate(u, v)).Length).IsLessThan(1e-12);
            await Assert.That(radial.Length).IsEqualTo(Radius).Within(1e-12);
            await Assert.That(radial.Y).IsEqualTo(0d).Within(1e-12);
            await Assert.That(radial.Dot(du)).IsEqualTo(0d).Within(1e-12);
            await Assert.That(dv.Subtract(new(0, .46 / (.6 * 4), 0)).Length).IsLessThan(1e-12);
        }

        var transform = new Transform3d(new(4, -5, 1), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 2));
        var moved = sheet.Transform(transform).GetFace(FaceId).ProceduralBlend!;
        var p = sheet.GetFace(FaceId).ProceduralBlend!.Evaluate(.47, 3.56);
        await Assert.That(moved.Evaluate(.47, 3.56).OffsetFrom(transform.Transform(p)).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_adopt_and_reload_a_certified_chamfer_on_the_original_face_form()
    {
        var form = CreateSplineForm();
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(form, null);
        var definition = CreateDefinition();
        await Assert.That(definition.TryCreateStraightSplineForm(Bound, out var generated)).IsTrue();
        await Assert.That(generated!.NurbsForm.Evaluate(.6, .4).OffsetFrom(form.Evaluate(.6, .4)).Length).IsLessThan(1e-12);
        var adopted = sheet.WithProceduralBlend(FaceId, definition, Bound)
            .WithFaceMassAttribute(FaceId, new(2, .25)).Copy();
        var face = adopted.GetFace(FaceId);
        await Assert.That(ReferenceEquals(face.NurbsForm, form)).IsTrue();
        await Assert.That(sheet.GetFace(FaceId).ProceduralBlend).IsNull();
        var record = BrepConverter.ToRecord(adopted);
        await Assert.That(record.Faces[0].ProceduralBlend!.Definition.SectionOrder).IsEqualTo(0);
        await Assert.That(record.Faces[0].Surface is not null).IsTrue();
        var json = JsonSerializer.Serialize(record);
        var rebuilt = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(rebuilt))).IsEqualTo(json);
        await Assert.That(rebuilt.GetFace(FaceId).MassAttribute).IsEqualTo(new BrepFaceMassAttribute(2, .25));
        await Assert.That(rebuilt.GetFace(FaceId).Loops.Length).IsEqualTo(1);
        await Assert.That(rebuilt.Edges.Length).IsEqualTo(4);
        await Assert.That(rebuilt.GetFaceArea(FaceId)).IsEqualTo(.6 * Math.Sqrt(.61 * .61 + .47 * .47)).Within(1e-12);

        var native = await ReadNative();
        var row = native["face-chamfer"];
        var blend = rebuilt.GetFace(FaceId).ProceduralBlend!;
        for (var i = 0; i < row.Length; i += 11)
        {
            var u = row[i];
            var v = row[i + 1];
            var (point, along, across) = blend.EvaluateWithDerivatives(u, v);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-12);
            await Assert.That(along.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-12);
            await Assert.That(across.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-12);
            await Assert.That(blend.NurbsForm.Evaluate(u, v).OffsetFrom(point).Length).IsLessThan(1e-12);
        }

        var normal = new Vector3d(.47, 0, .61);
        var query = Position(.5, .5).Along(normal, 2 / normal.Length);
        var lower = rebuilt.GetFaceDistanceLowerBound(FaceId, query, 1.95);
        await Assert.That(lower).IsGreaterThanOrEqualTo(1.95).And.IsLessThanOrEqualTo(2 - Bound + 1e-12);
    }

    [Test]
    public async Task Should_reject_a_wrong_chart_or_displaced_control_net_when_importing_the_body()
    {
        var native = await ReadNative();
        await Assert.That(native["face-chamfer-refusal"].Single()).IsEqualTo(1d);
        var raw = BrepPrimitives.CreateRectangularSplineSheet(CreateSplineForm(), null);
        var definition = CreateDefinition();
        var record = BrepConverter.ToRecord(raw.WithProceduralBlend(FaceId, definition, Bound));
        var face = record.Faces[0];
        var blend = face.ProceduralBlend!;
        var wrongMap = blend.Map with { Offset = new(0, .1), Scale = new(1, .8) };
        var wrongFace = face with { ProceduralBlend = blend with { Map = wrongMap } };
        var wrongChart = record with { Faces = record.Faces.SetItem(0, wrongFace) };
        await Assert.That(() => BrepConverter.ToKernel(wrongChart)).Throws<ArgumentException>();

        var form = face.Surface!;
        var moved = form.Controls[2] with { X = form.Controls[2].X + .05 };
        var wrongForm = form with { Controls = form.Controls.SetItem(2, moved) };
        var wrongNet = record with { Faces = record.Faces.SetItem(0, face with { Surface = wrongForm }) };
        await Assert.That(() => BrepConverter.ToKernel(wrongNet)).Throws<ArgumentException>();
        await Assert.That(raw.GetFace(FaceId).ProceduralBlend).IsNull();
    }

    [Test]
    public async Task Should_keep_trimmed_parameters_through_reversal_transposition_and_a_reflected_similarity()
    {
        var domain = new Bounds2d(.125, .25, .875, .75);
        var map = new ProceduralBlendParameterMap(new(.75, .875), new(-.5, -.75), SwapAxes: true);
        var origin = Position(.75, .875);
        var plane = new PlanarSurface3d(origin, new(.61 * .75, 0, -.47 * .75), new(0, -.3, 0));
        var body = BrepPrimitives.CreatePlanarRectangle(plane, domain)
            .WithProceduralBlend(FaceId, CreateDefinition(), Bound, map);
        var record = BrepConverter.ToRecord(body);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var face = restored.GetFace(FaceId);
        var blend = face.ProceduralBlend!;
        await Assert.That(blend.Domain).IsEqualTo(domain);
        await Assert.That(restored.GetFaceArea(FaceId)).IsEqualTo(.375 * .3 * .75 * Math.Sqrt(.61 * .61 + .47 * .47))
            .Within(1e-12);
        var p = new Point2d(.21, .54);
        var parameters = map.ToDefinition(p.X, p.Y);
        var sample = blend.EvaluateWithDerivatives(p.X, p.Y);
        await Assert.That(sample.Point.OffsetFrom(Position(parameters.X, parameters.Y)).Length).IsLessThan(1e-12);
        var swapped = face.SwapParameterAxes().ProceduralBlend!;
        var afterSwap = swapped.EvaluateWithDerivatives(p.Y, p.X);
        await Assert.That(afterSwap).IsEqualTo((sample.Point, sample.DerivativeV, sample.DerivativeU));

        var transform = new Transform3d(new(4, -5, 1), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 2));
        var movedBody = restored.Transform(transform);
        var moved = BrepConverter.ToKernel(BrepConverter.ToRecord(movedBody)).GetFace(FaceId).ProceduralBlend!;
        var movedSample = moved.EvaluateWithDerivatives(p.X, p.Y);
        await Assert.That(movedSample.Point.OffsetFrom(transform.Transform(sample.Point)).Length).IsLessThan(1e-12);
        await Assert.That(movedSample.DerivativeU.Subtract(transform.Transform(sample.DerivativeU)).Length).IsLessThan(1e-12);
        await Assert.That(movedSample.DerivativeV.Subtract(transform.Transform(sample.DerivativeV)).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_bound_parameter_distortion_even_for_a_form_on_the_same_plane()
    {
        var form = new BSplineSurface(1, 1,
            [Position(0, 0), Position(0, 1), Position(1, 0), Position(1, 1)], [0, 0, 1, 1], [0, 0, 1, 1], [1, 1, 2, 2]);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(form, null);
        var definition = CreateDefinition();
        // The offset peaks at u = sqrt(2) - 1 for the weighted axial parameter.
        var maximum = .6 * Math.Pow(Math.Sqrt(2) - 1, 2);
        await Assert.That(() => sheet.WithProceduralBlend(FaceId, definition, maximum - .001)).Throws<ArgumentException>();
        var adopted = sheet.WithProceduralBlend(FaceId, definition, maximum + .001);
        await Assert.That(adopted.GetFace(FaceId).ProceduralBlend!.FormDeviationBound).IsEqualTo(maximum + .001);
    }

    private static Point3d Position(double u, double v) => new(.61 * (1 - v), .2 + .6 * u, .47 * v);

    private static BSplineSurface CreateSplineForm()
    {
        var points = Enumerable.Range(0, 4).SelectMany(i => new[] { Position(i / 3d, 0), Position(i / 3d, 1) }).ToArray();
        return new(3, 1, points, [0, 0, 0, 0, 1, 1, 1, 1], [0, 0, 1, 1]);
    }

    private static ChamferSurface3d CreateDefinition()
    {
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var second = new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1));
        var guide = new LineSegment3d(new(.61, .2, .47), new(.61, .8, .47));
        var a = new BSplineCurve2d(1, [new(.61, .2), new(.61, .8)], [0, 0, 1, 1]);
        var b = new BSplineCurve2d(1, [new(.2, .47), new(.8, .47)], [0, 0, 1, 1]);
        return ExactRoundBuilder.CreateChamferSurface(first, second, guide, a, b, new SetbackChamfer(.61, .47, Math.PI / 2));
    }

    private static CircularRoundSurface3d CreateCircularDefinition(ICurve3d guide, double lower, double upper)
    {
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var second = new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1));
        var a = new BSplineCurve2d(1, [new(Radius, .2), new(Radius, .8)], [lower, lower, upper, upper]);
        var b = new BSplineCurve2d(1, [new(.2, Radius), new(.8, Radius)], [lower, lower, upper, upper]);
        return ExactRoundBuilder.CreateCircularRoundSurface(new(first, Radius), new(second, Radius), guide, a, b);
    }

    private static HighOrderRoundSurface3d CreateHighOrderDefinition(ICurve3d guide, double lower, double upper,
        int order, double? thumbweight)
    {
        var contacts = CreateCircularDefinition(guide, lower, upper);
        return ExactRoundBuilder.CreateHighOrderRoundSurface(contacts.First, contacts.Second, guide, contacts.FirstSeed,
            contacts.SecondSeed, order, thumbweight);
    }

    private static (CircularRoundSurface3d Definition, Point3d Center) CreateCylindricalRound(bool paired, bool positive)
    {
        const double radius = 2;
        const double ball = .4;
        var half = (radius - ball) * Math.Sqrt(.5);
        var sign = positive ? 1 : -1;
        var center = paired ? new Point3d(half, sign * half, .2) : new(sign * half, half, .2);
        var leader = new LineSegment3d(center, new(center.X, center.Y, .8));
        var first = new RollingBallSupport(new CylinderSurface3d(Frame3d.Identity, radius), -ball);
        var u = paired ? sign * Math.PI / 4 : positive ? Math.PI / 4 : 3 * Math.PI / 4;
        var firstSeed = new BSplineCurve2d(1, [new(u, .2), new(u, .8)], [0, 0, 1, 1]);
        RollingBallSupport second;
        BSplineCurve2d secondSeed;
        if (paired)
        {
            _ = Frame3d.TryCreate(new(2 * half, 0, 1), new(1, 0, 0), new(0, -1, 0), out var frame);
            second = new(new CylinderSurface3d(frame, radius), -ball);
            var phase = sign * -3 * Math.PI / 4;
            secondSeed = new(1, [new(phase, .8), new(phase, .2)], [0, 0, 1, 1]);
        }
        else
        {
            second = new(new PlanarSurface3d(new(0, half - ball, 0), new(0, 0, 1), new(1, 0, 0)), ball);
            secondSeed = new(1, [new(.2, center.X), new(.8, center.X)], [0, 0, 1, 1]);
        }
        return (ExactRoundBuilder.CreateCircularRoundSurface(first, second, leader, firstSeed, secondSeed), center);
    }

    private static (CircularRoundSurface3d Definition, BSplineCurve Law) CreateCylindricalRadiusLaw(bool paired, bool rational)
    {
        var (circular, _) = CreateCylindricalRound(paired, positive: true);
        var law = rational
            ? new BSplineCurve(2, [new(.39, 0, 0), new(.41, 0, 0), new(.405, 0, 0), new(.43, 0, 0)],
                [0, 0, 0, .47, 1, 1, 1], [1, .84, 1.07, .95])
            : new BSplineCurve(1, [new(.39, 0, 0), new(.43, 0, 0)], [0, 0, 1, 1]);
        var leader = new LineSegment3d(new(0, 0, .2), new(0, 0, .8));
        return (ExactRoundBuilder.CreateCircularRoundSurface(circular.First, circular.Second, leader,
            circular.FirstSeed, circular.SecondSeed, law), law);
    }

    internal static CircularRoundSurface3d CreateSplineSupportRound(string mode)
    {
        double[] knots = [0, 0, 0, 1, 1, 1];
        var points = new Point3d[9];
        var weights = new double[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        {
            points[3 * i + j] = new(i, j, (i == 2 ? .55 : 0) + .024 * i * j + (j == 2 ? .025 : 0));
            weights[3 * i + j] = 1 + .027 * ((i + 2 * j) % 4);
        }
        ISurface3d surface = mode switch
        {
            "polynomial" => new BSplineSurface(2, 2, points, knots, knots),
            "smooth-knot" => CreateKnotSupport(knots, 6),
            "split-knot" => CreateKnotSupport(knots, 4),
            "jump-knot" => CreateKnotSupport(knots, 3),
            "c1-knot" => CreateKnotSupport(knots, 2),
            "rational" => new HomogeneousBSplineSurface(2, 2, points.Select((point, i) =>
                new HomogeneousPoint3d(point.OffsetFrom(default).Scale(weights[i]), weights[i])).ToArray(), knots, knots),
            _ => new BSplineSurface(2, 2, points, knots, knots, weights),
        };
        ISurface3d wall = new PlanarSurface3d(new(.74, 0, -1), new(0, 2, 0), new(0, 0, 2.5));
        if (mode == "two-splines")
        {
            var wallPoints = new Point3d[9];
            for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
            {
                var z = -1 + 1.25 * j;
                wallPoints[3 * i + j] = new(.74 + .025 * i * z + (i == 2 ? .015 : 0), i, z);
            }
            wall = new BSplineSurface(2, 2, wallPoints, knots, knots);
        }
        var first = new RollingBallSupport(surface, .25);
        var second = new RollingBallSupport(wall, .25);
        ICurve3d leader = new LineSegment3d(new(1, .4, .4), new(1, 1.4, .4));
        if (mode is "curved-leader" or "curved-radius-law")
        {
            Point3d[] controls = [new(1, .4, .4), new(1, .59, .432), new(1, .9, .459), new(1, 1.24, .419), new(1, 1.4, .4)];
            double[] guideWeights = [1, 1.01, .99, 1.015, 1];
            double[] guideKnots = [0, 0, 0, 0, .57, 1, 1, 1, 1];
            leader = mode == "curved-leader"
                ? new BSplineCurve(3, controls, guideKnots, guideWeights)
                : new HomogeneousBSplineCurve(3, controls.Select((p, i) =>
                    new HomogeneousPoint3d(p.OffsetFrom(default).Scale(guideWeights[i]), guideWeights[i])).ToArray(), guideKnots);
        }
        var law = mode is "radius-law" or "curved-radius-law"
            ? new BSplineCurve(2, [new(.25, 0, 0), new(.259, 0, 0), new(.253, 0, 0), new(.275, 0, 0)],
                [0, 0, 0, .46, 1, 1, 1], [1, .96, 1.02, .98])
            : null;
        var steps = leader is LineSegment3d ? 1 : 8;
        var seedKnots = new double[steps + 3];
        var pointsA = new Point2d[steps + 1];
        var pointsB = new Point2d[steps + 1];
        for (var i = 0; i <= steps; i++)
        {
            var u = i / (double)steps;
            var station = ReadSplineSupportStation(first, second, leader, u, law);
            pointsA[i] = station.First.Parameters;
            pointsB[i] = station.Second.Parameters;
            seedKnots[i + 1] = u;
        }
        seedKnots[^1] = 1;
        var seedA = MakeSeed(pointsA);
        var seedB = MakeSeed(pointsB);
        return ExactRoundBuilder.CreateCircularRoundSurface(first, second, leader, seedA, seedB, law);

        ICurve2d MakeSeed(Point2d[] points)
        {
            if (mode != "curved-radius-law")
                return new BSplineCurve2d(1, points, seedKnots);
            var weighted = points.Select((p, i) =>
            {
                var w = 1 + .02 * (i % 3);
                return new HomogeneousPoint2d(new(p.X * w, p.Y * w), w);
            }).ToArray();
            return new HomogeneousBSplineCurve2d(1, weighted, seedKnots);
        }
    }

    private static BSplineSurface CreateKnotSupport(double[] uKnots, int degree)
    {
        var knots = new double[2 * degree + 3];
        knots[degree + 1] = .5;
        knots.AsSpan(degree + 2).Fill(1);
        var count = degree + 2;
        var pairCount = degree * (degree - 1) / 2;
        var controls = new Point3d[3 * count];
        for (var j = 0; j < count; j++)
        {
            var active = knots.AsSpan(j + 1, degree);
            var sum = 0d;
            var pairs = 0d;
            for (var k = 0; k < active.Length; k++)
            {
                sum += active[k];
                for (var l = k + 1; l < active.Length; l++)
                    pairs += active[k] * active[l];
            }
            var y = 2 * sum / degree;
            for (var i = 0; i < 3; i++)
            {
                var z = (i == 2 ? .55 : 0) + .024 * i * y + .025 * pairs / pairCount + (j == count - 1 ? .008 : 0);
                controls[i * count + j] = new(i, y, z);
            }
        }
        return new(2, degree, controls, uKnots, knots);
    }

    internal static HighOrderRoundSurface3d CreateHighOrderSplineSupportRound(string mode, int order, double? weight)
    {
        var circular = CreateSplineSupportRound(mode);
        return ExactRoundBuilder.CreateHighOrderRoundSurface(circular.First, circular.Second, circular.Leader,
            circular.FirstSeed, circular.SecondSeed, order, weight);
    }

    private static HighOrderRoundStation ReadSplineSupportStation(RollingBallSupport first, RollingBallSupport second,
        ICurve3d leader, double u, BSplineCurve? law = null)
    {
        var y = leader.Evaluate(u).Y * .5;
        if (law is not null)
        {
            var radius = law.Evaluate(u).X;
            first = first with { SignedOffset = Math.CopySign(radius, first.SignedOffset) };
            second = second with { SignedOffset = Math.CopySign(radius, second.SignedOffset) };
        }
        return ExactRoundBuilder.TryCreateHighOrderSectionAt(new(first, new(.52, y)), new(second, new(y, .57)),
            leader, u, 2, out var station, thumbweight: .3) ? station :
            throw new InvalidOperationException("The spline fixture's contact station did not solve.");
    }

    private static CircularRoundSurface3d CreateVariableDefinition(BSplineCurve law, bool reverseFirstNormal = false,
        LineSegment3d? guide = null)
    {
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var second = new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1));
        var start = law.ControlPoints[0].X;
        var end = law.ControlPoints[^1].X;
        var sign = reverseFirstNormal ? -1 : 1;
        var a = new BSplineCurve2d(1, [new(start, .2), new(end, .8)], [0, 0, 1, 1]);
        var b = new BSplineCurve2d(1, [new(.2, sign * start), new(.8, sign * end)], [0, 0, 1, 1]);
        return ExactRoundBuilder.CreateCircularRoundSurface(new(first, sign), new(second, 1),
            guide ?? new LineSegment3d(new(0, .2, 0), new(0, .8, 0)), a, b, law);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("high_order_rounds", "TEDTOOLKIT_HIGH_ORDER_ROUNDS_SOLIDCORE_REFERENCE");
}
