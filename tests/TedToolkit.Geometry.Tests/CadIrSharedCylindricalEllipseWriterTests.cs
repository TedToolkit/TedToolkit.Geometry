using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrSharedCylindricalEllipseWriterTests
{
    private const string Prefix = "toolkit:shared-cylinder";
    private const string SharedEdge = Prefix + ":edge#0";
    private const double FirstAngle = 2.3599925884656283;
    private const double LastAngle = 3.923192718713960;

    /// <summary>Checks both opposite coedges, both original UV bases, and strict readback of one shared named ellipse.</summary>
    [Test]
    public async Task Should_share_one_named_ellipse_between_the_archived_plane_and_open_cylindrical_face()
    {
        var source = ArchivedConnectedSheet();
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var baseline = Model(Write(WithoutSharedLabel(source)));
        var output = Write(source);
        var written = Model(output);
        var carrier = Find(written, "edges", SharedEdge)["carrier"]!;
        await Assert.That(Find(written, "curves", Prefix + ":curve#0")["geometry"]!["kind"]!.GetValue<string>()).IsEqualTo("ellipse");
        await Assert.That(carrier["param_range"]![0]!.GetValue<double>()).IsEqualTo(FirstAngle).Within(2e-13);
        await Assert.That(carrier["param_range"]![1]!.GetValue<double>()).IsEqualTo(LastAngle).Within(2e-13);
        await CheckIndependentStations(written, baseline);
        await CheckPlanarNeighborCarriers(written);

        var read = await ReadStrict(output);
        var target = await CheckSharedEdge(read, typeof(EllipseRecord));
        var support = read.Faces.Single(face => face.Surface is not null).Surface!;
        var originalSupport = source.Faces[1].Surface!;
        await Assert.That(support.KnotsU.SequenceEqual(originalSupport.KnotsU)).IsTrue();
        await Assert.That(support.KnotsV.SequenceEqual(originalSupport.KnotsV)).IsTrue();
        await Assert.That(support.Controls.SequenceEqual(originalSupport.Controls)).IsTrue();
        await Assert.That(support.Weights.SequenceEqual(originalSupport.Weights)).IsTrue();

        var body = BrepConverter.ToKernel(read, validateTopology: true);
        var edge = body.GetEdge(new(target));
        for (var faceIndex = 0; faceIndex < read.Faces.Length; faceIndex++)
        {
            var face = body.GetFace(new(faceIndex));
            await Assert.That(face.Loops.Length).IsEqualTo(1);
            var use = body.GetLoop(face.Loops[0]).Edges.ToArray().Single(item => item.Edge.Index == target);
            for (var i = 0; i <= 64; i++)
            {
                var parameter = edge.Interval.Evaluate(i / 64d);
                var point = edge.Curve.Evaluate(parameter);
                var uv = use.ParameterCurve.Evaluate(parameter);
                var lifted = face.Plane is { } plane ? plane.Evaluate(uv.X, uv.Y) : face.Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(point.OffsetFrom(ArchivedPoint(parameter)).Length).IsLessThan(1e-11);
                await Assert.That(lifted.OffsetFrom(point).Length).IsLessThanOrEqualTo(read.Edges[target].Tolerance);
            }
        }
    }

    /// <summary>Checks that an excess interior lift gap on either coedge retains the same spline and wire data.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Should_leave_the_shared_spline_when_either_authored_pcurve_does_not_lift(int face)
    {
        var source = ArchivedConnectedSheet();
        var loopIndex = source.Faces[face].Loops.Single();
        var loop = source.Loops[loopIndex];
        var index = Enumerable.Range(0, loop.Trims.Length).Single(i => loop.Trims[i].Edge == 0);
        var occurrence = loop.Trims[index];
        var spline = (HomogeneousSplineCurve2dRecord)occurrence.ParameterCurve;
        var middle = spline.Controls.Length / 2;
        var control = spline.Controls[middle];
        var moved = control with { Numerator = control.Numerator with { Y = control.Numerator.Y + .01 } };
        var changed = occurrence with { ParameterCurve = spline with { Controls = spline.Controls.SetItem(middle, moved) } };
        var damaged = source with { Loops = source.Loops.SetItem(loopIndex, loop with { Trims = loop.Trims.SetItem(index, changed) }) };

        var output = Write(damaged);
        var baseline = Write(WithoutSharedLabel(damaged));
        await Assert.That(output.SequenceEqual(baseline)).IsTrue();
        await CheckIndependentStations(Model(output), Model(baseline));
        await CheckPlanarNeighborCarriers(Model(output));
        await CheckSharedEdge(await ReadStrict(output), typeof(SplineCurveRecord));
    }

    private static async Task CheckIndependentStations(JsonNode model, JsonNode baseline)
    {
        await Assert.That(JsonNode.DeepEquals(model["surfaces"], baseline["surfaces"])).IsTrue();
        await Assert.That(JsonNode.DeepEquals(model["coedges"], baseline["coedges"])).IsTrue();
        await Assert.That(JsonNode.DeepEquals(model["pcurves"], baseline["pcurves"])).IsTrue();
        var uses = model["coedges"]!.AsArray().Where(row => row!["edge"]!.GetValue<string>() == SharedEdge).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(uses[0]!["sense"]!.GetValue<string>() == uses[1]!["sense"]!.GetValue<string>()).IsFalse();
        for (var i = 0; i < uses.Length; i++)
        {
            var own = uses[i]!;
            var other = uses[1 - i]!;
            await Assert.That(own["radial_next"]!.GetValue<string>()).IsEqualTo(other["id"]!.GetValue<string>());
            var link = own["pcurves"]![0]!;
            var degree = Find(model, "pcurves", link["pcurve"]!.GetValue<string>())["geometry"]!["degree"]!.GetValue<int>();
            await Assert.That(degree).IsEqualTo(i == 0 ? 2 : 4);
            var reverse = own["sense"]!.GetValue<string>() == "reversed";
            await Assert.That(link["parameter_range"]![0]!.GetValue<double>()).IsEqualTo(reverse ? 1 : 0);
            await Assert.That(link["parameter_range"]![1]!.GetValue<double>()).IsEqualTo(reverse ? 0 : 1);
        }
    }

    private static async Task CheckPlanarNeighborCarriers(JsonNode model)
    {
        foreach (var index in new[] { 5, 7, 9 })
            await Assert.That(Find(model, "curves", FormattableString.Invariant($"{Prefix}:curve#{index}"))["geometry"]!["kind"]!.GetValue<string>())
                .IsEqualTo("ellipse");
    }

    private static async Task<int> CheckSharedEdge(BrepRecord read, Type carrier)
    {
        await Assert.That(read.Faces.Length).IsEqualTo(2);
        await Assert.That(read.Edges.Length).IsEqualTo(11);
        var plane = read.Loops[read.Faces.Single(face => face.Plane is not null).Loops.Single()].Trims;
        var cylinder = read.Loops[read.Faces.Single(face => face.Surface is not null).Loops.Single()].Trims;
        var planar = plane.Single(trim => cylinder.Any(neighbor => neighbor.Edge == trim.Edge));
        var shared = planar.Edge!.Value;
        await Assert.That(read.Edges[shared].Curve.GetType()).IsEqualTo(carrier);
        await Assert.That(planar.IsReversed == cylinder.Single(trim => trim.Edge == shared).IsReversed).IsFalse();
        return shared;
    }

    private static Point3d ArchivedPoint(double angle)
    {
        var a = 4.030500777801395 * Math.Cos(angle);
        var b = 3.9999999999999996 * Math.Sin(angle);
        return new(-55.984720649826585 + .7071067811865488 * a - .7071067811865461 * b,
            -35.9847206498266 + .7071067811865461 * a + .7071067811865488 * b, 0);
    }

    private static async Task<BrepRecord> ReadStrict(byte[] bytes)
    {
        var read = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(read.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = read.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    private static BrepRecord WithoutSharedLabel(BrepRecord source) =>
        source with { Edges = source.Edges.SetItem(0, source.Edges[0] with { CurveLabel = null }) };

    private static byte[] Write(BrepRecord source) => CadIrGeometryWriter.WriteBody(source, Prefix);
    private static JsonNode Model(byte[] bytes) => JsonNode.Parse(bytes)!["model"]!;
    private static JsonNode Find(JsonNode model, string table, string id) =>
        model[table]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == id)!;

    private static BrepRecord ArchivedConnectedSheet()
    {
        using var fixture = JsonDocument.Parse(NativeExtract);
        var read = SolidCoreBrepReference.ReadMaterialBody(fixture.RootElement);
        return read with
        {
            Edges = [.. read.Edges.Select(edge => edge.Curve is HomogeneousSplineCurveRecord form
                ? edge with { Curve = ToPositiveCartesian(form) } : edge)],
        };

        static SplineCurveRecord ToPositiveCartesian(HomogeneousSplineCurveRecord spline) => new(spline.Degree,
            [.. spline.Controls.Select(control => new Coordinate3(control.Numerator.X / control.Weight,
                control.Numerator.Y / control.Weight, control.Numerator.Z / control.Weight))],
            spline.Knots, [.. spline.Controls.Select(control => control.Weight)]);
    }

    // Native 014-drafted-box-with-rounds-shelled.bodies.json.gz, b7 faces 4 and 6. Only IDs
    // and the open shell membership are remapped. The surface, trim and vertex numbers are the
    // pinned authored forms, including native edge 16 and both opposite loop occurrences.
    private const string NativeExtract = """
        {
          "vertices": [
            {"point":[-60.0,-36.015221207633004,-3.552713678800501E-15],"tolerance":8E-05},
            {"point":[-56.015221207633004,-39.999999999999986,-3.552713678800501E-15],"tolerance":8E-05},
            {"point":[-56.50045345896304,-32.51567466659604,40.0],"tolerance":8E-05},
            {"point":[-52.51567466659601,-36.50045345896302,40.0],"tolerance":8E-05},
            {"point":[-60.0,36.015221207633004,-7.105427357601002E-15],"tolerance":8E-05},
            {"point":[-56.015221207633004,39.999999999999986,-7.105427357601002E-15],"tolerance":8E-05},
            {"point":[56.015221207633004,39.999999999999986,-3.552713678800501E-15],"tolerance":8E-05},
            {"point":[60.0,36.015221207633004,-3.552713678800501E-15],"tolerance":8E-05},
            {"point":[60.0,-36.015221207633004,-7.105427357601002E-15],"tolerance":8E-05},
            {"point":[56.015221207633004,-39.999999999999986,-7.105427357601002E-15],"tolerance":8E-05}
          ],
          "edges": [
            {"curve":{"frame":{"origin":[-55.984720649826585,-35.9847206498266,0.0],"x_axis":[0.7071067811865488,0.7071067811865461,0.0],"y_axis":[-0.7071067811865461,0.7071067811865488,0.0]},"kind":"ellipse","radii":[4.030500777801395,3.9999999999999996]},"interval":[0.0,1.0],"nurbs":{"homogeneous":[[-59.99999999999997,-36.015221207633004,0.0,1.0],[-42.58724013468136,-28.391493423120895,0.0,0.7097873355780229],[-56.015221207633,-39.99999999999999,0.0,1.0]],"kind":"rational_spline","knots":[0.0,0.0,0.0,1.0,1.0,1.0]},"tolerance":8E-05,"uses":[{"face":0,"loop":0,"position":0,"upper":true},{"face":1,"loop":0,"position":1,"upper":false}],"vertices":[0,1]},
            {"curve":{"end":[-54.73565984889734,-30.750881056530343,60.17168326662992],"kind":"line","start":[-61.794834289160136,-37.81005549679314,-20.515049799889788]},"interval":[0.2542555513181675,0.7500000000000001],"tolerance":8E-05,"uses":[{"face":1,"loop":0,"position":0,"upper":true}],"vertices":[0,2]},
            {"curve":{"end":[-50.750881056530346,-34.73565984889733,60.17168326662992],"kind":"line","start":[-57.81005549679314,-41.79483428916012,-20.515049799889788]},"interval":[0.2542555513181675,0.7500000000000001],"tolerance":8E-05,"uses":[{"face":1,"loop":0,"position":2,"upper":false}],"vertices":[1,3]},
            {"curve":{"frame":{"origin":[-52.48517410878961,-32.485174108789636,40.0],"x_axis":[0.7071067811865488,0.7071067811865461,0.0],"y_axis":[0.7071067811865461,-0.7071067811865488,0.0]},"kind":"ellipse","radii":[4.030500777801395,3.9999999999999996]},"interval":[0.0,1.0],"nurbs":{"homogeneous":[[-52.51567466659601,-36.50045345896302,40.0,1.0],[-40.103306319587375,-25.907559608026958,28.391493423120874,0.7097873355780219],[-56.500453458963,-32.51567466659604,40.0,1.0]],"kind":"rational_spline","knots":[0.0,0.0,0.0,1.0,1.0,1.0]},"tolerance":8E-05,"uses":[{"face":1,"loop":0,"position":3,"upper":false}],"vertices":[3,2]},
            {"curve":{"end":[-60.0,-40.0,0.0],"kind":"line","start":[-60.0,40.0,0.0]},"interval":[0.04980973490458744,0.9501902650954126],"tolerance":2E-05,"uses":[{"face":0,"loop":0,"position":1,"upper":true}],"vertices":[4,0]},
            {"curve":{"frame":{"origin":[-55.9847206498266,35.9847206498266,0.0],"x_axis":[0.707106781186548,-0.7071067811865471,0.0],"y_axis":[0.7071067811865471,0.707106781186548,0.0]},"kind":"ellipse","radii":[4.030500777801414,4.000000000000013]},"interval":[0.0,1.0],"nurbs":{"homogeneous":[[-56.015221207633004,40.00000000000001,0.0,1.0],[-42.58724013468131,28.391493423120885,0.0,0.7097873355780219],[-60.00000000000001,36.015221207633004,0.0,1.0]],"kind":"rational_spline","knots":[0.0,0.0,0.0,1.0,1.0,1.0]},"tolerance":8E-05,"uses":[{"face":0,"loop":0,"position":2,"upper":true}],"vertices":[5,4]},
            {"curve":{"kind":"spline","knots":[3.9847787923669955,3.9847787923669955,116.015221207633,116.015221207633],"points":[[56.015221207633004,40.0,0.0],[-56.015221207633004,40.0,0.0]]},"interval":[3.9847787923669955,116.015221207633],"tolerance":2E-05,"uses":[{"face":0,"loop":0,"position":3,"upper":true}],"vertices":[6,5]},
            {"curve":{"frame":{"origin":[55.984720649826585,35.9847206498266,0.0],"x_axis":[-0.7071067811865488,-0.7071067811865461,0.0],"y_axis":[0.7071067811865461,-0.7071067811865488,0.0]},"kind":"ellipse","radii":[4.030500777801395,3.9999999999999996]},"interval":[0.0,1.0],"nurbs":{"homogeneous":[[59.99999999999997,36.015221207633004,0.0,1.0],[42.58724013468136,28.391493423120895,0.0,0.7097873355780229],[56.015221207633,39.99999999999999,0.0,1.0]],"kind":"rational_spline","knots":[0.0,0.0,0.0,1.0,1.0,1.0]},"tolerance":8E-05,"uses":[{"face":0,"loop":0,"position":4,"upper":true}],"vertices":[7,6]},
            {"curve":{"end":[60.0,40.0,0.0],"kind":"line","start":[60.0,-40.0,0.0]},"interval":[0.04980973490458744,0.9501902650954125],"tolerance":2E-05,"uses":[{"face":0,"loop":0,"position":5,"upper":true}],"vertices":[8,7]},
            {"curve":{"frame":{"origin":[55.9847206498266,-35.9847206498266,0.0],"x_axis":[-0.707106781186548,0.7071067811865471,0.0],"y_axis":[-0.7071067811865471,-0.707106781186548,0.0]},"kind":"ellipse","radii":[4.030500777801414,4.000000000000013]},"interval":[0.0,1.0],"nurbs":{"homogeneous":[[56.015221207633004,-40.00000000000001,0.0,1.0],[42.58724013468131,-28.391493423120885,0.0,0.7097873355780219],[60.00000000000001,-36.015221207633004,0.0,1.0]],"kind":"rational_spline","knots":[0.0,0.0,0.0,1.0,1.0,1.0]},"tolerance":8E-05,"uses":[{"face":0,"loop":0,"position":6,"upper":true}],"vertices":[9,8]},
            {"curve":{"kind":"spline","knots":[3.9847787923669955,3.9847787923669955,116.015221207633,116.015221207633],"points":[[-56.015221207633004,-40.00000000000001,0.0],[56.01522120763301,-40.0,0.0]]},"interval":[3.9847787923669955,116.015221207633],"tolerance":2E-05,"uses":[{"face":0,"loop":0,"position":7,"upper":true}],"vertices":[1,9]}
          ],
          "faces": [
            {"domain":[[19.322128060207774,139.32212806020777],[39.322128060207774,119.32212806020777]],"loops":[{"edges":[{"edge":0,"forward":false,"pcurve":{"homogeneous":[[139.32212806020775,43.30690685257477,1.0],[98.88908206291495,27.910348505112704,0.7097873355780229],[135.33734926784078,39.32212806020778,1.0]],"kind":"rational_spline","knots":[0.0,0.0,0.0,1.0,1.0,1.0]}},{"edge":4,"forward":false,"pcurve":{"kind":"spline","knots":[0.04980973490458744,0.04980973490458744,0.9501902650954126,0.9501902650954126],"points":[[139.32212806020777,115.33734926784078],[139.32212806020777,43.30690685257477]]}},{"edge":5,"forward":false,"pcurve":{"homogeneous":[[135.33734926784078,119.32212806020777,1.0],[98.88908206291484,84.69333535135439,0.7097873355780219],[139.32212806020777,115.33734926784078,1.0]],"kind":"rational_spline","knots":[0.0,0.0,0.0,1.0,1.0,1.0]}},{"edge":6,"forward":false,"pcurve":{"kind":"spline","knots":[3.9847787923669955,3.9847787923669955,116.015221207633,116.015221207633],"points":[[23.30690685257477,119.32212806020777],[135.33734926784078,119.32212806020777]]}},{"edge":7,"forward":false,"pcurve":{"homogeneous":[[19.322128060207802,115.33734926784078,1.0],[13.714601793552243,84.69333535135449,0.7097873355780229],[23.306906852574777,119.32212806020777,1.0]],"kind":"rational_spline","knots":[0.0,0.0,0.0,1.0,1.0,1.0]}},{"edge":8,"forward":false,"pcurve":{"kind":"spline","knots":[0.04980973490458744,0.04980973490458744,0.9501902650954125,0.9501902650954125],"points":[[19.322128060207774,43.30690685257477],[19.322128060207774,115.33734926784078]]}},{"edge":9,"forward":false,"pcurve":{"homogeneous":[[23.30690685257477,39.322128060207774,1.0],[13.714601793552212,27.910348505112644,0.7097873355780219],[19.322128060207774,43.30690685257477,1.0]],"kind":"rational_spline","knots":[0.0,0.0,0.0,1.0,1.0,1.0]}},{"edge":10,"forward":false,"pcurve":{"kind":"spline","knots":[3.9847787923669955,3.9847787923669955,116.015221207633,116.015221207633],"points":[[135.33734926784078,39.322128060207774],[23.30690685257477,39.322128060207774]]}}],"kind":"edges"}],"surface":{"kind":"plane","origin":[79.32212806020777,-79.32212806020777,0.0],"u_axis":[-1.0,0.0,0.0],"v_axis":[0.0,1.0,0.0]}},
            {"domain":[[0.0,1.0],[0.25175880139964196,0.7500000000000001]],"loops":[{"edges":[{"edge":1,"forward":false,"pcurve":{"kind":"spline","knots":[0.2542555513181675,0.2542555513181675,0.7500000000000001,0.7500000000000001],"points":[[-5.645607344243854E-17,0.25425555131816757],[-1.6653345369377348E-16,0.75]]}},{"edge":0,"forward":true,"pcurve":{"homogeneous":[[2.869944832562322E-16,0.2542555513181672,0.9999999999999988],[0.24999999999999897,0.21585119260633637,0.854893667789011],[0.4032624451926734,0.20304973970239273,0.8065248903853484],[0.6048936677890105,0.21585119260633645,0.8548936677890113],[0.9999999999999999,0.2542555513181673,1.0]],"kind":"rational_spline","knots":[0.0,0.0,0.0,0.0,0.0,1.0,1.0,1.0,1.0,1.0]}},{"edge":2,"forward":true,"pcurve":{"kind":"spline","knots":[0.2542555513181675,0.2542555513181675,0.7500000000000001,0.7500000000000001],"points":[[0.9999999999999999,0.25425555131816735],[0.9999999999999999,0.7499999999999996]]}},{"edge":3,"forward":true,"pcurve":{"homogeneous":[[0.999999999999999,0.749999999999999,0.9999999999999991],[0.6048936677890101,0.6396599826259884,0.8548936677890101],[0.4032624451926731,0.6028799768346518,0.8065248903853474],[0.2499999999999991,0.6396599826259887,0.8548936677890104],[-1.6653345369377346E-16,0.7499999999999999,1.0]],"kind":"rational_spline","knots":[0.0,0.0,0.0,0.0,0.0,1.0,1.0,1.0,1.0,1.0]}}],"kind":"edges"}],"nurbs":{"homogeneous":[[[-60.017624993208564,-36.03284620084159,-0.20145459420992395,1.0],[-56.500453458962994,-32.51567466659604,40.000000000000014,1.0]],[[-42.57842763807703,-28.382680926516592,0.10072729710496925,0.7097873355780223],[-40.081983826014,-25.88623711445358,28.635210639890087,0.7097873355780223]],[[-56.03284620084158,-40.01762499320857,-0.2014545942099235,1.0],[-52.51567466659601,-36.50045345896302,40.00000000000003,1.0]]],"kind":"rational_spline","u_knots":[0.0,0.0,0.0,1.0,1.0,1.0],"v_knots":[0.25175880139964196,0.25175880139964196,0.7500000000000001,0.7500000000000001]},"surface":{"frame":{"origin":[-57.81005549679314,-37.81005549679314,-20.863672770880424],"x_axis":[-0.9961946980917455,0.0,0.08715574274765873],"y_axis":[0.007567436278487816,-0.9962234400966147,0.08649619246092882]},"kind":"cylinder","radius":3.9999999999999996}}
          ],
          "shells": [{"faces":[{"face":0,"forward":true},{"face":1,"forward":true}],"kind":"faces","wires":[]}],
          "regions": [{"shells":[0],"void":false}],
          "tolerance": 2e-5,
          "version": 4
        }
        """;
}
