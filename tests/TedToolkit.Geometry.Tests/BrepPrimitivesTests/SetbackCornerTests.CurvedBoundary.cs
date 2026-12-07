using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Tests.MixedCornerReference;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("d-prism", false, 0d)]
    [Arguments("d-prism", true, 0d)]
    [Arguments("knife-edge", false, -1d / 21)]
    public async Task Should_match_native_curved_setback_boundaries(string name, bool translated, double minimumCurvature)
    {
        var native = await ReadCurvedGraphFixture();
        var translation = translated ? new Vector3d(64, -96, 192) : default;
        var placement = Transform3d.Identity.Translate(translation);
        var (faces, rounds) = ReadCurvedGraphInputs(native, name, placement);
        var boundary = SetbackCurvedBoundary.Create(faces, rounds, native[$"{name}-tolerance"][0]);
        await Assert.That(boundary.Convex).IsTrue();
        await Assert.That(boundary.RoundingFactor).IsGreaterThan(1d);
        await Assert.That(boundary.FaceCurvatures.Min()).IsEqualTo(minimumCurvature).Within(1e-12);
        await Assert.That(boundary.RoundCurvatures.Min()).IsEqualTo(minimumCurvature).Within(1e-11);
        await Assert.That(boundary.Domain.Max(p => (p.X * p.X + p.Y * p.Y))).IsEqualTo(1d).Within(1e-13);
        const double tolerance = 3e-9;
        var cycle = native[$"{name}-cycle"];
        var offset = boundary.Origin.OffsetFrom(default);
        var degree = (int)native[$"{name}-degree"][0];
        var monomials = SetbackPolynomialBasis.ReadMonomials(degree);
        var free = monomials.Length;
        double[] stations = [0, .125, .35, .5, .8, 1];
        for (var i = 0; i < faces.Length; i++)
        {
            var side = boundary.Cycle[i];
            var next = (i + 1) % faces.Length;
            await Assert.That(side.RoundIndex).IsEqualTo((int)cycle[3 * i]);
            await Assert.That(side.FaceIndex).IsEqualTo((int)cycle[3 * i + 1]);
            await Assert.That(side.Reversed).IsEqualTo(cycle[3 * i + 2] == 1);
            var patch = ReadRound(native[$"{name}-patch-{i}"]).Transform(placement);
            var (position, derivative) = boundary.GetRoundRibbon(i);
            foreach (var v in stations)
            {
                var seam = patch.EvaluateJet(0, v);
                var h0 = position.EvaluateHomogeneous(v);
                var h1 = derivative.EvaluateHomogeneous(v);
                var jet = position.EvaluateWithDerivative(v);
                var along = h1.Numerator.Subtract(jet.Point.OffsetFrom(default).Scale(h1.Weight)).Divide(h0.Weight);
                await Assert.That(jet.Point.Along(offset, 1).OffsetFrom(seam.Position).Length).IsLessThan(tolerance);
                await Assert.That(along.Subtract(seam.DerivativeU).Length).IsLessThan(tolerance);
                await Assert.That(jet.Derivative.Subtract(seam.DerivativeV).Length).IsLessThan(tolerance);
            }
            await CheckSpring(boundary.StartSides[i], side.FaceIndex, patch, 0);
            await CheckSpring(boundary.EndSides[i], boundary.Cycle[next].FaceIndex, patch, 1);
            await Assert.That(boundary.EndSides[i].Curve.Evaluate(1).OffsetFrom(boundary.StartSides[next].Curve.Evaluate(1)).Length)
                .IsLessThan(tolerance);
            var rows = SetbackCurvedPatchRows.Create(boundary, i, degree, free);
            await CheckProjectedRows(rows, patch, i, next, free);
            await CheckAdjacentColumns(rows, patch, i);
            free = rows.NextFreeVariable;
        }

        async Task CheckAdjacentColumns(SetbackCurvedPatchRows rows, BSplineSurface patch, int index)
        {
            var fitted = SetbackCurvedAdjacentColumns.Fit(boundary, index, rows);
            await Assert.That(fitted).IsNotNull();
            var net = fitted!.Patch.Base;
            var expected = SetbackBezierNet.FromSurface(patch);
            var constraint = 0;
            foreach (var j in new[] { 0, 1, net.DegreeV, net.DegreeV - 1 })
            {
                for (var i = 0; i <= net.DegreeU; i++)
                {
                    var a = net[i, j];
                    var b = expected[i, j];
                    var delta = a.Numerator.Add(offset.Scale(a.Weight)).Subtract(b.Numerator);
                    await Assert.That(a.Weight).IsEqualTo(b.Weight).Within(tolerance);
                    await Assert.That(Math.Abs(delta.Dot(boundary.AxisX))).IsLessThan(tolerance);
                    await Assert.That(Math.Abs(delta.Dot(boundary.AxisY))).IsLessThan(tolerance);
                    if (i < net.DegreeU - 1)
                    {
                        await Assert.That(Math.Abs(delta.Dot(boundary.Axis))).IsLessThan(tolerance);
                        continue;
                    }
                    await Assert.That(fitted.HeightTargets[constraint]).IsEqualTo(-delta.Dot(boundary.Axis)).Within(tolerance);
                    for (var t = 0; t < monomials.Length; t++)
                        await Assert.That(fitted.HeightEqualities[constraint, t])
                            .IsEqualTo(fitted.Patch.Heights[t].Coefficients[i, j]);
                    constraint++;
                }
            }
        }

        async Task CheckProjectedRows(SetbackCurvedPatchRows rows, BSplineSurface patch, int index, int next, int firstFree)
        {
            var expected = SetbackBezierNet.FromSurface(patch);
            var net = rows.Interpolated.Base;
            var (u, v) = (net.DegreeU, net.DegreeV);
            await Assert.That(u).IsEqualTo(expected.DegreeU);
            await Assert.That(v).IsEqualTo(expected.DegreeV);
            await Assert.That(rows.NextFreeVariable - firstFree).IsEqualTo((u - 3) * (v - 3));
            for (var i = 0; i <= u; i++)
            {
                await Check(rows.StartColumn[i], expected[i, 0]);
                await Check(rows.EndColumn[i], expected[i, v]);
                for (var j = 2; j <= v - 2; j++)
                    await Check(net[i, j], expected[i, j]);
            }
            var variables = new double[rows.NextFreeVariable];
            variables[Array.IndexOf(monomials, (0, 0))] = 2;
            variables[Array.IndexOf(monomials, (1, 0))] = 3;
            variables[Array.IndexOf(monomials, (0, 1))] = -4;
            variables[firstFree] = .25;
            var heights = rows.Interpolated.Evaluate(variables, boundary.Axis);
            await Assert.That(Height(2, 2)).IsEqualTo(.25).Within(tolerance);
            await Assert.That(Height(2, 3)).IsEqualTo(0d).Within(tolerance);
            for (var j = 0; j <= v; j++)
            {
                var t = (double)j / v;
                var basePoint = boundary.Domain[index];
                var endPoint = boundary.Domain[next];
                var at = boundary.StartSides[index].InteriorDirection;
                var bt = boundary.EndSides[index].InteriorDirection;
                var height = 2 + 3 * double.Lerp(basePoint.X, endPoint.X, t) - 4 * double.Lerp(basePoint.Y, endPoint.Y, t);
                var slope = (3 * double.Lerp(at.X, bt.X, t) - 4 * double.Lerp(at.Y, bt.Y, t)) / boundary.Radius;
                await Assert.That(Height(u, j)).IsEqualTo(height).Within(tolerance);
                await Assert.That(Height(u - 1, j)).IsEqualTo(height + slope / u).Within(tolerance);
            }

            double Height(int i, int j) => heights[i, j].Numerator.Subtract(net[i, j].Numerator).Dot(boundary.Axis);

            async Task Check(HomogeneousPoint3d actual, HomogeneousPoint3d wanted)
            {
                var delta = actual.Numerator.Add(offset.Scale(actual.Weight)).Subtract(wanted.Numerator);
                await Assert.That(actual.Weight).IsEqualTo(wanted.Weight).Within(tolerance);
                await Assert.That(Math.Abs(delta.Dot(boundary.AxisX))).IsLessThan(tolerance);
                await Assert.That(Math.Abs(delta.Dot(boundary.AxisY))).IsLessThan(tolerance);
            }
        }

        async Task CheckSpring(SetbackCurvedSide side, int faceIndex, BSplineSurface patch, double v)
        {
            var curve = side.Curve;
            var controls = curve.ControlPoints.ToArray();
            await Assert.That(controls[^2].Weight).IsEqualTo(1d);
            await Assert.That(controls[^1].Weight).IsEqualTo(1d);
            foreach (var u in stations)
            {
                var actual = curve.EvaluateWithDerivative(u);
                var expected = patch.EvaluateJet(u, v);
                var (distance, normal) = boundary.LocalFaces[faceIndex].GetSignedDistance(actual.Point);
                await Assert.That(Math.Abs(distance)).IsLessThan(tolerance);
                await Assert.That(Math.Abs(normal.Dot(actual.Derivative))).IsLessThan(tolerance);
                await Assert.That(actual.Point.Along(offset, 1).OffsetFrom(expected.Position).Length).IsLessThan(tolerance);
                await Assert.That(actual.Derivative.Subtract(expected.DerivativeU).Length).IsLessThan(tolerance);
                foreach (var field in new[] { side.TangentU, side.TangentV })
                {
                    var direction = field.EvaluateHomogeneous(u);
                    var tangent = direction.Numerator.Subtract(actual.Point.OffsetFrom(default).Scale(direction.Weight));
                    await Assert.That(Math.Abs(normal.Dot(tangent))).IsLessThan(tolerance * Math.Max(1, tangent.Length));
                }
            }
        }
    }

    [Test]
    [Arguments("d-prism")]
    [Arguments("knife-edge")]
    [Arguments("sphere")]
    [Arguments("countersink")]
    public async Task Should_reconstruct_the_complete_native_curved_g1_graph(string name)
    {
        var native = await ReadCurvedGraphFixture();
        var (faces, rounds) = ReadCurvedGraphInputs(native, name, Transform3d.Identity);
        var tolerance = native[$"{name}-tolerance"][0];
        var boundary = SetbackCurvedBoundary.Create(faces, rounds, tolerance);
        var fill = SetbackCurvedGraph.Create(boundary, tolerance);
        await Assert.That(fill).IsNotNull();
        await Assert.That(fill!.Degree).IsEqualTo((int)native[$"{name}-degree"][0]);
        await Assert.That(fill.Patches.Length).IsEqualTo(2 * faces.Length);
        double[] stations = [0, .2, .5, .8, 1];
        for (var i = 0; i < fill.Patches.Length; i++)
        {
            var patch = fill.Patches[i];
            var wanted = ReadRound(native[$"{name}-patch-{i}"]);
            await Assert.That(patch.DegreeU).IsEqualTo(wanted.DegreeU);
            await Assert.That(patch.DegreeV).IsEqualTo(wanted.DegreeV);
            foreach (var u in stations)
            foreach (var v in stations)
            {
                var a = patch.EvaluateJet(u, v);
                var b = wanted.EvaluateJet(u, v);
                await Assert.That(a.Position.OffsetFrom(b.Position).Length).IsLessThan(3e-6);
                await Assert.That(a.DerivativeU.Subtract(b.DerivativeU).Length).IsLessThan(2e-5);
                await Assert.That(a.DerivativeV.Subtract(b.DerivativeV).Length).IsLessThan(2e-5);
            }
        }
        var count = faces.Length;
        for (var i = 0; i < count; i++)
        {
            var next = (i + 1) % count;
            var outer = fill.Patches[i];
            var inner = fill.Patches[count + i];
            var neighbor = fill.Patches[count + next];
            foreach (var t in new[] { .2, .5, .8 })
            {
                await CheckG1(outer.EvaluateJet(1, .5 * t), inner.EvaluateJet(1, 1 - t));
                await CheckG1(outer.EvaluateJet(1, .5 * (1 + t)), neighbor.EvaluateJet(t, 1));
                await CheckG1(inner.EvaluateJet(t, 0), neighbor.EvaluateJet(0, t));
                foreach (var end in new[] { 0, 1 })
                {
                    var jet = outer.EvaluateJet(t, end);
                    var support = faces[boundary.Cycle[(i + end) % count].FaceIndex];
                    var (distance, normal) = support.GetSignedDistance(jet.Position);
                    await Assert.That(Math.Abs(distance)).IsLessThan(3e-9);
                    var angle = jet.DerivativeU.Cross(jet.DerivativeV).AngleTo(normal);
                    await Assert.That(Math.Min(angle, Math.PI - angle)).IsLessThan(3e-9);
                }
            }
        }

        static async Task CheckG1(SurfaceDerivatives3d first, SurfaceDerivatives3d second)
        {
            await Assert.That(first.Position.OffsetFrom(second.Position).Length).IsLessThan(3e-9);
            var angle = first.DerivativeU.Cross(first.DerivativeV).AngleTo(second.DerivativeU.Cross(second.DerivativeV));
            await Assert.That(Math.Min(angle, Math.PI - angle)).IsLessThan(3e-9);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadCurvedGraphFixture() =>
        SolidCoreReference.ReadObservations("setback_curved_boundary", "TEDTOOLKIT_SETBACK_CURVED_BOUNDARY_REFERENCE");

    [Test]
    [Arguments("d-prism", 0, false)]
    [Arguments("knife-edge", 3, true)]
    [Arguments("sphere", 0, false)]
    [Arguments("countersink", 3, true)]
    public async Task Should_rebuild_a_native_curved_setback_record_in_its_authored_chart(string name, int patch, bool rechart)
    {
        var native = await ReadCurvedGraphFixture();
        var supports = Enumerable.Range(0, 3).Select(i =>
        {
            var row = native[$"{name}-face-{i}"];
            return new SetbackPlaneRecord(Coordinate(row, 1), Coordinate(row, 4))
            {
                Quadric = row[0] == 0 ? null : new(ReadKind(row[0]), Coordinate(row, 7), row[10], row[11], row[12] > 0),
            };
        });
        var rounds = Enumerable.Range(0, 3).Select(i =>
        {
            var settings = native[$"{name}-settings-{i}"];
            return new SetbackRoundRecord(ReadSplineRecord(native[$"{name}-input-{i}"]), settings[0] == 1, settings[1], settings[2] == 1);
        });
        var fill = new SetbackFillRecord([.. supports], [.. rounds], 1, native[$"{name}-tolerance"][0], true, 0);
        var wanted = ReadRound(native[$"{name}-patch-{patch}"]);
        var authored = rechart ? wanted.SwapUV().ReverseV() : wanted;
        var definition = new SetbackCornerDefinitionRecord(fill, patch);
        var record = new SetbackCornerSurfaceRecord(definition, (SplineSurfaceRecord)SurfaceConverter.ToRecord(authored));
        var json = JsonSerializer.Serialize<SurfaceRecord>(record);
        var restored = (SetbackCornerSurface3d)SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
        await Assert.That(restored.EvaluateWithDerivatives(.37, .61)).IsEqualTo(authored.EvaluateWithDerivatives(.37, .61));
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(restored))).IsEqualTo(json);
        var storedQuadric = fill.Planes.Single(support => support.Quadric.HasValue).Quadric!.Value;
        await Assert.That(storedQuadric.MaterialInside).IsEqualTo(name is "d-prism" or "sphere");
        var rebuilt = (SetbackCornerSurface3d)SurfaceConverter.ToKernel(definition);
        await Assert.That(rebuilt.Surface.CertifyCornerNet(wanted, fill.Tolerance)).IsTrue();

        var index = Enumerable.Range(0, fill.Planes.Length).Single(i => fill.Planes[i].Quadric.HasValue);
        var changed = fill.Planes[index] with { Quadric = storedQuadric with { Radius = storedQuadric.Radius + .25 } };
        var wrong = definition with { Fill = fill with { Planes = fill.Planes.SetItem(index, changed) } };
        await Assert.That(() => SurfaceConverter.ToKernel(record with { Definition = wrong })).Throws<ArgumentException>();
        await Assert.That(() => (fill with { Order = 2 }).ValidateStructure()).Throws<ArgumentException>();

        static Coordinate3 Coordinate(double[] row, int start) => new(row[start], row[start + 1], row[start + 2]);
    }

    [Test]
    [Arguments("d-prism")]
    [Arguments("knife-edge")]
    public async Task Should_sew_the_curved_setback_sheet_to_the_retained_native_rounds(string name)
    {
        var native = await ReadCurvedGraphFixture();
        var (faces, rounds) = ReadCurvedGraphInputs(native, name, Transform3d.Identity);
        var tolerance = native[$"{name}-tolerance"][0];
        var definition = new SetbackFillDefinition3d([.. faces], [.. rounds], 1, tolerance, convex: true, containment: 0);
        var sheet = definition.CreatePatchSheet();
        await Assert.That(sheet.IsManifoldSolid).IsFalse();
        await Assert.That(sheet.Faces.Length).IsEqualTo(2 * faces.Length);
        await Assert.That(sheet.Shells.Length).IsEqualTo(1);

        var sides = Array.ConvertAll(rounds, round =>
        {
            var surface = round.Along == SurfaceParameterAxis.U ? round.Surface : round.Surface.SwapUV();
            var domain = surface.ActiveSurfaceBounds;
            var kept = round.CornerAbove ? new ParameterInterval(domain.U.Min, round.End) : new(round.End, domain.U.Max);
            return BrepPrimitives.CreateRectangularSplineSheet(surface.Extract(new(kept, domain.V)), null);
        });
        var sewn = BrepStitcher.IntoShell([sheet, .. sides], tolerance);
        await Assert.That(sewn.StitchedEdgeCount).IsEqualTo(faces.Length);
        await Assert.That(sewn.Body.Shells.Length).IsEqualTo(1);
        await Assert.That(sewn.Body.Faces.Length).IsEqualTo(3 * faces.Length);
        await Assert.That(sewn.Body.IsManifoldSolid).IsFalse();
        var body = sewn.Body;
        for (var i = 0; i < faces.Length; i++)
        {
            var face = body.Faces[i];
            var retained = body.GetLoop(face.Loops[0]).Edges[^1];
            var uses = body.GetRadialEdgeUses(retained.Edge).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses.Any(use => use.Face.Index >= sheet.Faces.Length)).IsTrue();
            var nativePatch = ReadRound(native[$"{name}-patch-{i}"]);
            await Assert.That(face.Surface.Evaluate(0, .5).OffsetFrom(nativePatch.Evaluate(0, .5)).Length).IsLessThan(3e-9);
        }
        await CheckEveryTrimLift(body);
        BrepConverter.ToRecordWithRadialUses(body).ValidateTopology(requireMatchingTrimParameters: true);
    }

    private static SetbackQuadricKind ReadKind(double kind) => kind switch
    {
        1 => SetbackQuadricKind.Cylinder,
        2 => SetbackQuadricKind.Cone,
        3 => SetbackQuadricKind.Sphere,
        _ => throw new InvalidOperationException("Unexpected native support type."),
    };

    private static (SetbackFace[] Faces, SetbackRound[] Rounds) ReadCurvedGraphInputs(
        IReadOnlyDictionary<string, double[]> native, string name, Transform3d placement)
    {
        var faces = new SetbackFace[3];
        var rounds = new SetbackRound[3];
        for (var i = 0; i < faces.Length; i++)
        {
            var row = native[$"{name}-face-{i}"];
            var point = placement.Transform(Vector(row, 1).AsPoint());
            var normal = placement.Transform(Vector(row, 4));
            var axis = placement.Transform(Vector(row, 7));
            var frame = Frame3d.FromPlane(row[0] == 0 ? normal : axis, 0).Translate(point.OffsetFrom(default));
            ISurface3d face = row[0] switch
            {
                0 => new PlanarSurface3d(point, frame.XAxis, frame.YAxis),
                1 => new CylinderSurface3d(frame, row[10]),
                2 => new ConeSurface3d(frame, row[10], Math.Atan(row[11])),
                3 => new SphereSurface3d(frame, row[10]),
                _ => throw new InvalidOperationException("Unexpected native support type."),
            };
            faces[i] = new(face, normal, materialInside: row[12] > 0);
            var settings = native[$"{name}-settings-{i}"];
            rounds[i] = new(ReadRound(native[$"{name}-input-{i}"]).Transform(placement),
                settings[0] == 1 ? SurfaceParameterAxis.U : SurfaceParameterAxis.V, settings[1], settings[2] == 1);
        }
        return (faces, rounds);
    }
}
