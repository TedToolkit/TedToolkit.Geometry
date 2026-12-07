using static TedToolkit.Geometry.Tests.MixedCornerReference;

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class RationalCoonsTests
{
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Should_reconstruct_the_native_mixed_corner(int index)
    {
        var rows = await ReadNative();
        var sides = ReadSides(rows, index);
        for (var side = 0; side < sides.Length; side++)
        {
            var expected = ReadCurve(rows[$"patch-{index}-field-{side}"]);
            for (var j = 0; j <= 32; j++)
            {
                var parameter = j / 32d;
                var native = expected.EvaluateHomogeneous(parameter);
                var actual = sides[side].CrossDerivative.EvaluateHomogeneous(parameter);
                await Assert.That(actual.Numerator.Subtract(native.Numerator).Length).IsLessThan(2e-9);
                await Assert.That(actual.Weight).IsEqualTo(native.Weight).Within(2e-11);
            }
        }
        var patch = CreatePatch(sides);
        await CheckNativePatch(patch, rows[$"patch-{index}-samples"]);

        var knots = index == 0 ? patch.KnotsU.ToArray() : patch.KnotsV.ToArray();
        var interior = knots.Distinct().Where(knot => knot > 0 && knot < 1).ToArray();
        await Assert.That(interior.Length).IsEqualTo(10);
        foreach (var parameter in interior)
        {
            var u = index == 0 ? parameter : .37;
            var v = index == 0 ? .37 : parameter;
            var left = patch.EvaluateWithDerivatives(u, v, SplineKnotSide.Left, SplineKnotSide.Left);
            var right = patch.EvaluateWithDerivatives(u, v, SplineKnotSide.Right, SplineKnotSide.Right);
            await Assert.That(left.Point.OffsetFrom(right.Point).Length).IsLessThan(2e-10);
            await Assert.That(left.DerivativeU.Subtract(right.DerivativeU).Length).IsLessThan(5e-7);
            await Assert.That(left.DerivativeV.Subtract(right.DerivativeV).Length).IsLessThan(5e-7);
        }
    }

    [Test]
    public async Task Should_solve_the_mixed_jets_and_rebuild_both_native_patches()
    {
        var rows = await ReadNative();
        var sides = new MixedCornerSide[8];
        for (var i = 0; i < sides.Length; i++)
        {
            var name = $"patch-{i / 4}";
            var index = i % 4;
            var tangent = rows[$"{name}-tangent-{index}"];
            sides[i] = new(ReadCurve(rows[$"{name}-side-{index}"]),
                i is 2 or 4 ? null : ReadCurve(rows[$"{name}-direction-{index}"]),
                tangent.Length == 1 ? null : ReadCurve(tangent));
        }
        var convex = sides[0].Boundary.EvaluateJet(0);
        var concave = sides[6].Boundary.EvaluateJet(0);
        var vertex = new Point3d(40, 0, 10);
        var normal = new Vector3d(0, 0, 1);
        var edge = new Vector3d(1, 0, 0);
        await Assert.That(MixedRoundCorner.TryCreateInflectionConic(convex.Position, vertex, normal, edge,
            convex, concave, chamfer: false, out var conic)).IsTrue();
        var (planar, seam) = MixedRoundCorner.CreateSharedRibbonDirections(conic!, normal, edge, new(0, 0, -1),
            normal, concave.FirstDerivative);
        var (a0, aRate, _) = planar.EvaluateHomogeneousJet(0);
        var (_, bStartRate, _) = seam.EvaluateHomogeneousJet(0);
        var (b1, bEndRate, _) = seam.EvaluateHomogeneousJet(1);
        var ends = rows["patch-0-shared-ends"];
        await CheckDirection(a0, 0);
        await CheckDirection(aRate, 4);
        await CheckDirection(bStartRate, 8);
        await CheckDirection(b1, 12);
        await CheckDirection(bEndRate, 16);

        var scale = 1 + convex.Position.MaximumMagnitude + vertex.OffsetFrom(convex.Position).Length;
        await Assert.That(MixedRoundCorner.TrySolveRibbons(sides, planar, seam, scale, out var ribbons, out var seamRate)).IsTrue();
        var nativeDirection = ReadCurve(rows["patch-0-direction-2"]).EvaluateHomogeneous(1).Numerator;
        await Assert.That(seamRate).IsEqualTo(nativeDirection.Dot(b1.Numerator) / b1.Numerator.LengthSquared).Within(2e-8);
        var boundaries = new HomogeneousCoonsBoundary[8];
        for (var i = 0; i < ribbons!.Length; i++)
        {
            var name = $"patch-{i / 4}";
            var index = i % 4;
            var expected = rows[$"{name}-frame-{index}"];
            var ribbon = ribbons[i];
            await CheckFrame(ribbon.Start.Coefficients, 0);
            await CheckFrame(ribbon.Start.Derivatives, 3);
            await CheckFrame(ribbon.End.Coefficients, 6);
            await CheckFrame(ribbon.End.Derivatives, 9);
            boundaries[i] = ribbon.CreateCoonsBoundary();

            async Task CheckFrame(Vector3d actual, int offset)
            {
                var native = Vector(expected, offset);
                await Assert.That(actual.Subtract(native).Length).IsLessThan(5e-8 * (1 + native.Length));
            }
        }
        await CheckNativePatch(CreatePatch(boundaries[..4]), rows["patch-0-samples"]);
        await CheckNativePatch(CreatePatch(boundaries[4..]), rows["patch-1-samples"]);

        var convexRound = ReadRound(rows["round-0-net"]);
        var concaveRound = ReadRound(rows["round-1-net"]);
        var seamVector = new Vector3d(0, 0, -1);
        await Assert.That(MixedRoundCorner.TryLocateRails(convexRound, concaveRound, new(vertex, normal), vertex,
            seamVector, NativeRailSeed(), 1e-9, out var placement)).IsTrue();
        var convexRail = MixedRoundCorner.CreateWallRail(convexRound, placement.Convex);
        var concaveRail = MixedRoundCorner.CreateWallRail(concaveRound, placement.Concave);
        var support = new MixedCornerSupportFrame(vertex, normal, edge, seamVector, new(40, 8, 10), new(0, -1, 0), new(0, -1, 0));
        await Assert.That(MixedRoundCorner.TryCreateRoundRibbons(
            new(sides[0].Boundary, sides[0].AlternateTangent!, convexRail),
            new(sides[6].Boundary, sides[6].AlternateTangent!, concaveRail),
            support, out var reconstructed, out var reconstructedRate)).IsTrue();
        await Assert.That(reconstructedRate).IsEqualTo(seamRate).Within(2e-8);
        var rebuilt = reconstructed!.Select(ribbon => ribbon.CreateCoonsBoundary()).ToArray();
        await CheckNativePatch(CreatePatch(rebuilt[..4]), rows["patch-0-samples"]);
        await CheckNativePatch(CreatePatch(rebuilt[4..]), rows["patch-1-samples"]);

        // Erase one side's transverse direction so its adjacent tangent cannot be reproduced.
        sides[3] = sides[3] with { Direction = new HomogeneousBSplineCurve(0, [default], [0, 1]) };
        await Assert.That(MixedRoundCorner.TrySolveRibbons(sides, planar, seam, scale, out _, out _)).IsFalse();

        async Task CheckDirection(HomogeneousPoint3d actual, int offset)
        {
            await Assert.That(actual.Numerator.Subtract(Vector(ends, offset)).Length).IsLessThan(2e-10);
            await Assert.That(actual.Weight).IsEqualTo(ends[offset + 3]).Within(1e-13);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_build_oriented_mixed_patches_from_the_original_rounds(bool relocated)
    {
        var rows = await ReadNative();
        var move = relocated ? Transform3d.Identity.Rotate(new(1, 2, -1), .61).Translate(new(90, -116, 82)) : Transform3d.Identity;
        var convex = ReadRound(rows["round-0-net"]).Transform(move);
        var concave = ReadRound(rows["round-1-net"]).Transform(move);
        if (relocated)
            concave = concave.ReverseV();
        var vertex = move.Transform(new Point3d(40, 0, 10));
        var normal = move.Transform(new Vector3d(0, 0, 1));
        var wall = move.Transform(new Vector3d(0, -1, 0));
        var support = new MixedCornerSupportFrame(vertex, normal, move.Transform(new Vector3d(1, 0, 0)), normal.Scale(-1),
            move.Transform(new Point3d(40, 8, 10)), wall, wall);
        await Assert.That(MixedRoundCorner.TryCreateMixedPatches(convex, concave, support, move.Transform(NativeRailSeed()),
            1e-7, out var patches, out _)).IsTrue();
        var (lower, upper) = (patches![0], patches[1]);
        var (_, u, v) = lower.Surface.EvaluateWithDerivatives(0, 0);
        await Assert.That(u.Cross(v).Dot(normal)).IsGreaterThan(0);
        (_, u, v) = upper.Surface.EvaluateWithDerivatives(0, 0);
        await Assert.That(u.Cross(v).Dot(normal)).IsGreaterThan(0);

        var nativeConic = ReadCurve(rows["patch-0-side-2"]);
        var nativeTolerance = rows["round-0-corner-tolerance"][0];
        for (var i = 0; i <= 16; i++)
        {
            var t = i / 16d;
            var (a, au, av) = lower.Transposed ? lower.Surface.EvaluateWithDerivatives(t, 0) : lower.Surface.EvaluateWithDerivatives(0, t);
            var (b, bu, bv) = upper.Transposed ? upper.Surface.EvaluateWithDerivatives(0, t) : upper.Surface.EvaluateWithDerivatives(t, 0);
            await Assert.That(a.OffsetFrom(b).Length).IsLessThan(2e-10);
            await Assert.That(Math.Abs(a.OffsetFrom(vertex).Dot(normal))).IsLessThan(2e-10);
            await Assert.That(a.OffsetFrom(move.Transform(nativeConic.Evaluate(t))).Length).IsLessThan(nativeTolerance);
            await CheckTangentPlanes(au, av, bu, bv);
            await CheckRoundBoundary(lower, convex, t, alongU: true);
            await CheckRoundBoundary(upper, concave, t, alongU: false);
        }

        static async Task CheckRoundBoundary(MixedCornerSurface3d patch, BSplineSurface round, double t, bool alongU)
        {
            var (a, au, av) = alongU != patch.Transposed ? patch.Surface.EvaluateWithDerivatives(t, 0) :
                patch.Surface.EvaluateWithDerivatives(0, t);
            var uv = patch.RoundParameters.Evaluate(t);
            var (b, bu, bv) = round.EvaluateWithDerivatives(uv.X, uv.Y);
            await Assert.That(a.OffsetFrom(b).Length).IsLessThan(2e-10);
            await CheckTangentPlanes(au, av, bu, bv);
        }

        static async Task CheckTangentPlanes(Vector3d au, Vector3d av, Vector3d bu, Vector3d bv)
        {
            var ca = au.Cross(av);
            var cb = bu.Cross(bv);
            await Assert.That(ca.Divide(ca.Length).Cross(cb.Divide(cb.Length)).Length).IsLessThan(1e-7);
        }
    }

    private static async Task CheckNativePatch(BSplineSurface patch, double[] samples)
    {
        await Assert.That(samples.Length).IsEqualTo(81 * 11);
        for (var i = 0; i < samples.Length; i += 11)
        {
            var (point, du, dv) = patch.EvaluateWithDerivatives(samples[i], samples[i + 1]);
            var expectedPoint = new Point3d(samples[i + 2], samples[i + 3], samples[i + 4]);
            var expectedU = Vector(samples, i + 5);
            var expectedV = Vector(samples, i + 8);
            await Assert.That(point.OffsetFrom(expectedPoint).Length).IsLessThan(2e-10);
            await Assert.That(du.Subtract(expectedU).Length).IsLessThan(5e-8);
            await Assert.That(dv.Subtract(expectedV).Length).IsLessThan(5e-8);
        }
    }

    [Test]
    public async Task Should_follow_the_shared_conic_with_matching_tangent_planes()
    {
        var rows = await ReadNative();
        var lowerSides = ReadSides(rows, 0);
        var lower = CreatePatch(lowerSides);
        var upper = CreatePatch(ReadSides(rows, 1));
        for (var i = 1; i < 16; i++)
        {
            var t = i / 16d;
            var conic = lowerSides[2].Curve.Evaluate(t);
            var a = lower.EvaluateWithDerivatives(0, t);
            var b = upper.EvaluateWithDerivatives(t, 0);
            await Assert.That(a.Point.OffsetFrom(conic).Length).IsLessThan(2e-10);
            await Assert.That(b.Point.OffsetFrom(conic).Length).IsLessThan(2e-10);
            var normalA = a.DerivativeU.Cross(a.DerivativeV);
            var normalB = b.DerivativeU.Cross(b.DerivativeV);
            await Assert.That(normalA.Length).IsGreaterThan(0);
            await Assert.That(normalB.Length).IsGreaterThan(0);
            await Assert.That(normalA.Divide(normalA.Length).Cross(normalB.Divide(normalB.Length)).Length).IsLessThan(1e-7);
        }
    }

    [Test]
    public async Task Should_construct_the_native_inflection_conic_from_the_trim_jets()
    {
        var rows = await ReadNative();
        var convex = ReadCurve(rows["patch-0-side-0"]).EvaluateJet(0);
        var concave = ReadCurve(rows["patch-1-side-2"]).EvaluateJet(0);
        var expected = ReadCurve(rows["patch-0-side-2"]);
        var vertex = new Point3d(40, 0, 10);
        var normal = new Vector3d(0, 0, 1);
        await Assert.That(MixedRoundCorner.TryCreateInflectionConic(convex.Position, vertex, normal, new(1, 0, 0),
            convex, concave, chamfer: false, out var conic)).IsTrue();
        for (var i = 0; i <= 16; i++)
        {
            var t = i / 16d;
            var sample = conic!.EvaluateWithDerivative(t);
            var native = expected.EvaluateWithDerivative(t);
            await Assert.That(sample.Point.OffsetFrom(native.Point).Length).IsLessThan(2e-10);
            await Assert.That(sample.Derivative.Subtract(native.Derivative).Length).IsLessThan(3e-9);
            await Assert.That(sample.Point.Z).IsEqualTo(10).Within(1e-12);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_locate_the_native_rail_crossing_and_trim_vertices(bool relocated)
    {
        var rows = await ReadNative();
        var transform = relocated ? Transform3d.Identity.Rotate(new(1, 2, -1), .61).Translate(new(90, -116, 82)) : Transform3d.Identity;
        var convex = ReadRound(rows["round-0-net"]).Transform(transform);
        var concave = ReadRound(rows["round-1-net"]).Transform(transform);
        if (relocated)
            concave = concave.ReverseV();

        var vertex = new Point3d(40, 0, 10);
        var p = transform.Transform(vertex);
        var plane = new Plane3d(p, transform.Transform(new Vector3d(0, 0, 1)));
        var seam = transform.Transform(new Vector3d(0, 0, -1));
        // As in SolidCore, start at the midpoint of the two source edges' points two radii away from V.
        var seed = transform.Transform(NativeRailSeed());
        await Assert.That(MixedRoundCorner.TryLocateRails(convex, concave, plane, p, seam, seed, 1e-9, out var corner)).IsTrue();

        await CheckPlacement(corner.Convex, convex, 0, 0, 1, 1, false);
        await CheckPlacement(corner.Concave, concave, 1, 2, 3, 1, relocated);
        await Assert.That(corner.Convex.Crossing.Point.OffsetFrom(corner.Concave.Crossing.Point).Length).IsLessThan(2e-9);
        await Assert.That(corner.Convex.SeamEnd.Point.OffsetFrom(p).Dot(seam)).IsGreaterThan(0);
        await Assert.That(corner.Concave.SeamEnd.Point.OffsetFrom(p).Dot(seam)).IsLessThan(0);
        await Assert.That(MixedRoundCorner.TryLocateRails(convex, concave, plane, p, seam.Scale(-1), seed, 1e-9, out _)).IsFalse();

        async Task CheckPlacement(MixedRoundRailPlacement actual, BSplineSurface round, int patch, int trim, int wallSide,
            double wallEnd, bool flipped)
        {
            var trimCurve = ReadCurve(rows[$"patch-{patch}-side-{trim}"]);
            var nativeTrim = ReadCurve(rows[$"round-{patch}-trim"]);
            var startUV = nativeTrim.Evaluate(0);
            var endUV = nativeTrim.Evaluate(1);
            var end = ReadCurve(rows[$"patch-{patch}-side-{wallSide}"]).Evaluate(wallEnd);
            await Assert.That(actual.PlaneV).IsEqualTo(flipped ? 1 - startUV.Y : startUV.Y).Within(2e-9);
            await Assert.That(actual.WallV).IsEqualTo(flipped ? 1 - endUV.Y : endUV.Y).Within(2e-9);
            await Assert.That(actual.Crossing.U).IsEqualTo(startUV.X).Within(2e-9);
            await Assert.That(actual.TrimEnd.U).IsEqualTo(endUV.X).Within(2e-9);
            await Assert.That(actual.Crossing.Point.OffsetFrom(transform.Transform(trimCurve.Evaluate(0))).Length).IsLessThan(2e-9);
            await Assert.That(actual.TrimEnd.Point.OffsetFrom(transform.Transform(trimCurve.Evaluate(1))).Length).IsLessThan(2e-9);
            await Assert.That(actual.SeamEnd.Point.OffsetFrom(transform.Transform(end)).Length).IsLessThan(2e-9);
            await Assert.That(round.Evaluate(actual.SeamEnd.U, actual.WallV).OffsetFrom(actual.SeamEnd.Point).Length).IsLessThan(2e-9);
        }
    }

    [Test]
    [Arguments(0, false)]
    [Arguments(1, false)]
    [Arguments(0, true)]
    [Arguments(1, true)]
    public async Task Should_trace_and_certify_the_native_round_trim(int index, bool relocated)
    {
        const double tolerance = 1e-7;
        var rows = await ReadNative();
        var transform = relocated ? Transform3d.Identity.Rotate(new(1, 2, -1), .61).Translate(new(90, -116, 82)) : Transform3d.Identity;
        var convex = ReadRound(rows["round-0-net"]).Transform(transform);
        var concave = ReadRound(rows["round-1-net"]).Transform(transform);
        if (relocated)
            concave = concave.ReverseV();
        var vertex = transform.Transform(new Point3d(40, 0, 10));
        var plane = new Plane3d(vertex, transform.Transform(new Vector3d(0, 0, 1)));
        var seam = transform.Transform(new Vector3d(0, 0, -1));
        await Assert.That(MixedRoundCorner.TryLocateRails(convex, concave, plane, vertex, seam,
            transform.Transform(NativeRailSeed()), tolerance / 32, out var placement)).IsTrue();

        var (round, other, rail, opposite) = index == 0 ? (convex, concave, placement.Convex, placement.Concave) :
            (concave, convex, placement.Concave, placement.Convex);
        await Assert.That(MixedRoundCorner.TryCreateTrim(round, other, plane, vertex, rail, opposite,
            tolerance, out var trim)).IsTrue();
        var section = trim!.Section;
        var native = ReadCurve(rows[$"round-{index}-trim"]);
        var nativeTolerance = rows[$"round-{index}-corner-tolerance"][0];
        var reversed = rail.PlaneV > rail.WallV;
        await Assert.That(section.FirstLiftDeviationBound).IsLessThanOrEqualTo(tolerance);
        await Assert.That(section.SecondLiftDeviationBound).IsLessThanOrEqualTo(tolerance);
        await Assert.That(section.FirstParameters.Evaluate(0)).IsEqualTo(new Point3d(rail.Crossing.U, rail.PlaneV, 0));
        await Assert.That(section.FirstParameters.Evaluate(1)).IsEqualTo(new Point3d(rail.TrimEnd.U, rail.WallV, 0));

        for (var i = 0; i <= 32; i++)
        {
            var expected = native.Evaluate(i / 32d);
            var v = reversed ? 1 - expected.Y : expected.Y;
            var t = AtV(v);
            var point = section.Curve.Evaluate(t);
            var a = section.FirstParameters.Evaluate(t);
            var b = section.SecondParameters.Evaluate(t);
            await Assert.That(point.OffsetFrom(round.Evaluate(expected.X, v)).Length).IsLessThan(nativeTolerance);
            await Assert.That(point.OffsetFrom(round.Evaluate(a.X, a.Y)).Length).IsLessThan(section.FirstLiftDeviationBound + 1e-12);
            await Assert.That(point.OffsetFrom(trim.Wall.Evaluate(b.X, b.Y)).Length).IsLessThan(section.SecondLiftDeviationBound + 1e-12);
            await CheckComposedTrim(round, trim.Boundary, trim.CrossDerivative, t, a, 1);
            await Assert.That(transform.TryInverseTransform(point, out var local)).IsTrue();
            var wallError = index == 0 ? Math.Abs(double.Hypot(local.X - 40, local.Y - 8) - 10) : Math.Abs(local.Y - 2);
            await Assert.That(wallError).IsLessThan(tolerance);
        }

        var (alignedBoundary, alignedUv, alignedField) = trim.AlignBoundary();
        await Assert.That(alignedBoundary.Degree).IsEqualTo(alignedField.Degree);
        var unitBoundary = alignedBoundary.NormalizeEndpointWeights();
        await Assert.That(unitBoundary.EvaluateHomogeneous(0).Weight).IsEqualTo(1).Within(2e-14);
        await Assert.That(unitBoundary.EvaluateHomogeneous(1).Weight).IsEqualTo(1).Within(2e-14);
        for (var i = 0; i <= 32; i++)
        {
            var t = i / 32d;
            await CheckComposedTrim(round, alignedBoundary, alignedField, t, alignedUv.Evaluate(t), 1);
            await Assert.That(unitBoundary.Evaluate(t).OffsetFrom(alignedBoundary.Evaluate(t)).Length).IsLessThan(2e-11);
        }

        double AtV(double v)
        {
            var lo = 0d;
            var hi = 1d;
            for (var i = 0; i < 46; i++)
            {
                var t = double.Lerp(lo, hi, .5);
                if ((section.FirstParameters.Evaluate(t).Y < v) != reversed)
                    lo = t;
                else
                    hi = t;
            }
            return double.Lerp(lo, hi, .5);
        }
    }

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Should_compose_the_native_boundary_and_its_homogeneous_cross_partial(int index)
    {
        var rows = await ReadNative();
        var round = ReadRound(rows[$"round-{index}-net"]);
        var nativeParameters = ReadCurve(rows[$"round-{index}-trim"]);
        await Assert.That(nativeParameters.TryToBSplineCurve(out var path)).IsTrue();
        var (boundary, field) = round.ComposeHomogeneousTrim(path!);
        await Assert.That(boundary.Degree).IsEqualTo(path!.Degree * (round.DegreeU + round.DegreeV));
        await Assert.That(field.Degree).IsEqualTo(boundary.Degree - path.Degree);
        var samples = rows[$"round-{index}-homogeneous-jets"];
        var normalized = boundary.NormalizeEndpointWeights();
        var weights = rows[$"round-{index}-unit-image"];
        await Assert.That(normalized.Degree).IsEqualTo((int)weights[0]);
        await Assert.That(normalized.EvaluateHomogeneous(0).Weight).IsEqualTo(1).Within(2e-14);
        await Assert.That(normalized.EvaluateHomogeneous(1).Weight).IsEqualTo(1).Within(2e-14);
        for (var i = 0; i <= 64; i++)
        {
            var t = i / 64d;
            await AssertHomogeneous(boundary.EvaluateHomogeneous(t), 8 * i);
            await AssertHomogeneous(field.EvaluateHomogeneous(t), 8 * i + 4);
            await CheckComposedTrim(round, boundary, field, t, path.Evaluate(t), nativeParameters.EvaluateHomogeneous(t).Weight);
            var value = normalized.EvaluateHomogeneous(t);
            var offset = 1 + 4 * i;
            var native = Vector(weights, offset);
            await Assert.That(value.Numerator.Subtract(native).Length).IsLessThan(2e-10 * (1 + native.Length));
            await Assert.That(value.Weight).IsEqualTo(weights[offset + 3]).Within(2e-11);
            await Assert.That(normalized.Evaluate(t).OffsetFrom(boundary.Evaluate(t)).Length).IsLessThan(2e-11);
        }

        async Task AssertHomogeneous(HomogeneousPoint3d value, int offset)
        {
            var expected = Vector(samples, offset);
            await Assert.That(value.Numerator.Subtract(expected).Length).IsLessThan(2e-10 * (1 + expected.Length));
            await Assert.That(value.Weight).IsEqualTo(samples[offset + 3]).Within(2e-11 * (1 + Math.Abs(samples[offset + 3])));
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_both_limits_where_a_trim_crosses_a_partials_break_twice(bool rational)
    {
        var surface = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, .5, 0), new(0, 1, 2), new(1, 0, 0), new(1, .5, 0), new(1, 1, 2)],
            [0, 0, 1, 1], [0, 0, .5, 1, 1], [1, 2, 1, 1, 2, 1]);
        var path = new BSplineCurve(2, [new(.2, 0, 0), new(.5, 1.2, 0), new(.8, 0, 0)],
            [0, 0, 0, 1, 1, 1], rational ? [1, 2, 1] : []);
        var (boundary, field) = surface.ComposeHomogeneousTrim(path);
        var breaks = field.Knots.ToArray().Distinct().Where(knot => knot is > 0 and < 1).ToArray();
        await Assert.That(breaks.Length).IsEqualTo(2);
        foreach (var knot in breaks)
        {
            var left = field.EvaluateHomogeneous(knot, SplineKnotSide.Left);
            var right = field.EvaluateHomogeneous(knot, SplineKnotSide.Right);
            await Assert.That(Math.Abs(left.Numerator.Z - right.Numerator.Z)).IsGreaterThan(1);
            await Assert.That(boundary.Evaluate(knot, SplineKnotSide.Left).OffsetFrom(boundary.Evaluate(knot)).Length).IsLessThan(1e-11);
        }
        for (var i = 0; i <= 32; i++)
        {
            var t = i / 32d;
            var w = rational ? 1 + 2 * t * (1 - t) : 1;
            await CheckComposedTrim(surface, boundary, field, t, path.Evaluate(t), w);
        }

        var outside = new BSplineCurve(2, [new(.2, 0, 0), new(.5, 3, 0), new(.8, 0, 0)],
            [0, 0, 0, 1, 1, 1], rational ? [1, 2, 1] : []);
        await Assert.That(() => surface.ComposeHomogeneousTrim(outside)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_align_homogeneous_joins_and_apply_the_same_map_to_companions()
    {
        var rows = await ReadNative();
        var guide = ReadCurve(rows["alignment-input-guide"]);
        var uv = ReadCurve(rows["alignment-input-uv"]);
        var field = ReadCurve(rows["alignment-input-field"]);
        var aligned = guide.AlignContinuity([uv, field]);
        await Compare(aligned[0], "guide");
        await Compare(aligned[1], "uv");
        await Compare(aligned[2], "field");

        var knot = aligned[0].Knots[aligned[0].Degree + 1];
        await Assert.That(knot).IsGreaterThan(.3);
        var (left, right) = (aligned[0].EvaluateWithDerivative(knot, SplineKnotSide.Left), aligned[0].EvaluateWithDerivative(knot));
        await Assert.That(left.Point.OffsetFrom(right.Point).Length).IsLessThan(1e-12);
        await Assert.That(left.Derivative.Subtract(right.Derivative).Length).IsLessThan(1e-12);
        await Assert.That(aligned[2].EvaluateHomogeneous(1).Weight).IsLessThan(0);

        async Task Compare(HomogeneousBSplineCurve actual, string kind)
        {
            var native = ReadCurve(rows[$"alignment-output-{kind}"]);
            await Assert.That(actual.Knots[actual.Degree + 1]).IsEqualTo(native.Knots[native.Degree + 1]).Within(1e-12);
            for (var i = 0; i <= 32; i++)
            {
                var parameter = i / 32d;
                var a = actual.EvaluateHomogeneous(parameter);
                var b = native.EvaluateHomogeneous(parameter);
                await Assert.That(a.Numerator.Subtract(b.Numerator).Length).IsLessThan(1e-12);
                await Assert.That(a.Weight).IsEqualTo(b.Weight).Within(1e-12);
            }
        }
    }

    [Test]
    public async Task Should_remove_endpoint_weight_rates_with_the_native_cubic_factor()
    {
        var rows = await ReadNative();
        var guide = ReadCurve(rows["alignment-output-guide"]);
        var expected = ReadCurve(rows["alignment-unit-guide"]);
        var normalized = guide.NormalizeEndpointWeights();
        await Assert.That(normalized.Degree).IsEqualTo(expected.Degree).And.IsEqualTo(guide.Degree + 3);
        await Assert.That(normalized.ControlPoints[0].Weight).IsEqualTo(1).Within(2e-15);
        await Assert.That(normalized.ControlPoints[^1].Weight).IsEqualTo(1).Within(2e-15);
        await Assert.That(normalized.ControlPoints[1].Weight).IsEqualTo(normalized.ControlPoints[0].Weight).Within(2e-15);
        await Assert.That(normalized.ControlPoints[^2].Weight).IsEqualTo(normalized.ControlPoints[^1].Weight).Within(2e-15);
        for (var i = 0; i <= 32; i++)
        {
            var t = i / 32d;
            var a = normalized.EvaluateHomogeneous(t);
            var b = expected.EvaluateHomogeneous(t);
            var original = guide.EvaluateWithDerivative(t);
            var result = normalized.EvaluateWithDerivative(t);
            await Assert.That(a.Numerator.Subtract(b.Numerator).Length).IsLessThan(1e-12);
            await Assert.That(a.Weight).IsEqualTo(b.Weight).Within(1e-12);
            await Assert.That(result.Point.OffsetFrom(original.Point).Length).IsLessThan(1e-12);
            await Assert.That(result.Derivative.Subtract(original.Derivative).Length).IsLessThan(1e-11);
        }
        await Assert.That(ReferenceEquals(normalized, normalized.NormalizeEndpointWeights())).IsTrue();
    }

    private static async Task CheckComposedTrim(BSplineSurface round, HomogeneousBSplineCurve boundary,
        HomogeneousBSplineCurve field, double t, Point3d uv, double pathWeight)
    {
        var (point, _, dv) = round.EvaluateWithDerivatives(uv.X, uv.Y);
        var composed = boundary.Evaluate(t);
        var h = boundary.EvaluateHomogeneous(t);
        var d = field.EvaluateHomogeneous(t);
        var partial = d.Numerator.Subtract(composed.OffsetFrom(default).Scale(d.Weight)).Scale(pathWeight / h.Weight);
        await Assert.That(composed.OffsetFrom(point).Length).IsLessThan(3e-11);
        await Assert.That(partial.Subtract(dv).Length).IsLessThan(4e-10);
    }

    [Test]
    public async Task Should_use_the_chamfer_bisector_when_the_round_has_no_asymptotic_direction()
    {
        var convex = new CurveDerivatives3d(default, new(0, 1, 0), new(0, 0, 1));
        var concave = new CurveDerivatives3d(default, new(1, 1, 0), new(0, 0, 1));
        var normal = new Vector3d(0, 0, 1);
        var along = new Vector3d(1, 0, 0);
        var vertex = new Point3d(1, 1, 0);
        await Assert.That(MixedRoundCorner.TryCreateInflectionConic(default, vertex, normal, along,
            convex, concave, chamfer: false, out _)).IsFalse();
        await Assert.That(MixedRoundCorner.TryCreateInflectionConic(default, vertex, normal, along,
            convex, concave, chamfer: true, out var conic)).IsTrue();
        var start = conic!.EvaluateWithDerivative(0).Derivative;
        var end = conic.EvaluateWithDerivative(1).Derivative;
        await Assert.That(Math.Atan2(start.Y, start.X)).IsEqualTo(3 * Math.PI / 8).Within(1e-12);
        await Assert.That(end.Cross(along).Length).IsLessThan(1e-12);
        await Assert.That(end.Dot(along)).IsGreaterThan(0);
    }

    [Test]
    [Arguments(1d)]
    [Arguments(-1d)]
    public async Task Should_handle_constant_transverse_fields_and_require_positive_weights(double weight)
    {
        HomogeneousBSplineCurve Line(double x0, double y0, double x1, double y1) =>
            new(1, [new(new(x0 * weight, y0 * weight, 0), weight), new(new(x1 * weight, y1 * weight, 0), weight)], [0, 0, 1, 1]);
        HomogeneousBSplineCurve Field(double x, double y) => new(0, [new(new(x * weight, y * weight, 0), 0)], [0, 1]);
        HomogeneousCoonsBoundary[] sides =
        [
            new(Line(0, 0, 1, 0), Field(0, 1)), new(Line(0, 1, 1, 1), Field(0, 1)),
            new(Line(0, 0, 0, 1), Field(1, 0)), new(Line(1, 0, 1, 1), Field(1, 0)),
        ];
        if (weight < 0)
        {
            await Assert.That(() => CreatePatch(sides)).Throws<ArithmeticException>();
            return;
        }
        var (point, du, dv) = CreatePatch(sides).EvaluateWithDerivatives(.19, .73);
        await Assert.That(point.OffsetFrom(new(.19, .73, 0)).Length).IsLessThan(1e-14);
        await Assert.That(du.Subtract(new(1, 0, 0)).Length).IsLessThan(1e-14);
        await Assert.That(dv.Subtract(new(0, 1, 0)).Length).IsLessThan(1e-14);
    }

    [Test]
    public async Task Should_reject_a_jump_in_the_computed_transverse_field()
    {
        var curve = new HomogeneousBSplineCurve(1,
            [new(new(0, 0, 0), 1), new(new(1, 0, 0), 1), new(new(1, 2, 0), 1)], [0, 0, .5, 1, 1]);
        var field = new HomogeneousBSplineCurve(0, [new(new(0, 0, 1), 0)], [0, 1]);
        var end = new CoonsRibbonEndpoint(new(0, 1, 0), default);
        await Assert.That(() => HomogeneousCoonsBoundary.FromHermiteRibbon(curve, field, end, end)).Throws<ArgumentException>();
        var withAlternate = HomogeneousCoonsBoundary.FromHermiteRibbon(curve, field, end, end, field);
        await Assert.That(withAlternate.CrossDerivative.EvaluateHomogeneous(.5)).IsEqualTo(new HomogeneousPoint3d(new(0, 0, 1), 0));
    }

    private static HomogeneousCoonsBoundary[] ReadSides(IReadOnlyDictionary<string, double[]> rows, int patch)
    {
        var result = new HomogeneousCoonsBoundary[4];
        for (var i = 0; i < result.Length; i++)
        {
            var tangent = rows[$"patch-{patch}-tangent-{i}"];
            var frame = rows[$"patch-{patch}-frame-{i}"];
            result[i] = HomogeneousCoonsBoundary.FromHermiteRibbon(ReadCurve(rows[$"patch-{patch}-side-{i}"]),
                ReadCurve(rows[$"patch-{patch}-direction-{i}"]), new(Vector(frame, 0), Vector(frame, 3)),
                new(Vector(frame, 6), Vector(frame, 9)), tangent.Length == 1 ? null : ReadCurve(tangent));
        }
        return result;
    }

    private static Vector3d Vector(double[] row, int index) => new(row[index], row[index + 1], row[index + 2]);

    private static BSplineSurface CreatePatch(HomogeneousCoonsBoundary[] sides) =>
        BSplineSurface.CreateRationalCoonsPatch(sides[0], sides[1], sides[2], sides[3]);
}
