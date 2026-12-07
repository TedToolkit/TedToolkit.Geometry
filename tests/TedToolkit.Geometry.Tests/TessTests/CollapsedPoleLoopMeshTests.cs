using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class CollapsedPoleLoopMeshTests
{
    private static readonly BrepMeshSpecification Specification = new(.05, maximumSideLength: 3, minimumAngleRadians: 20 * Math.PI / 180);

    /// <summary>Checks that an outward winding at an exact pole preserves the full ordered mesh, including a disjoint box.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_omit_a_collapsed_pole_loop_when_the_active_patch_is_on_its_right(bool north)
    {
        var source = SphereAndBox();
        var trimmed = AddPoleLoop(source, north, increasing: north, 45);
        trimmed.ValidateTopology(requireMatchingTrimParameters: true);

        var expected = Mesh(source);
        var actual = Mesh(trimmed);

        await AssertSameOrderedMesh(expected, actual);
    }

    /// <summary>Checks omission at either U boundary of a V-periodic chart transposed from the sphere.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_omit_a_collapsed_pole_loop_on_either_u_boundary_when_v_is_periodic(bool north)
    {
        var source = TransposeSphereChart(SphereAndBox());
        var chart = new PeriodicSplineSurface3d(BrepConverter.ToKernel(source).GetFace(new(0)).Surface);
        await Assert.That(chart.IsPeriodicU).IsFalse();
        await Assert.That(chart.IsPeriodicV).IsTrue();
        var trimmed = AddPoleLoop(source, north, increasing: !north, 45, alongU: false);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        trimmed.ValidateTopology(requireMatchingTrimParameters: true);

        var expected = Mesh(source);
        var actual = Mesh(trimmed);

        await Assert.That(SignedSphereVolume(expected)).IsGreaterThan(0);
        await AssertSameOrderedMesh(expected, actual);
    }

    /// <summary>Checks that reversing the material face use leaves the redundant loop's natural UV direction unchanged.</summary>
    [Test]
    public async Task Should_omit_the_same_pole_loop_when_only_the_material_face_use_is_reversed()
    {
        var source = SphereAndBox();
        var trimmed = AddPoleLoop(source, north: true, increasing: true, 45);
        var reversed = ReverseSphereUses(source);
        var reversedWithLoop = ReverseSphereUses(trimmed);
        reversed.ValidateTopology(requireMatchingTrimParameters: true);
        reversedWithLoop.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(reversedWithLoop.Loops.SequenceEqual(trimmed.Loops)).IsTrue();

        var expected = Mesh(reversed);
        var actual = Mesh(reversedWithLoop);

        await Assert.That(SignedSphereVolume(expected)).IsLessThan(0);
        await AssertSameOrderedMesh(expected, actual);
    }

    /// <summary>Checks that reversing the same loop still refuses the opposite material side on either parameter boundary.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_refuse_a_collapsed_pole_loop_when_the_active_patch_is_on_its_left(bool north)
    {
        var reversed = AddPoleLoop(SphereAndBox(), north, increasing: !north, 45);
        reversed.ValidateTopology(requireMatchingTrimParameters: true);

        Func<BrepMesh> build = () => Mesh(reversed);
        await Assert.That(build).Throws<NotSupportedException>().WithMessageMatching("*face 0*active patch on its left*");
    }

    /// <summary>Checks that an active-domain mismatch, fractional turn, and multiple turns do not gain the collapse exception.</summary>
    [Test]
    [Arguments(.5, true)]
    [Arguments(2d, true)]
    [Arguments(1d, false)]
    public async Task Should_keep_the_ordinary_refusal_when_a_singular_trim_is_not_one_active_pole_turn(double turns, bool onPole)
    {
        var unsupported = AddPoleLoop(SphereAndBox(), north: true, increasing: true, 1, turns, onPole);
        unsupported.ValidateTopology(requireMatchingTrimParameters: true);

        Func<BrepMesh> build = () => Mesh(unsupported);
        await Assert.That(build).Throws<NotSupportedException>().WithMessageMatching("*face 0*fewer than three samples*");
    }

    private static BrepRecord SphereAndBox() => BrepConverter.ToRecord(BrepStitcher.Compose([
        BrepPrimitives.CreateSphere(Frame3d.Identity, 10),
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(40, 0, 0)), 3, 2, 1),
    ]));

    private static BrepRecord AddPoleLoop(BrepRecord source, bool north, bool increasing, int count,
        double turns = 1, bool onPole = true, bool alongU = true)
    {
        // The pinned mesh_tests.rs cases traverse 45 authored nodes along the closed north isocurve
        // of an R10 rational sphere. A portable record requires an outer spatial loop, so the
        // original meridian and both pole spans remain the sphere's real outer boundary here.
        var surface = source.Faces[0].Surface!;
        var uMin = surface.KnotsU[surface.DegreeU];
        var uMax = surface.KnotsU[^(surface.DegreeU + 1)];
        var vMin = surface.KnotsV[surface.DegreeV];
        var vMax = surface.KnotsV[^(surface.DegreeV + 1)];
        var (alongMin, alongMax) = alongU ? (uMin, uMax) : (vMin, vMax);
        var (fixedMin, fixedMax) = alongU ? (vMin, vMax) : (uMin, uMax);
        var fixedParameter = onPole ? (north ? fixedMax : fixedMin) : double.Lerp(fixedMax, fixedMin, .001);
        var pole = Enumerable.Range(0, source.Vertices.Length)
            .Single(index => Math.Abs(source.Vertices[index].Point.Z - (north ? 10 : -10)) < 1e-12);
        var end = turns == 1 ? alongMax : alongMin + (alongMax - alongMin) * turns;
        var loop = new LoopRecord([.. Enumerable.Range(0, count).Select(i =>
        {
            var segment = increasing ? i : count - 1 - i;
            return new TrimRecord(null, pole, !increasing, new SegmentRecord(At(segment), At(segment + 1)));
        })]);
        var face = source.Faces[0] with { Loops = source.Faces[0].Loops.Add(source.Loops.Length) };
        return source with { Faces = source.Faces.SetItem(0, face), Loops = source.Loops.Add(loop) };

        Coordinate3 At(int station)
        {
            var moving = double.Lerp(alongMin, end, station / (double)count);
            return alongU ? new(moving, fixedParameter, 0) : new(fixedParameter, moving, 0);
        }
    }

    private static BrepRecord TransposeSphereChart(BrepRecord source)
    {
        var face = source.Faces[0];
        var transposed = ((BSplineSurface)SurfaceConverter.ToKernel(face.Surface!)).SwapUV();
        var transposedFace = face with
        {
            Surface = (SplineSurfaceRecord)SurfaceConverter.ToRecord(transposed),
            ModeledDomain = face.ModeledDomain is { } domain ? new(domain.VStart, domain.UStart, domain.VEnd, domain.UEnd) : null,
        };
        var outer = face.Loops.Single();
        // SwapUV reverses the natural chart orientation. Reverse the outer traversal in the
        // swapped chart and the owning face uses in space to preserve the sphere's material side.
        var loop = source.Loops[outer] with
        {
            Trims = [.. source.Loops[outer].Trims.Reverse().Select(trim =>
            {
                var segment = (SegmentRecord)trim.ParameterCurve;
                return trim with
                {
                    IsReversed = !trim.IsReversed,
                    ParameterCurve = new SegmentRecord(Swap(segment.Start), Swap(segment.End)),
                };
            })],
        };
        return ReverseSphereUses(source with { Faces = source.Faces.SetItem(0, transposedFace), Loops = source.Loops.SetItem(outer, loop) });

        static Coordinate3 Swap(Coordinate3 point) => new(point.Y, point.X, point.Z);
    }

    private static BrepRecord ReverseSphereUses(BrepRecord source) => source with
    {
        Shells = [.. source.Shells.Select(shell => shell with
        {
            Faces = [.. shell.Faces.Select(use => use.Face == 0 ? use with { IsReversed = !use.IsReversed } : use)],
        })],
    };

    private static async Task AssertSameOrderedMesh(BrepMesh expected, BrepMesh actual)
    {
        await Assert.That(expected.Triangles.Select(triangle => triangle.Face).Distinct().Count()).IsEqualTo(7);
        await Assert.That(actual.Vertices.SequenceEqual(expected.Vertices)).IsTrue();
        await Assert.That(actual.Triangles.SequenceEqual(expected.Triangles)).IsTrue();
        await Assert.That(actual.TopologicalVertices.SequenceEqual(expected.TopologicalVertices)).IsTrue();
        await Assert.That(actual.EdgeVertices.Length).IsEqualTo(expected.EdgeVertices.Length);
        for (var edge = 0; edge < actual.EdgeVertices.Length; edge++)
            await Assert.That(actual.EdgeVertices[edge].SequenceEqual(expected.EdgeVertices[edge])).IsTrue();
        await Assert.That(actual.UnmeshedFaces).IsEmpty();
    }

    private static double SignedSphereVolume(BrepMesh mesh) =>
        (mesh with { Triangles = [.. mesh.Triangles.Where(triangle => triangle.Face == 0)] }).GetSignedVolume();

    private static BrepMesh Mesh(BrepRecord source) => BrepTessellator.CreateMesh(source, Specification, modelSize: 50);
}
