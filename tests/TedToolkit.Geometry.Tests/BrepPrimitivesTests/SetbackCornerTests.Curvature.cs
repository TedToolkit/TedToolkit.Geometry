using static TedToolkit.Geometry.Tests.MixedCornerReference;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("bore", false)]
    [Arguments("cavity", false)]
    [Arguments("cone", false)]
    [Arguments("cone", true)]
    public async Task Should_match_the_pinned_concavity_certificate_at_equality(string name, bool move)
    {
        var native = await ReadCurvatureFixture();
        var placement = move ? Frame3d.Identity.Rotate(new(1, 2, -1), .37).Translate(new(2, -3, 4)) : Frame3d.Identity;
        var patch = ReadRound(native[$"{name}-patch"]).Transform(new(placement.Origin, placement.XAxis, placement.YAxis, placement.ZAxis));
        ISurface3d support = name switch
        {
            "bore" => new CylinderSurface3d(placement, 5),
            "cavity" => new SphereSurface3d(placement, 5),
            _ => new ConeSurface3d(placement, 4, Math.PI / 4),
        };
        var into = placement.ToWorld(new Vector3d(Math.Sqrt(.5), Math.Sqrt(.5), 0));
        var expected = native[$"{name}-certificate"];
        var lower = ExactRoundBuilder.CertifySetbackConcavity(patch, support, support, into, expected[0]);
        var tighter = ExactRoundBuilder.CertifySetbackConcavity(patch, support, support, into, expected[1]);
        await Assert.That(lower).IsEqualTo((bool?)(expected[2] == 1));
        await Assert.That(tighter).IsEqualTo((bool?)(expected[3] == 1));

        var face = new SetbackFace(support, into, materialInside: false);
        var bounds = native[$"{name}-containment"];
        await Assert.That(SetbackCurvedContainment.ReadBound([patch], [face], [0], convex: true)).IsEqualTo(bounds[0]);
        await Assert.That(SetbackCurvedContainment.ReadBound([patch], [face], [0], convex: false)).IsEqualTo(bounds[1]);
    }

    [Test]
    [Arguments("leaves-bore")]
    [Arguments("crosses-bore")]
    [Arguments("kept-inside")]
    [Arguments("missing-tangency")]
    [Arguments("unclaimed-boundary")]
    public async Task Should_certify_curved_containment_or_refuse_intrusion_like_solidcore(string name)
    {
        var native = await ReadCurvatureFixture();
        var patch = ReadRound(native[$"{name}-patch"]);
        var expected = native[$"{name}-containment"];
        var bore = new SetbackFace(new CylinderSurface3d(Frame3d.Identity, 5), new(1, 1, 0), materialInside: false);
        int[] contacts = expected[2] == 1 ? [0] : [];
        var result = SetbackCurvedContainment.ReadBound([patch], [bore], contacts, convex: expected[1] == 1);
        if (expected[0] == 1)
            await Assert.That(result).IsEqualTo(0d);
        else
            await Assert.That(double.IsPositiveInfinity(result)).IsTrue();
    }

    [Test]
    public async Task Should_certify_the_native_cylinder_and_plane_contacts_at_both_patch_ends()
    {
        var native = await ReadCurvatureFixture();
        var first = ReadRound(native["two-sides-patch"]);
        var reversed = ReadRound(native["two-sides-reversed"]);
        var bore = new SetbackFace(new CylinderSurface3d(Frame3d.Identity, 5), new(1, 1, 0), materialInside: false);
        var plane = new SetbackFace(new PlanarSurface3d(new(0, 0, 2), Axes[0], Axes[1]), Axes[2]);
        await Assert.That(native["two-sides-containment"][0]).IsEqualTo(1d);
        await Assert.That(SetbackCurvedContainment.ReadBound([first, reversed], [bore, plane], [0, 1], convex: true))
            .IsEqualTo(0d);

        var expected = native["two-sides-curvature"];
        var into = new Vector3d(1, 1, -1);
        await Assert.That(ExactRoundBuilder.CertifySetbackConcavity(first, bore.Surface, plane.Surface, into, expected[0]))
            .IsEqualTo((bool?)(expected[2] == 1));
        await Assert.That(ExactRoundBuilder.CertifySetbackConcavity(first, bore.Surface, plane.Surface, into, expected[1]))
            .IsEqualTo((bool?)(expected[3] == 1));
    }

    [Test]
    public async Task Should_distinguish_an_undecided_normal_field_from_a_pinned_refusal()
    {
        var native = await ReadCurvatureFixture();
        var patch = ReadRound(native["flat-patch"]);
        var plane = new PlanarSurface3d(default, Axes[0], Axes[1]);
        var reversed = new PlanarSurface3d(default, Axes[1], Axes[0]);
        var decisions = native["flat-certificate"];
        await Assert.That(decisions[0]).IsEqualTo(1d);
        await Assert.That(decisions[1]).IsEqualTo(-1d);
        await Assert.That(ExactRoundBuilder.CertifySetbackConcavity(patch, plane, plane, Axes[2], -.1)).IsTrue();
        await Assert.That(ExactRoundBuilder.CertifySetbackConcavity(patch, plane, reversed, Axes[0], -.1)).IsNull();
    }

    [Test]
    public async Task Should_refuse_multispan_and_invalid_curvature_requests_like_solidcore()
    {
        var native = await ReadCurvatureFixture();
        var patch = ReadRound(native["bore-patch"]);
        var support = new CylinderSurface3d(Frame3d.Identity, 5);
        var into = new Vector3d(1, 1, 0);
        var refused = native["invalid-certificate"];
        var invalid = new[] { 0d, .1, double.NaN };
        for (var i = 0; i < invalid.Length; i++)
        {
            var value = invalid[i];
            await Assert.That(refused[i]).IsEqualTo(0d);
            await Assert.That(() => ExactRoundBuilder.CertifySetbackConcavity(patch, support, support, into, value))
                .Throws<ArgumentOutOfRangeException>();
        }
        var addedKnot = patch.InsertKnotU(.35);
        await Assert.That(refused[3]).IsEqualTo(0d);
        await Assert.That(() => ExactRoundBuilder.CertifySetbackConcavity(addedKnot, support, support, into, -.2))
            .Throws<ArgumentException>();
    }

    [Test]
    [Arguments("torus-in", false)]
    [Arguments("torus-in", true)]
    [Arguments("torus-out", false)]
    [Arguments("straight-in", false)]
    [Arguments("straight-out", false)]
    public async Task Should_match_the_pinned_round_end_curvature_bound(string name, bool rechart)
    {
        var native = await ReadCurvatureFixture();
        var round = ReadRound(native[$"{name}-round"]);
        var expected = native[$"{name}-bound"];
        var into = ReadBoundDirection(name);
        var along = SurfaceParameterAxis.U;
        var side = SplineKnotSide.Right;
        var station = expected[1];
        var scale = 1d;
        if (rechart)
        {
            const double dilation = 3;
            var move = Transform3d.Identity.Rotate(new(1, 2, -1), .41).Scale(new(-dilation, dilation, dilation))
                .Translate(new(3, 2, -1));
            round = round.ReverseU().SwapUV().Transform(move);
            into = move.Transform(into);
            along = SurfaceParameterAxis.V;
            side = SplineKnotSide.Left;
            station = round.DomainV.End;
            scale = dilation;
        }
        await Assert.That(expected[0]).IsEqualTo(1d);
        var bound = ExactRoundBuilder.GetSetbackRoundEndCurvature(round, along, station, into, side);
        await Assert.That(bound).IsEqualTo(expected[2] / scale).Within(2e-11);
        if (name == "torus-in" && !rechart)
        {
            // The least curvature is at the middle of the section, away from the rails.
            await Assert.That(CurvatureAlongRail(.5)).IsEqualTo(-.125).Within(1e-13);
            await Assert.That(CurvatureAlongRail(0)).IsGreaterThan(bound + .03);
            await Assert.That(CurvatureAlongRail(1)).IsGreaterThan(bound + .03);
        }

        double CurvatureAlongRail(double sectionParameter)
        {
            var jet = round.EvaluateJet(station, sectionParameter);
            if (!jet.DerivativeU.Cross(jet.DerivativeV).TryNormalizeDirection(out var normal))
                throw new InvalidOperationException("The round has no regular normal.");
            if (normal.Dot(into) < 0)
                normal = normal.Scale(-1);
            return jet.DerivativeUU.Dot(normal) / jet.DerivativeU.LengthSquared;
        }
    }

    [Test]
    [Arguments("torus-cross")]
    [Arguments("noncircular")]
    public async Task Should_refuse_a_round_end_the_pinned_kernel_cannot_bound(string name)
    {
        var native = await ReadCurvatureFixture();
        var round = ReadRound(native[$"{name}-round"]);
        var expected = native[$"{name}-bound"];
        await Assert.That(expected[0]).IsEqualTo(0d);
        await Assert.That(() => ExactRoundBuilder.GetSetbackRoundEndCurvature(round, SurfaceParameterAxis.U, expected[1], ReadBoundDirection(name)))
            .Throws<ArgumentException>();
    }

    private static Vector3d ReadBoundDirection(string name) => name switch
    {
        "torus-in" => Axes[0],
        "torus-out" => Axes[0].Scale(-1),
        "torus-cross" => Axes[2],
        "straight-out" => new(0, -1, -1),
        _ => new(0, 1, 1),
    };

    private static Task<IReadOnlyDictionary<string, double[]>> ReadCurvatureFixture() =>
        SolidCoreReference.ReadObservations("setback_curvature", "TEDTOOLKIT_SETBACK_CURVATURE_REFERENCE");
}
