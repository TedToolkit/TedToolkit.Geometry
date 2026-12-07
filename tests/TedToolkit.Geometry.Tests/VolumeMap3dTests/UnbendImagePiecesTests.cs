namespace TedToolkit.Geometry.Tests;

internal sealed class UnbendImagePiecesTests
{
    private const double Start = 2.7;
    private const double End = 3.4;
    private const double NeutralRadius = 2.5;

    /// <summary>Compares the curve image against both native angular branches and their signed limiting points.</summary>
    [Test]
    [Arguments("forward", 1)]
    [Arguments("reverse", -1)]
    public async Task Should_keep_curves_on_their_own_side_of_the_cut(string scenario, int sense)
    {
        var map = new UnbendVolume(Frame3d.Identity, NeutralRadius);
        var arc = new CircularArc3d(new(SourceFrame(sense), 2.2), Start, End);
        var embedded = new CurveInVolume3d(arc, map);
        var native = (await CurvatureSampleReference.Read())[$"analytic-volume-cut-{scenario}"];
        await Assert.That(embedded.TryGetExactImage(out _)).IsFalse();
        await Assert.That(embedded.TryGetExactImagePieces(out var pieces)).IsTrue();
        await Assert.That(pieces.Length).IsEqualTo(2);
        var lower = (LineSegment3d)pieces[0].Image;
        var upper = (LineSegment3d)pieces[1].Image;
        await Assert.That(pieces[0].SourceInterval.Min).IsEqualTo(Start);
        await Assert.That(pieces[0].SourceInterval.Max).IsEqualTo(Math.PI).Within(2e-14);
        await Assert.That(pieces[1].SourceInterval.Min).IsEqualTo(pieces[0].SourceInterval.Max);
        await Assert.That(pieces[1].SourceInterval.Max).IsEqualTo(End);
        await VolumeCompositionFixture.Compare(lower.Start, native, 3);
        await VolumeCompositionFixture.Compare(lower.End, native, 39);
        await VolumeCompositionFixture.Compare(upper.Start, native, 48);
        await VolumeCompositionFixture.Compare(upper.End, native, 30);
        await Assert.That(lower.End.OffsetFrom(upper.Start).Length).IsEqualTo(Math.Tau * NeutralRadius).Within(2e-12);

        var tLower = (3.1 - Start) / (Math.PI - Start);
        var tUpper = (3.2 - Math.PI) / (End - Math.PI);
        await VolumeCompositionFixture.Compare(lower.Evaluate(tLower), native, 12);
        await VolumeCompositionFixture.Compare(upper.Evaluate(tUpper), native, 21);
    }

    /// <summary>Checks that the planar charts preserve the clipped cylinder domain, orientation, and native boundary points.</summary>
    [Test]
    [Arguments("forward", 1)]
    [Arguments("reverse", -1)]
    public async Task Should_open_each_side_of_a_cut_cylinder(string scenario, int sense)
    {
        var cylinder = new CylinderSurface3d(SourceFrame(sense), 2.2);
        var map = new UnbendVolume(Frame3d.Identity, NeutralRadius);
        var embedded = new SurfaceInVolume3d(cylinder, new(Start, -1, End, 1), map);
        var native = (await CurvatureSampleReference.Read())[$"analytic-volume-cut-{scenario}"];
        await Assert.That(embedded.TryGetExactImage(out _)).IsFalse();
        await Assert.That(embedded.TryGetExactImagePieces(out var pieces)).IsTrue();
        await Assert.That(pieces.Length).IsEqualTo(2);
        await Assert.That(pieces[0].SourceDomain.Min).IsEqualTo(new Point2d(Start, -1));
        await Assert.That(pieces[0].SourceDomain.Max.X).IsEqualTo(Math.PI).Within(2e-14);
        await Assert.That(pieces[1].SourceDomain.Min.X).IsEqualTo(pieces[0].SourceDomain.Max.X);
        await Assert.That(pieces[1].SourceDomain.Max).IsEqualTo(new Point2d(End, 1));
        for (var i = 0; i < pieces.Length; i++)
        {
            var image = pieces[i].Image;
            await Assert.That(image.IsReversed).IsFalse();
            await Assert.That(image.Domain.Height).IsEqualTo(2d).Within(2e-12);
            await Assert.That(image.Domain.Width).IsEqualTo(NeutralRadius * pieces[i].SourceDomain.Width).Within(2e-12);
            var plane = (PlanarSurface3d)image.Surface;
            foreach (var column in i == 0 ? new[] { 0, 1, 4 } : new[] { 2, 3, 5 })
            for (var sample = 0; sample < 3; sample++)
            {
                var at = 9 * column + 3 * sample;
                var uv = new Point2d(native[at + 1], native[at + 2]);
                await Assert.That(image.Domain.Contains(uv, 2e-12)).IsTrue();
                await VolumeCompositionFixture.Compare(plane.Evaluate(uv.X, uv.Y), native, at);
            }
        }
    }

    /// <summary>Checks the placed form and that a one-branch source still returns a single piece.</summary>
    [Test]
    public async Task Should_split_in_the_placed_unbend_frame()
    {
        Frame3d.TryCreate(new(2, -3, 4), new(0, 0, 1), new(1, 0, 0), out var frame);
        var circle = new Circle3d(frame, 2.2);
        var map = new UnbendVolume(frame, NeutralRadius);
        var crossing = new CurveInVolume3d(new CircularArc3d(circle, Start, End), map, VolumeInputSpace.Model);
        await Assert.That(crossing.TryGetExactImagePieces(out var pieces)).IsTrue();
        await Assert.That(pieces.Length).IsEqualTo(2);
        await Assert.That(((LineSegment3d)pieces[0].Image).Start.OffsetFrom(crossing.Evaluate(Start)).Length).IsLessThan(2e-12);
        await Assert.That(((LineSegment3d)pieces[1].Image).End.OffsetFrom(crossing.Evaluate(End)).Length).IsLessThan(2e-12);
        var connected = new CurveInVolume3d(new CircularArc3d(circle, Start, 3.1), map, VolumeInputSpace.Model);
        await Assert.That(connected.TryGetExactImagePieces(out var single)).IsTrue();
        await Assert.That(single.Length).IsEqualTo(1);
        await Assert.That(single[0].SourceInterval).IsEqualTo(new ParameterInterval(Start, 3.1));
    }

    private static Frame3d SourceFrame(int sense)
    {
        Frame3d.TryCreate(new(0, 0, 1.25), new(1, 0, 0), new(0, sense, 0), out var frame);
        return frame;
    }
}
