namespace TedToolkit.Geometry.Tests;

internal sealed class InvoluteShaftTests
{
    private const double Tolerance = 1e-3;
    private static readonly InvoluteShaftProfile Plain = Shaft(2, 20, 0);
    private static readonly InvoluteShaftProfile Spline = Shaft(1.5, 20, 0) with
    {
        PressureAngleDegrees = 30, Addendum = .5, Dedendum = .85, ToolTipRadius = .4,
    };
    private static readonly InvoluteHubFit NormalFit = new(.06, .5, .2, .3, .05);

    [Test]
    [Arguments("plain")]
    [Arguments("undercut")]
    [Arguments("shifted")]
    [Arguments("thinned")]
    [Arguments("sharp")]
    [Arguments("sharp-undercut")]
    [Arguments("full-round")]
    public async Task Should_match_native_radii_flank_angles_and_complete_shaft_outlines(string key)
    {
        var profile = key switch
        {
            "undercut" => Shaft(3, 7, 0),
            "shifted" => Shaft(3, 10, .5),
            "thinned" => Shaft(2.5, 17, .1) with { Thinning = .12 },
            "sharp" => Shaft(2, 30, 0) with { ToolTipRadius = 0 },
            "sharp-undercut" => Shaft(2, 8, 0) with { ToolTipRadius = 0 },
            "full-round" => Shaft(2, 24, 0) with { ToolTipRadius = .47 },
            _ => Plain,
        };
        var native = (await ReadNative())[key];
        await Assert.That(profile.TryGetGeometry(out var candidate, out var failure)).IsTrue().Because(key);
        var cut = candidate!;
        await Assert.That(failure).IsEqualTo(InvoluteShaftRefusal.None);
        await Assert.That(() => cut.GetHalfAngleAt(cut.FormRadius / 2)).Throws<ArgumentOutOfRangeException>();
        var outline = profile.CreateOutline(Tolerance);
        await SplineSpaceTests.Match([
            cut.PitchRadius, cut.BaseRadius, cut.RootRadius, cut.TipRadius, cut.FormRadius, cut.PitchThickness, Flag(cut.IsUndercut),
            cut.GetHalfAngleAt(cut.FormRadius), cut.GetHalfAngleAt((cut.FormRadius + cut.TipRadius) / 2),
            cut.GetHalfAngleAt(cut.TipRadius), 1, .. DescribeOutline(outline),
        ], native, key);

        var fillet = cut.Fillet;
        var joined = fillet.Evaluate(fillet.JoinRoll);
        var start = cut.Flank.Evaluate(cut.FlankDomain.Min);
        await Assert.That(joined.DistanceTo(start)).IsLessThan(1e-10);
        await Assert.That(joined.OffsetFrom(default).Length).IsEqualTo(cut.FormRadius).Within(1e-10);
        await Assert.That(fillet.CheckSeparation()).IsEqualTo(InvoluteShaftRefusal.None);
        var chord = ((ToothOutlinePiece.Polyline)outline.ToothPieces[0]).Points;
        var largest = 0d;
        for (var i = 0; i <= 256; i++)
        {
            var roll = double.Lerp(fillet.RootRoll, fillet.JoinRoll, i / 256d);
            var upper = fillet.Evaluate(roll);
            var point = new Point2d(upper.X, -upper.Y);
            var distance = double.PositiveInfinity;
            for (var j = 1; j < chord.Length; j++)
                distance = Math.Min(distance, ToothCurveSampling.DistanceToChord(point, chord[j - 1], chord[j]));
            largest = Math.Max(largest, distance);
        }
        await Assert.That(largest).IsLessThanOrEqualTo(Tolerance);
    }

    [Test]
    public async Task Should_distinguish_dimension_and_cut_refusals()
    {
        InvoluteShaftProfile[] profiles = [
            Plain with { Module = double.NaN }, Plain with { ToothCount = 2 }, Plain with { PressureAngleDegrees = 50.1 },
            Plain with { Addendum = 0 }, Plain with { Dedendum = 0 }, Plain with { Shift = -5 },
            Plain with { ToolTipRadius = -.1 }, Plain with { Thinning = double.PositiveInfinity }, Plain with { Thinning = 10 },
            Plain with { ToolTipRadius = 1.3 }, Plain with { ToothCount = 5, Dedendum = 4.9 }, Plain with { ToolTipRadius = .6 },
            Plain with { Addendum = 4 },
        ];
        var native = (await ReadNative())["shaft-refusals"];
        for (var i = 0; i < profiles.Length; i++)
        {
            await Assert.That(profiles[i].TryGetGeometry(out var result, out var reason)).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(reason).IsEqualTo((InvoluteShaftRefusal)native[i]);
        }
    }

    [Test]
    public async Task Should_accept_or_refuse_across_the_native_cut_through_limit()
    {
        var native = (await ReadNative())["cut-through-limits"];
        for (var i = 0; i < native.Length; i += 10)
        {
            var profile = new InvoluteShaftProfile(native[i], (int)native[i + 1], native[i + 2], 1, native[i + 3], native[i + 6],
                native[i + 4], native[i + 5]);
            await Assert.That(profile.TryGetGeometry(out var cut, out var standing)).IsTrue();
            await Assert.That(standing).IsEqualTo((InvoluteShaftRefusal)native[i + 8]);
            await Assert.That(cut!.IsUndercut).IsTrue();
            var deeper = profile with { Shift = native[i + 7] };
            await Assert.That(deeper.TryGetGeometry(out _, out var lost)).IsFalse();
            await Assert.That(lost).IsEqualTo((InvoluteShaftRefusal)native[i + 9]);
        }
    }

    [Test]
    public async Task Should_enclose_the_separation_tests_and_reject_either_midline_crossing()
    {
        await Assert.That(Plain.TryGetGeometry(out var cut, out _)).IsTrue();
        var fillet = cut!.Fillet;
        var low = Math.Min(fillet.RootRoll, fillet.JoinRoll);
        var high = Math.Max(fillet.RootRoll, fillet.JoinRoll);
        var beta = Math.PI / Plain.ToothCount;
        for (var segment = 0; segment < 32; segment++)
        {
            var from = double.Lerp(low, high, segment / 32d);
            var to = double.Lerp(low, high, (segment + 1) / 32d);
            var tooth = fillet.GetSeparationEnclosure(RackFilletBoundary.ToothMidline, from, to, segment == 0, segment == 31);
            var space = fillet.GetSeparationEnclosure(RackFilletBoundary.SpaceMidline, from, to, segment == 0, segment == 31);
            for (var j = 0; j <= 32; j++)
            {
                var point = fillet.Evaluate(double.Lerp(from, to, j / 32d));
                var remaining = point.X * Math.Sin(beta) - point.Y * Math.Cos(beta);
                await Assert.That(tooth.Low - 1e-12 <= point.Y && point.Y <= tooth.High + 1e-12).IsTrue();
                await Assert.That(space.Low - 1e-12 <= remaining && remaining <= space.High + 1e-12).IsTrue();
            }
        }
        var through = new RackRootFillet(10, -.25, -1, 0, 20, 0, 0);
        var across = new RackRootFillet(10, 2, -1, 0, 20, 0, 0);
        var unproved = through with { RootRoll = double.NaN };
        await Assert.That(through.CheckSeparation()).IsEqualTo(InvoluteShaftRefusal.CutThrough);
        await Assert.That(across.CheckSeparation()).IsEqualTo(InvoluteShaftRefusal.FilletsCross);
        await Assert.That(unproved.CheckSeparation()).IsEqualTo(InvoluteShaftRefusal.SeparationUnproved);
    }

    [Test]
    public async Task Should_match_the_native_hub_profile_and_mated_pair()
    {
        var native = await ReadNative();
        await Assert.That(NormalFit.TryCreateHub(Spline, out var hub, out var refusal)).IsTrue();
        await Assert.That(refusal.Reason).IsEqualTo(InvoluteFitRefusal.None);
        await Assert.That(hub.TryGetGeometry(out var geometry, out _)).IsTrue();
        await SplineSpaceTests.Match([hub.Module, hub.ToothCount, hub.PressureAngleDegrees, hub.PitchSpaceWidth, hub.MinorRadius,
            hub.MajorRadius, hub.RootFilletRadius, geometry.UpperFlank.BaseRadius, geometry.FormRadius], native["hub-fit"], "hub dimensions");
        var pair = NormalFit.CreatePair(Spline, Tolerance);
        var follow = pair.GetSecondPlacement(.25);
        var shifted = (pair with { SecondStartAngle = .15 }).GetSecondPlacement(-.25);
        await SplineSpaceTests.Match([pair.CycleAngle, follow.AngleRadians, shifted.AngleRadians, follow.Axis.X, follow.Axis.Y,
            pair.First.Axis.X, pair.First.Axis.Y, Flag(pair.First.MaterialSide == ToothMaterialSide.Inside),
            Flag(pair.Second.MaterialSide == ToothMaterialSide.Outside)], native["mated-pair"], "mated pair");
        await SplineSpaceTests.Match(DescribeOutline(pair.First.Outline), native["mated-shaft"], "mated shaft");
        await SplineSpaceTests.Match(DescribeOutline(pair.Second.Outline), native["mated-hub"], "mated hub");
        await Assert.That(hub.MajorRadius - pair.First.Outline.MaximumRadius).IsEqualTo(NormalFit.TipClearance).Within(1e-10);
    }

    [Test]
    public async Task Should_refuse_hub_rounds_that_touch_the_shaft_tip_at_the_play_limit()
    {
        var native = await ReadNative();
        InvoluteHubFit[] invalid = [NormalFit with { SideClearance = -.1 }, NormalFit with { HubAddendum = 0 },
            NormalFit with { TipClearance = 0 }, NormalFit with { FormClearance = -.1 }, NormalFit with { HubAddendum = 2 },
            NormalFit with { HubFilletRadius = -.1 }];
        for (var i = 0; i < invalid.Length; i++)
        {
            await Assert.That(invalid[i].TryCreateHub(Spline, out _, out var failure)).IsFalse();
            await Assert.That(failure.Reason).IsEqualTo((InvoluteFitRefusal)native["fit-refusals"][i]);
            if (invalid[i].HubFilletRadius < 0)
                await Assert.That(failure.HubRefusal).IsEqualTo(InvoluteHubRefusal.FilletRadius);
        }
        var cases = native["tip-round-limits"];
        for (var i = 0; i < cases.Length; i += 6)
        {
            var fits = NormalFit with { SideClearance = cases[i], TipClearance = cases[i + 1], HubFilletRadius = cases[i + 2] };
            var reaches = fits with { HubFilletRadius = cases[i + 3] };
            await Assert.That(fits.TryCreateHub(Spline, out _, out var standing)).IsTrue();
            await Assert.That(standing.Reason).IsEqualTo((InvoluteFitRefusal)cases[i + 4]);
            await Assert.That(reaches.TryCreateHub(Spline, out _, out var refused)).IsFalse();
            await Assert.That(refused.Reason).IsEqualTo((InvoluteFitRefusal)cases[i + 5]);
        }
    }

    private static double[] DescribeOutline(ToothOutline outline)
    {
        var points = outline.GetPoints();
        var count = outline.ToothPoints.Length;
        return [outline.ToothCount, outline.ToothPieces.Length, count, points.Length, outline.MinimumRadius, outline.MaximumRadius,
            .. Xy(points[0]), .. Xy(points[count / 2]), .. Xy(points[count - 1]), .. Xy(points[^1]), .. outline.ToothPieces.SelectMany(DescribePiece)];
    }

    private static double[] DescribePiece(ToothOutlinePiece piece)
    {
        double[] detail = piece switch
        {
            ToothOutlinePiece.Polyline line => [line.Points.Length, .. Xy(line.Points[line.Points.Length / 2])],
            ToothOutlinePiece.Arc arc => [arc.Radius, arc.StartAngle, arc.Sweep],
            _ => throw new InvalidOperationException("The involute outline contains an unexpected piece."),
        };
        return [(double)piece.Role, .. Xy(piece.Start), .. Xy(piece.End), .. detail];
    }

    private static InvoluteShaftProfile Shaft(double module, int teeth, double shift) => new(module, teeth, 20, 1, 1.25, shift, .3, 0);
    private static double Flag(bool value) => value ? 1 : 0;
    private static double[] Xy(Point2d point) => [point.X, point.Y];

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("involute_shafts", "TEDTOOLKIT_INVOLUTE_SHAFTS_REFERENCE");
}
