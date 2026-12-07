using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ShaftSplinePortableTests
{
    private const string Fixture = "portable_shaft_splines";
    private const string Override = "TEDTOOLKIT_PORTABLE_SHAFT_SPLINES_REFERENCE";

    [Test]
    [Arguments("plain")]
    [Arguments("keyed")]
    public async Task Should_round_trip_the_planned_pair_and_match_the_pinned_profiles(string key)
    {
        var (native, _) = await Read(key);
        var input = Straight();
        if (key == "keyed")
            input = input with
            {
                Target = ShaftSplineTargetRecord.Both, HubDiameter = 36, Master = MasterSplineFormRecord.WideTooth, MasterAngleDegrees = 35,
                EndChamfer = new(.5), EntryChamfer = new(.5, .25),
            };
        var plan = RoundTrip(CreatePlan(RoundTrip(input)));

        await MatchOutline(plan.Shaft, native.GetProperty("shaft"));
        await MatchOutline(plan.Hub, native.GetProperty("hub"));
        await Match([plan.HubStartRadians, plan.ToothPitchRadians, plan.ReferenceToothAngleRadians, plan.ShaftSeamRadians, plan.HubSeamRadians],
            Numbers(native, "hub_start", "tooth_pitch", "tooth_at", "shaft_seam", "hub_seam"), key + " phase");
        await Match(plan.SpacedTeeth.SelectMany(tooth => new[] { tooth.ToothIndex, tooth.AngleRadians }).ToArray(),
            native.GetProperty("spaced_teeth").EnumerateArray().SelectMany(tooth => Numbers(tooth, "tooth", "angle")).ToArray(), key + " tooth index");
        var made = native.GetProperty("made");
        var dimensions = plan.Dimensions;
        await Match([dimensions.ToothCount, dimensions.ShaftMajorDiameter, dimensions.ShaftMinorDiameter, dimensions.HubMajorDiameter,
                dimensions.HubMinorDiameter, dimensions.SideClearanceEach, dimensions.TipGap, dimensions.RootGap, dimensions.TurningPlayDegrees,
                dimensions.AssemblyPositions],
            Numbers(made, "teeth", "shaft_major_diameter", "shaft_minor_diameter", "hub_major_diameter", "hub_minor_diameter",
                "side_clearance_each", "tip_gap", "root_gap", "turning_play", "positions"), key + " dimensions");
        await Assert.That(dimensions.MasterToothIndex).IsEqualTo(OptionalInt(made.GetProperty("master_tooth")));
        await MatchOptional(dimensions.MasterTurnDegrees, made.GetProperty("master_turn"));
        await MatchChamferSize(plan.EndChamfer, native.GetProperty("end_chamfer"));
        await MatchChamferSize(plan.EntryChamfer, native.GetProperty("entry_chamfer"));
        var nativeMaster = native.GetProperty("master");
        await Assert.That(plan.Master is null).IsEqualTo(nativeMaster.ValueKind == JsonValueKind.Null);
        if (plan.Master is { } master)
        {
            await Match([master.ToothIndex, master.RotationRadians, master.MiddleRadians], Numbers(nativeMaster, "tooth", "turn", "middle"), key);
            await MatchMasterArc(master.ShaftArc, nativeMaster.GetProperty("shaft_arc"));
            await MatchMasterArc(master.HubArc, nativeMaster.GetProperty("hub_arc"));
            await MatchMasterArc(master.HubArcOnShaft, nativeMaster.GetProperty("hub_arc_on_shaft"));
        }

        var checkedShaft = ShaftSplineConverter.ToKernel(plan.Shaft);
        await Assert.That(checkedShaft.ToothCount).IsEqualTo(plan.Shaft.ToothCount);
        await Assert.That(checkedShaft.MaximumRadius).IsEqualTo(plan.Shaft.MaximumRadius).Within(plan.Shaft.Tolerance);
    }

    [Test]
    public async Task Should_match_outline_points_exact_segments_and_tooth_numbers()
    {
        var (native, rows) = await Read("loop");
        var outline = CreatePlan(Straight()).Shaft;
        await Assert.That(ShaftSplineOperations.TryGetOutlinePoints(outline, .25, out var points, out var refusal)).IsTrue()
            .Because(refusal?.ToString() ?? "rotated outline");
        await Match([points.Length, .. Flatten(points)], rows["sampled"], "rotated outline samples");

        var loop = CreateLoop(outline, -.3);
        await MatchLoop(loop, native, outline.Tolerance);
        await Match(loop.Pieces.Where(piece => piece.IsTop).Select(piece =>
            (double)ShaftSplineOperations.FindToothAt(outline.ToothCount, -.3, piece.MiddleAngleRadians)).ToArray(),
            rows["numbered-tops"], "tooth indices");
    }

    [Test]
    public async Task Should_match_extracted_beziers_and_reduce_a_high_degree_profile()
    {
        var (native, rows) = await Read("high-loop");
        await Assert.That(ShaftSplineOperations.TryGetBezierControlSpans(2, [0, 0, 0, .5, 1, 1, 1], [new(4, 0), new(4, 1), new(1, 4), new(0, 4)],
            out var spans, out var refusal)).IsTrue().Because(refusal?.ToString() ?? "quadratic spline");
        await Match([spans.Length, .. spans.SelectMany(span => Flatten(span))], rows["beziers"], "quadratic control spans");

        var highControls = Enumerable.Range(0, 18).Select(i => 10.0 * i / 17).Select(x => new Coordinate2(x, x * x / 10)).ToImmutableArray();
        var highKnots = Enumerable.Range(0, 36).Select(i => i < 18 ? 0.0 : 1.0).ToImmutableArray();
        var outline = new ToothOutlineRecord(1, Math.Tau,
            [new ToothOutlinePieceRecord.Spline(17, highKnots, highControls, ToothOutlineRoleRecord.Flank),
                new ToothOutlinePieceRecord.Line(new(10, 10), new(0, 0), ToothOutlineRoleRecord.Root)], 1e-6, 0, 20);
        await MatchLoop(CreateLoop(RoundTrip(outline), 0), native, outline.Tolerance);
    }

    [Test]
    public async Task Should_match_the_floor_cutter_axis_and_radial_region()
    {
        var (native, _) = await Read("space");
        var outline = CreatePlan(Straight()).Shaft;
        var success = ShaftSplineOperations.TryGetSpaceSection(outline, 0, 14.5, out var rawSpace, out var spaceRefusal);
        await Assert.That(success).IsTrue().Because(spaceRefusal?.ToString() ?? "tooth space");
        var space = RoundTrip(rawSpace!);
        await MatchPieces(space.Floor, native.GetProperty("floor"));
        await MatchPoint(space.StartCorner, native.GetProperty("start"));
        await MatchPoint(space.EndCorner, native.GetProperty("end"));
        await Assert.That(space.ClearsNeighbours).IsEqualTo(native.GetProperty("apart").GetBoolean());
        await Assert.That(space.Tolerance).IsEqualTo(native.GetProperty("tolerance").GetDouble()).Within(1e-10);

        var (nativeCutter, _) = await Read("cutter");
        var cut = ShaftSplineOperations.TryCreateCutterSection(space, 11.5, 5, 14.5, out var rawCutter, out var cutRefusal);
        await Assert.That(cut && rawCutter is not null).IsTrue().Because(cutRefusal?.ToString() ?? "cutter fits");
        var cutter = RoundTrip(rawCutter!);
        await MatchSection(cutter.Segments, cutter.FloorSpans, cutter.Joints, nativeCutter, space.Tolerance);
        await Assert.That(cutter.MiddleAngleRadians).IsEqualTo(nativeCutter.GetProperty("middle").GetDouble()).Within(1e-10);
        await MatchPoint(cutter.LocalBefore, nativeCutter.GetProperty("from"));
        await MatchPoint(cutter.LocalAfter, nativeCutter.GetProperty("to"));
        await MatchPoint(cutter.AxisOrigin, nativeCutter.GetProperty("axis_at"));
        await MatchPoint(cutter.AxisDirection, nativeCutter.GetProperty("axis_dir"));
        await MatchRegion(space, 14.5, "region");
    }

    [Test]
    public async Task Should_distinguish_a_wide_space_from_an_invalid_space()
    {
        var rows = await SolidCoreReference.ReadObservations(Fixture, Override);
        const double start = Math.PI / 2 + .6;
        const double end = -Math.PI / 2 - .6;
        var space = new ToothSpaceSectionRecord([new ToothOutlinePieceRecord.Arc(default, 10, start, end - start, ToothOutlineRoleRecord.Root)],
            new(10 * Math.Cos(start), 10 * Math.Sin(start)), new(10 * Math.Cos(end), 10 * Math.Sin(end)), true, 1e-3);
        await Assert.That(ShaftSplineOperations.TryCreateCutterSection(space, 8, 5, 11, out var cutter, out var refusal)).IsTrue();
        await Assert.That(refusal is null).IsTrue();
        await Match([Flag(cutter is null)], rows["wide"], "no single cutter for a wide floor");
        await MatchRegion(space, 11, "wide-region");
    }

    [Test]
    public async Task Should_match_size_fitting_turns_and_scaled_chamfer_placement()
    {
        var (native, rows) = await Read("chamfer");
        var input = Straight() with { MajorDiameter = 27.99 };
        var fitted = ShaftSplineOperations.FitToShaft(input, 14);
        await Assert.That(fitted with { MajorDiameter = input.MajorDiameter }).IsEqualTo(input);
        await Assert.That(ShaftSplineOperations.TryGetCutterRadius(10, 11.5, 14.5, .2, out var radius, out _)).IsTrue();
        await Match([fitted.MajorDiameter!.Value, input.MajorDiameter!.Value, Flag(fitted.WithHub), Flag(fitted.WithShaft),
                ShaftSplineOperations.GetModuleForMajorRadius(20, .5, .2, 16)!.Value, ShaftSplineOperations.GetSameSizeTolerance(14),
                ShaftSplineOperations.GetToolMargin(2.5), radius], rows["sized"], "sizing helpers");
        await Match([RoundFaceSeatOperations.GetCopyTurn(.2, 1.1, true), Flag(RoundFaceSeatOperations.DistinguishesTurnSense(0, Math.PI)),
                Flag(RoundFaceSeatOperations.DistinguishesTurnSense(0, Math.PI / 2)), RoundFaceSeatOperations.GetInwardQuarterTurn(-1, true)],
            rows["turning"], "round-face turns");

        await Assert.That(ShaftSplineOperations.TryCreateEndChamfer(new(10, 1, .8, .2, 9.5), .1, true, out var section, out var refusal)).IsTrue();
        await Assert.That(refusal).IsEqualTo(EndChamferRefusalRecord.None);
        var chamfer = RoundTrip(section!);
        await Assert.That(chamfer.SlopeIndex).IsEqualTo(native.GetProperty("slope").GetInt32());
        await MatchPoints(chamfer.Corners, native.GetProperty("points"), "chamfer");
        var (nativePlane, _) = await Read("chamfer-plane");
        var placed = ShaftSplineOperations.GetChamferPlacement(new(new(1, 2, 3), new(0, 2, 0), new(0, 0, 3)), -1, .35);
        await Match([placed.Origin.X, placed.Origin.Y, placed.Origin.Z], Numbers(nativePlane.GetProperty("origin")), "placement origin");
        await Match([placed.XAxis.X, placed.XAxis.Y, placed.XAxis.Z], Numbers(nativePlane.GetProperty("x_dir")), "placement X");
        await Match([placed.YAxis.X, placed.YAxis.Y, placed.YAxis.Z], Numbers(nativePlane.GetProperty("y_dir")), "placement Y");
    }

    [Test]
    public async Task Should_round_trip_refusals_with_the_failed_parameter_and_numeric_limits()
    {
        var input = Straight();
        await Assert.That(ShaftSplineOperations.TryCreatePlan(input with { ToothWidth = double.NaN }, out _, out var width)).IsFalse();
        await MatchRefusal(width!, "refused-width", ShaftSplineRefusalKindRecord.Nonfinite, nameof(ShaftSplineParametersRecord.ToothWidth), "not_a_number");
        await Assert.That(ShaftSplineOperations.TryCreatePlan(input with { EndChamfer = new(AngleDegrees: 35) }, out _, out var shape)).IsFalse();
        await MatchRefusal(shape!, "refused-chamfer-shape", ShaftSplineRefusalKindRecord.ChamferShapeWithoutSize,
            "EndChamfer.AngleDegrees", "chamfer_shape_without");

        var outline = CreatePlan(input).Shaft;
        await Assert.That(ShaftSplineOperations.TryGetSpaceSection(outline, 0, 13, out _, out var radius)).IsFalse();
        var (nativeRadius, _) = await Read("refused-radius");
        var radiusRefusal = RoundTrip(radius!);
        await Assert.That(radiusRefusal.Kind).IsEqualTo(ShaftSplineRefusalKindRecord.OutOfRange);
        await Assert.That(radiusRefusal.ParameterName).IsEqualTo("outerRadius");
        await Match([radiusRefusal.Value!.Value, radiusRefusal.Minimum!.Value, radiusRefusal.Maximum!.Value],
            Numbers(nativeRadius, "value", "above", "up_to"), "radius refusal bounds");

        await Assert.That(ShaftSplineOperations.TryGetCutterRadius(1, 11.5, 14, .1, out _, out var cutter)).IsFalse();
        var nativeCutter = await MatchRefusal(cutter!, "refused-cutter", ShaftSplineRefusalKindRecord.CutterTooSmall, "CutterDiameter", "cutter_too_small");
        await Assert.That(cutter!.Minimum).IsEqualTo(nativeCutter.GetProperty("at_least").GetDouble());

        await Assert.That(ShaftSplineOperations.TryGetBezierControlSpans(3, [], [], out _, out var invalidSpline)).IsFalse();
        var (nativeSpline, _) = await Read("refused-spline");
        await Assert.That(nativeSpline.GetProperty("why").GetString()).IsEqualTo("not_a_spline");
        await Assert.That(RoundTrip(invalidSpline!).Kind).IsEqualTo(ShaftSplineRefusalKindRecord.InvalidSpline);
        await Assert.That(ShaftSplineOperations.TryCreateEndChamfer(new(10, 12, .8, .2), .1, true, out _, out var end)).IsFalse();
        var (nativeEnd, _) = await Read("refused-arc");
        await Assert.That(nativeEnd.GetString()).IsEqualTo("reaches_axis");
        await Assert.That(end).IsEqualTo(EndChamferRefusalRecord.ReachesAxis);
    }

    private static ShaftSplineParametersRecord Straight() => new()
    {
        Form = ShaftSplineFormRecord.Straight, ToothCount = 6, Length = 18, MajorDiameter = 28, MinorDiameter = 23,
        ToothWidth = 6, RootRound = .3, TipTreatment = ShaftSplineTipRecord.Chamfer, TipSize = .3, SideClearance = .05,
        MajorClearance = .3, MinorClearance = .2, HubRootRound = .2, HubTipRound = .3, WithHub = true,
    };

    private static ShaftSplinePlanRecord CreatePlan(ShaftSplineParametersRecord input) =>
        ShaftSplineOperations.TryCreatePlan(input, out var plan, out var refusal) ? plan : throw new InvalidOperationException(refusal.ToString());

    private static ToothProfileLoopRecord CreateLoop(ToothOutlineRecord outline, double rotation) =>
        ShaftSplineOperations.TryCreateProfileLoop(outline, rotation, out var loop, out var refusal) ? RoundTrip(loop) :
            throw new InvalidOperationException(refusal.ToString());

    private static async Task MatchOutline(ToothOutlineRecord outline, JsonElement native)
    {
        await Match([outline.ToothCount, outline.PitchRadians, outline.Tolerance, outline.MinimumRadius, outline.MaximumRadius],
            Numbers(native, "teeth", "pitch_angle", "tolerance", "least_radius", "most_radius"), "outline measures");
        await MatchPieces(outline.Pieces, native.GetProperty("tooth"));
    }

    private static async Task MatchPieces(ImmutableArray<ToothOutlinePieceRecord> pieces, JsonElement native)
    {
        await Assert.That(pieces.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = pieces[i];
            var expected = native[i];
            await Assert.That(piece.Role.ToString().ToLowerInvariant()).IsEqualTo(expected.GetProperty("role").GetString());
            switch (piece)
            {
                case ToothOutlinePieceRecord.Line line:
                    await Assert.That(expected.GetProperty("type").GetString()).IsEqualTo("line");
                    await MatchPoint(line.Start, expected.GetProperty("from"));
                    await MatchPoint(line.End, expected.GetProperty("to"));
                    break;
                case ToothOutlinePieceRecord.Arc arc:
                    await Assert.That(expected.GetProperty("type").GetString()).IsEqualTo("arc");
                    await MatchPoint(arc.Center, expected.GetProperty("centre"));
                    await MatchArc(arc.Radius, arc.StartAngleRadians, arc.SweepRadians, expected);
                    break;
                default:
                    throw new InvalidDataException($"Unexpected tooth piece at {i}: {piece.GetType().Name}.");
            }
        }
    }

    private static async Task MatchLoop(ToothProfileLoopRecord loop, JsonElement native, double tolerance)
    {
        await MatchSegments(loop.Segments, native.GetProperty("segs"), tolerance);
        await MatchPoints(loop.Joints, native.GetProperty("joints"), "loop joints");
        var pieces = native.GetProperty("pieces");
        await Assert.That(loop.Pieces.Length).IsEqualTo(pieces.GetArrayLength());
        for (var i = 0; i < loop.Pieces.Length; i++)
        {
            var piece = loop.Pieces[i];
            var expected = pieces[i];
            await Assert.That(piece.IsTop).IsEqualTo(expected.GetProperty("top").GetBoolean());
            await Assert.That(piece.Role.ToString().ToLowerInvariant()).IsEqualTo(expected.GetProperty("role").GetString());
            await Match([piece.FirstSegment, piece.SegmentCount, piece.MiddleAngleRadians], Numbers(expected, "first", "segs", "middle"),
                "outline piece mapping");
            await MatchOptional(piece.CornerAngleRadians, expected.GetProperty("corner"));
        }
    }

    private static async Task MatchRegion(ToothSpaceSectionRecord space, double radius, string key)
    {
        var (native, _) = await Read(key);
        await Assert.That(ShaftSplineOperations.TryCreateRadialSection(space, radius, out var raw, out var refusal)).IsTrue()
            .Because(refusal?.ToString() ?? "radial section");
        var region = RoundTrip(raw!);
        await MatchSection(region.Segments, region.FloorSpans, region.Joints, native, space.Tolerance);
    }

    private static async Task MatchSection(ImmutableArray<ProfileSegmentRecord> segments, ImmutableArray<int> spans,
        ImmutableArray<Coordinate2> joints, JsonElement native, double tolerance)
    {
        await MatchSegments(segments, native.GetProperty("segs"), tolerance);
        await Match(spans.Select(span => (double)span).ToArray(), Numbers(native.GetProperty("spans")), "floor spans");
        await MatchPoints(joints, native.GetProperty("joints"), "section joints");
    }

    private static async Task MatchSegments(ImmutableArray<ProfileSegmentRecord> segments, JsonElement native, double tolerance)
    {
        await Assert.That(PlanarProfileConverter.ToKernel(new PlanarProfileLoopRecord(segments)).IsClosed(tolerance)).IsTrue();
        await Assert.That(segments.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < segments.Length; i++)
        {
            var expected = native[i];
            switch (segments[i])
            {
                case ProfileLineRecord line:
                    await Assert.That(expected.GetProperty("type").GetString()).IsEqualTo("line");
                    await MatchPoint(line.Start, expected.GetProperty("a"));
                    await MatchPoint(line.End, expected.GetProperty("b"));
                    break;
                case ProfileArcRecord arc:
                    await Assert.That(expected.GetProperty("type").GetString()).IsEqualTo("arc");
                    await MatchPoint(arc.Center, expected.GetProperty("center"));
                    await MatchArc(arc.Radius, arc.StartAngleRadians, arc.SweepRadians, expected);
                    break;
                case ProfileBezierRecord bezier:
                    await Assert.That(expected.GetProperty("type").GetString()).IsEqualTo("bezier");
                    var degree = expected.GetProperty("n").GetInt32();
                    await Assert.That(bezier.Controls.Length).IsEqualTo(degree + 1);
                    await MatchPoints(bezier.Controls, expected.GetProperty("p"), "Bézier controls");
                    break;
                default:
                    throw new InvalidDataException($"Unexpected profile segment at {i}: {segments[i].GetType().Name}.");
            }
        }
    }

    private static Task MatchArc(double radius, double start, double sweep, JsonElement native) =>
        Match([radius, Math.IEEERemainder(start - native.GetProperty("start").GetDouble(), Math.Tau), sweep],
            [native.GetProperty("radius").GetDouble(), 0, native.GetProperty("sweep").GetDouble()], "directed arc");

    private static Task MatchMasterArc(MasterSplineArcRecord arc, JsonElement native) =>
        Match([arc.Radius, arc.StartAngleRadians, arc.EndAngleRadians], Numbers(native, "radius", "start", "end"), "master arc");

    private static async Task MatchChamferSize(ShaftSplineChamferSizeRecord? chamfer, JsonElement native)
    {
        await Assert.That(chamfer is null).IsEqualTo(native.ValueKind == JsonValueKind.Null);
        if (chamfer is { } value)
            await Match([value.AxialSetback, value.RadialSetback], Numbers(native, "axial", "radial"), "chamfer size");
    }

    private static async Task MatchOptional(double? actual, JsonElement native)
    {
        await Assert.That(actual is null).IsEqualTo(native.ValueKind == JsonValueKind.Null);
        if (actual is { } value)
            await Assert.That(value).IsEqualTo(native.GetDouble()).Within(1e-10);
    }

    private static async Task<JsonElement> MatchRefusal(ShaftSplineRefusalRecord actual, string key, ShaftSplineRefusalKindRecord kind,
        string parameter, string nativeKind)
    {
        var (native, _) = await Read(key);
        var reason = native.GetProperty("refusal");
        await Assert.That(reason.GetProperty("type").GetString()).IsEqualTo(nativeKind);
        var refusal = RoundTrip(actual);
        await Assert.That(refusal.Kind).IsEqualTo(kind);
        await Assert.That(refusal.ParameterName).IsEqualTo(parameter);
        return reason;
    }

    private static Task<(JsonElement Record, IReadOnlyDictionary<string, double[]> Observations)> Read(string name) =>
        SolidCoreReference.ReadRecord(Fixture, Override, name);

    private static T RoundTrip<T>(T value) => JsonSerializer.Deserialize<T>(JsonSerializer.Serialize(value))!;
    private static int? OptionalInt(JsonElement value) => value.ValueKind == JsonValueKind.Null ? null : value.GetInt32();
    private static double Flag(bool value) => value ? 1 : 0;
    private static double[] Numbers(JsonElement array) => array.EnumerateArray().Select(value => value.GetDouble()).ToArray();
    private static double[] Numbers(JsonElement item, params string[] properties) => properties.Select(name => item.GetProperty(name).GetDouble()).ToArray();
    private static double[] Flatten(IEnumerable<Coordinate2> points) => points.SelectMany(point => new[] { point.X, point.Y }).ToArray();
    private static Task Match(double[] actual, double[] expected, string key) => SplineSpaceTests.Match(actual, expected, key);
    private static Task MatchPoint(Coordinate2 point, JsonElement native) => Match([point.X, point.Y], Numbers(native), "point");
    private static Task MatchPoints(IEnumerable<Coordinate2> points, JsonElement native, string key) =>
        Match(Flatten(points), native.EnumerateArray().SelectMany(Numbers).ToArray(), key);
}
