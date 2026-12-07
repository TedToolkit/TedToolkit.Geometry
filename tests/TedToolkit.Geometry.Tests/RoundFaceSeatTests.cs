using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class RoundFaceSeatTests
{
    private static readonly CylindricalFaceRecord Face = new(new(1, -3, 4), new(0, 0, -1), 5, -3, 7);
    private static readonly Coordinate3 Pick = new(7, 5, -2);
    private static readonly Coordinate3 NearStart = new(1, -3, 7);
    private static readonly FrameRecord Plane = new(new(2, 3, 4), new(0, 1, 0), new(0, 0, 1));
    private static readonly double Diagonal = 1 / Math.Sqrt(2);
    private static readonly double AllAxes = 1 / Math.Sqrt(3);

    [Test]
    [Arguments("angle-tie-z")]
    [Arguments("angle-tie-x")]
    [Arguments("angle-y")]
    [Arguments("angle-zero-axis")]
    public async Task Should_pick_the_world_reference_and_orient_the_axis(string key)
    {
        Vector3d axis = key switch
        {
            "angle-tie-z" => new(AllAxes, -AllAxes, -AllAxes),
            "angle-tie-x" => new(-Diagonal, Diagonal, 0),
            "angle-y" => new(0, -1, 0),
            _ => default,
        };
        await Assert.That(RoundFaceSeatGeometry.TryGetAngleZero(axis, out var zero, out var oriented)).IsTrue();
        await Match(key, [zero.X, zero.Y, zero.Z, oriented.X, oriented.Y, oriented.Z]);
    }

    [Test]
    public async Task Should_measure_radial_distance_and_choose_ends_without_clipping_the_cylinder()
    {
        await Match("radial-and-ends", [
            RoundFaceSeatOperations.DistanceToCylinder(Face, new(7, 5, 900)),
            RoundFaceSeatOperations.DistanceToCylinder(Face, NearStart),
            Flag(RoundFaceSeatOperations.IsNearerStart(Face, Pick)),
            Flag(RoundFaceSeatOperations.IsNearerStart(Face, new(1, -3, 2))),
            Flag(RoundFaceSeatOperations.IsNearerStart(Face, NearStart)),
        ]);
    }

    [Test]
    [Arguments("seat-near-pick")]
    [Arguments("seat-explicit-start")]
    [Arguments("seat-on-axis")]
    [Arguments("seat-oblique")]
    public async Task Should_locate_the_seat_and_round_trip_its_plane_and_pick(string key)
    {
        var face = key == "seat-oblique" ? Face with { AxisDirection = new(-Diagonal, 0, -Diagonal) } : Face;
        var copy = JsonSerializer.Deserialize<CylindricalFaceRecord>(JsonSerializer.Serialize(face));
        await Assert.That(RoundFaceConverter.ToRecord(RoundFaceConverter.ToKernel(copy))).IsEqualTo(face);
        var pick = key == "seat-on-axis" ? NearStart : Pick;
        await Assert.That(RoundFaceSeatOperations.TryCreateSeat(face, pick, key == "seat-explicit-start" ? NearStart : null,
            out var seat, out var refusal)).IsTrue();
        await Assert.That(refusal).IsEqualTo(RoundFaceSeatRefusal.None);
        var restored = JsonSerializer.Deserialize<RoundFaceSeatRecord>(JsonSerializer.Serialize(seat));
        await Match(key, [.. Xyz(restored.Frame.Origin), .. Xyz(restored.Frame.XAxis), .. Xyz(restored.Frame.YAxis),
            restored.Inward, restored.Room, .. Xyz(restored.ReferencePoint)]);
        await Assert.That(RoundFaceConverter.ToRecord(RoundFaceConverter.ToKernel(restored))).IsEqualTo(seat);
        if (key == "seat-near-pick")
        {
            var far = RoundFaceOperations.GetFarEnd(seat);
            await Assert.That(far.Frame.Origin).IsEqualTo(NearStart);
            await Assert.That(far.Inward).IsEqualTo(-seat.Inward);
        }
    }

    [Test]
    [Arguments("seat-no-direction", RoundFaceSeatRefusal.NoDirection)]
    [Arguments("seat-no-plane", RoundFaceSeatRefusal.NoPlane)]
    [Arguments("seat-nonfinite-origin", RoundFaceSeatRefusal.NoPlane)]
    [Arguments("seat-no-radius", RoundFaceSeatRefusal.NoSize)]
    [Arguments("seat-reversed-stations", RoundFaceSeatRefusal.NoSize)]
    public async Task Should_distinguish_the_seat_refusals(string key, RoundFaceSeatRefusal expected)
    {
        var face = key switch
        {
            "seat-no-direction" => Face with { AxisDirection = new(double.NaN, 0, 0) },
            "seat-no-plane" => Face with { AxisDirection = default },
            "seat-nonfinite-origin" => Face with { AxisPoint = new(0, double.PositiveInfinity, 0) },
            "seat-no-radius" => Face with { Radius = 0 },
            _ => Face with { Start = Face.End, End = Face.Start },
        };
        await Assert.That(RoundFaceSeatOperations.TryCreateSeat(face, Pick, null, out var seat, out var refusal)).IsFalse();
        await Assert.That(seat).IsEqualTo(default(RoundFaceSeatRecord));
        await Assert.That(refusal).IsEqualTo(expected);
        await Match(key, [(double)refusal]);
    }

    [Test]
    public async Task Should_get_the_shaft_and_bore_candidates_in_the_nearest_end_plane()
    {
        await Match("shaft-candidates", RoundFaceSeatOperations.GetStartCandidates(Face, Pick, false).SelectMany(Xyz).ToArray());
        await Match("bore-candidates", RoundFaceSeatOperations.GetStartCandidates(Face, NearStart, true).SelectMany(Xyz).ToArray());
        await Match("candidates-no-direction", [Flag(!RoundFaceSeatOperations.GetStartCandidates(
            Face with { AxisDirection = new(double.NaN, 0, 0) }, Pick, false).IsEmpty)]);
    }

    [Test]
    public async Task Should_move_radially_and_map_world_coordinates_into_the_authored_axes()
    {
        var placement = new Transform3d(new(2, 3, 4), new(0, 1, 0), new(0, 0, 1));
        var normal = RoundFaceSeatGeometry.GetNormal(placement);
        await Match("normal", [normal.X, normal.Y, normal.Z]);
        await Match("move-radially", [.. Xyz(RoundFaceSeatOperations.MoveRadially(Plane, new(9, 6, 8), -2)),
            .. Xyz(RoundFaceSeatOperations.MoveRadially(Plane, new(9, 3, 4), 8))]);
        var affine = Plane with { XAxis = new(0, 2, 0), YAxis = new(0, 1, 3) };
        await Assert.That(RoundFaceSeatOperations.TryGetWorldToFrame(affine, out var inverse)).IsTrue();
        var matrix = new double[16];
        inverse.CopyRowVectorMatrixTo(matrix);
        await Match("frame-map", matrix);
        await Match("frame-refusals", [Flag(RoundFaceSeatOperations.TryGetWorldToFrame(Plane with { YAxis = new(0, 2, 0) }, out _)),
            Flag(RoundFaceSeatOperations.TryGetWorldToFrame(Plane with { Origin = new(double.PositiveInfinity, 3, 4) }, out _))]);
    }

    [Test]
    public async Task Should_match_the_axis_chord_and_outline_measurements()
    {
        Coordinate3 origin = new(2, 3, 4), axis = new(0, 0, 1), direction = new(1, 0, 0), end = new(5, 7, 16);
        var line = RoundFaceSeatOperations.GetAxisGap(origin, axis, new(5, 7, 1e9), direction);
        var degenerate = RoundFaceSeatOperations.GetAxisGap(origin, default, end, direction);
        var chord = RoundFaceSeatOperations.GetChordGap(axis, origin, end);
        await Match("gaps", [line.Lean, line.Distance, degenerate.Lean, degenerate.Distance, chord.Length, chord.Lean,
            RoundFaceSeatOperations.DistanceBetween(new(1, -3), new(5, 0))]);
        Coordinate3 distant = new(9, 1e200, 4);
        var large = RoundFaceSeatOperations.GetChordGap(axis, default, distant);
        var tiny = RoundFaceSeatOperations.GetChordGap(axis, default, new(1e-200, 0, 0));
        await Match("length-limits", [Flag(double.IsPositiveInfinity(RoundFaceSeatOperations.DistanceToCylinder(Face, distant))),
            Flag(double.IsPositiveInfinity(large.Length)), Flag(double.IsPositiveInfinity(large.Lean)), tiny.Length, tiny.Lean,
            RoundFaceSeatOperations.MoveRadially(Plane, distant, 1e200).Y / distant.Y]);
        await Assert.That(tiny.Length).IsEqualTo(0);
        await Assert.That(tiny.Lean).IsEqualTo(0);
    }

    [Test]
    public async Task Should_match_the_turn_sense_and_inward_rules()
    {
        Coordinate3 lo = new(1, 9, -2), hi = new(5, 13, 2), tie = new(2, 4, 4), indeterminate = new(double.NaN, -3, -4);
        var angle = Math.PI / 4;
        await Match("angular-placement", [RoundFaceSeatOperations.GetCenterAngle(Plane, lo, hi),
            Flag(RoundFaceSeatOperations.IsTurnedBack(Plane, lo, hi, 0, angle)),
            Flag(RoundFaceSeatOperations.IsTurnedBack(Plane, lo, hi, 0, -angle)),
            Flag(RoundFaceSeatOperations.IsTurnedBack(Plane, tie, tie, 0, angle)),
            RoundFaceSeatGeometry.GetCopyTurn(-3, 3, false), RoundFaceSeatGeometry.GetCopyTurn(-3, 3, true),
            RoundFaceSeatGeometry.GetInwardQuarterTurn(-1, false), RoundFaceSeatGeometry.GetInwardQuarterTurn(-1, true)]);
        double[] turns = [.0009, .0011, Math.PI, angle, double.NaN];
        await Match("turn-threshold", [.. turns.Select(turn => Flag(RoundFaceSeatGeometry.DistinguishesTurnSense(0, turn)))]);
        await Match("inward", [Flag(RoundFaceSeatOperations.IsInward(Plane, 1, lo, hi)), Flag(RoundFaceSeatOperations.IsInward(Plane, -1, lo, hi)),
            Flag(RoundFaceSeatOperations.IsInward(Plane, 1, new(1, 0, 0), new(3, 8, 9))),
            Flag(RoundFaceSeatOperations.IsInward(Plane, 1, indeterminate, indeterminate)),
            Flag(RoundFaceSeatOperations.IsInward(Plane, -1, indeterminate, hi))]);
    }

    private static double Flag(bool value) => value ? 1 : 0;
    private static double[] Xyz(Coordinate3 point) => [point.X, point.Y, point.Z];

    private static async Task Match(string key, double[] actual)
    {
        var native = await SolidCoreReference.ReadObservations("round_face_seats", "TEDTOOLKIT_ROUND_FACE_SEATS_REFERENCE");
        await SplineSpaceTests.Match(actual, native[key], key);
    }
}
