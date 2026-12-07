using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceControlNetEditTests
{
    private const double Tolerance = 1e-7;
    private static readonly double[] Clamped = [0, 0, 0, .5, 1, 1, 1];
    private static readonly double[] Unclamped = [-1, -.5, 0, .5, 1, 1.5, 2];
    private static readonly Vector3d Delta = new(.125, -.25, .5);
    private static readonly SurfaceControlFalloff Linear = new(2);
    private static readonly SurfaceControlFalloff Smooth = new(2, SurfaceControlFalloffShape.Smooth);

    [Test]
    [Arguments("open", false, false, false, 0, true, false, Tolerance)]
    [Arguments("double-seam", true, true, false, 0, true, true, Tolerance)]
    [Arguments("seam-pole", true, false, true, 0, true, true, Tolerance)]
    [Arguments("unclamped", true, false, true, 0, false, true, Tolerance)]
    [Arguments("near-seam", true, false, false, .0001, true, false, .0002)]
    [Arguments("outside-seam", true, false, false, .0001, true, false, .00005)]
    public async Task Should_find_ordered_ties_on_clamped_boundaries(string name, bool closeU, bool closeV, bool pole, double gap,
        bool clamped, bool rational, double tolerance)
    {
        var surface = Grid(closeU, closeV, pole, gap, clamped, rational);
        var native = (await CurvatureSampleReference.Read())[$"surface-cv-{name}"];
        await CheckValues(EncodeTies(surface.GetTiedControlPoints(tolerance)), native, 0);
    }

    [Test]
    [Arguments("point")]
    [Arguments("row")]
    [Arguments("column")]
    [Arguments("hard")]
    public async Task Should_match_the_native_influence_table(string selection)
    {
        var surface = Grid();
        var actual = selection switch
        {
            "point" => surface.GetControlPointInfluences([new(0, 1), new(3, 3), new(0, 1)], Smooth),
            "row" => surface.GetControlLineInfluences(SurfaceParameterAxis.U, [0, 3], Linear),
            "column" => surface.GetControlLineInfluences(SurfaceParameterAxis.V, [0], Smooth),
            "hard" => surface.GetControlPointInfluences([new(1, 2)]),
            _ => throw new ArgumentOutOfRangeException(nameof(selection)),
        };
        await CheckValues(actual, (await CurvatureSampleReference.Read())[$"surface-cv-{selection}-falloff"], 1e-15);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_edit_a_portable_rational_spline_and_round_trip_the_result(bool softSelection)
    {
        var original = Grid(rational: true);
        var record = (SplineSurfaceRecord)SurfaceConverter.ToRecord(original);
        var moved = softSelection
            ? SurfaceOperations.MoveControlLines(record, SurfaceParameterAxis.U, [0, 3], Delta, Linear, Tolerance)
            : SurfaceOperations.SetControlPoints(record, [new(new(1, 2), new(1, 2, 1)), new(new(3, 3), new(3, 3, 1))], Tolerance);
        var restored = (BSplineSurface)SurfaceConverter.ToKernel(
            JsonSerializer.Deserialize<SurfaceRecord>(JsonSerializer.Serialize<SurfaceRecord>(moved))!);
        var reference = (await CurvatureSampleReference.Read())[$"surface-cv-open-{(softSelection ? "displaced" : "absolute")}"];
        await CheckValues(EncodeNet(restored), reference, 2e-12);
        await CheckRepresentation(original, restored);
        await Assert.That(original.ControlPoints[6]).IsEqualTo(new Point3d(1, 2, .125));
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_edit_the_pinned_sphere_net_without_opening_its_seam_or_splitting_its_pole(bool softSelection)
    {
        var reference = await CurvatureSampleReference.Read();
        var original = ReadSphereSpline(reference);
        var record = (SplineSurfaceRecord)SurfaceConverter.ToRecord(original);
        await CheckValues(EncodeTies(SurfaceOperations.GetTiedControlPoints(record, Tolerance)),
            reference["surface-cv-sphere-original"][(3 + 3 * original.ControlPoints.Length + original.Weights.Length)..], 0);
        var moved = softSelection
            ? SurfaceOperations.MoveControlPoints(record, [new(0, 0), new(1, 2)], Delta, Smooth, Tolerance)
            : SurfaceOperations.SetControlPoints(record, [new(new(0, 0), new(0, 0, -4)), new(new(3, 0), new(.125, -.25, -5))], Tolerance);
        var edited = (BSplineSurface)SurfaceConverter.ToKernel(moved);
        await CheckValues(EncodeNet(edited), reference[$"surface-cv-sphere-{(softSelection ? "displaced" : "absolute")}"], 2e-12);
        await CheckRepresentation(original, edited);
        var (u0, u1) = edited.DomainU;
        var (v0, v1) = edited.DomainV;
        var expectedPole = new Point3d(.125, -.25, softSelection ? -4.5 : -5);
        for (var i = 0; i <= 16; i++)
        {
            var u = u0 + (u1 - u0) * i / 16;
            var v = v0 + (v1 - v0) * i / 16;
            await Assert.That(edited.Evaluate(u, v0).OffsetFrom(expectedPole).Length).IsLessThan(2e-12);
            await Assert.That(edited.Evaluate(u0, v).OffsetFrom(edited.Evaluate(u1, v)).Length).IsLessThan(2e-12);
        }
    }

    [Test]
    public async Task Should_refuse_invalid_indices_and_portable_coordinates()
    {
        var surface = Grid(rational: true);
        var record = (SplineSurfaceRecord)SurfaceConverter.ToRecord(surface);
        var native = (await CurvatureSampleReference.Read())["surface-cv-invalid"];
        await CheckValues(native, [1, 1, 1, 1, 1, 1], 0);
        await Assert.That(() => surface.GetControlPointInfluences([], Smooth)).Throws<ArgumentException>();
        await Assert.That(() => surface.GetControlLineInfluences(SurfaceParameterAxis.U, [4], Smooth)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.GetControlLineInfluences(SurfaceParameterAxis.V, [4], Smooth)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceOperations.SetControlPoints(record, [new(new(4, 0), default)])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceOperations.SetControlPoints(record, [new(new(0, 0), new(1e9 + 1, 0, 0))])).Throws<ArgumentException>();
        await Assert.That(() => SurfaceOperations.MoveControlLines(record, SurfaceParameterAxis.U, [3], new(1e9, 0, 0))).Throws<ArgumentException>();
        await Assert.That(() => surface.GetControlPointInfluences([new(0, 0)], new(-1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.GetTiedControlPoints(double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(surface.WithControlPointMoves([])).IsSameReferenceAs(surface);
    }

    internal static BSplineSurface Grid(bool closeU = false, bool closeV = false, bool pole = false, double gap = 0,
        bool clamped = true, bool rational = false)
    {
        var controls = new Point3d[16];
        var weights = rational ? new double[16] : [];
        for (var i = 0; i < 4; i++)
        for (var j = 0; j < 4; j++)
        {
            var u = closeU && i == 3 ? 0 : i;
            var v = closeV && j == 3 ? 0 : j;
            controls[4 * i + j] = pole && j == 0 ? new(0, 0, -2) : new(u + (i == 3 ? gap : 0), v, u * v * .0625);
            if (rational)
                weights[4 * i + j] = 1 + (i + j) % 3 * .25;
        }
        return BSplineSurface.CreateUnclamped(2, 2, controls, clamped ? Clamped : Unclamped, Clamped, weights);
    }

    internal static BSplineSurface ReadSphereSpline(IReadOnlyDictionary<string, double[]> reference)
    {
        var data = reference["surface-cv-sphere-original"];
        var controls = new Point3d[(int)data[0] * (int)data[1]];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(data[3 + 3 * i], data[4 + 3 * i], data[5 + 3 * i]);
        var knots = reference["surface-cv-sphere-knots"];
        var split = 1 + (int)knots[0];
        return BSplineSurface.CreateUnclamped(2, 2, controls, knots.AsSpan(1, split - 1), knots.AsSpan(split),
            data.AsSpan(3 + 3 * controls.Length, (int)data[2]));
    }

    internal static double[] EncodeNet(BSplineSurface surface) =>
        [surface.ControlPointCountU, surface.ControlPointCountV, surface.Weights.Length,
            .. surface.ControlPoints.ToArray().SelectMany(p => new[] { p.X, p.Y, p.Z }),
            .. surface.Weights, .. EncodeTies(surface.GetTiedControlPoints(Tolerance))];

    private static double[] EncodeTies(ImmutableArray<ImmutableArray<SurfaceControlPointIndex>> groups) =>
        [groups.Length, .. groups.SelectMany(group => new[] { (double)group.Length }.Concat(
            group.SelectMany(index => new[] { (double)index.U, index.V })))];

    private static async Task CheckRepresentation(BSplineSurface original, BSplineSurface edited)
    {
        await Assert.That(edited.DegreeU).IsEqualTo(original.DegreeU);
        await Assert.That(edited.DegreeV).IsEqualTo(original.DegreeV);
        await Assert.That(edited.KnotsU.SequenceEqual(original.KnotsU)).IsTrue();
        await Assert.That(edited.KnotsV.SequenceEqual(original.KnotsV)).IsTrue();
        await Assert.That(edited.Weights.SequenceEqual(original.Weights)).IsTrue();
    }

    internal static async Task CheckValues(double[] actual, double[] expected, double tolerance)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(Math.Abs(actual[i] - expected[i])).IsLessThanOrEqualTo(tolerance).Because($"observation {i}");
    }
}
