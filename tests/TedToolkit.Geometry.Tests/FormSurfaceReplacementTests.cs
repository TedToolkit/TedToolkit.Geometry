using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormSurfaceReplacementTests
{
    private const double Tolerance = 1e-6;
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly Coordinate3 Z = new(0, 0, 1);
    private static readonly FrameRecord Opening = new(default, X, Y);
    private static readonly FrameRecord Right = new(X, Y, Z);
    private static readonly Plane3d Top = new(default, new(0, 0, 1));
    private static readonly ImmutableArray<double> LinearKnots = [0, 0, 1, 1];
    private static readonly PlaneSurfaceRecord OpeningSurface = new(default, X, Y);
    private static readonly FormSurfaceReplacementFaceRecord Base = new(OpeningSurface,
        [Point(0, 0, 0), Point(1, 0, 0), Point(1, 1, 0), Point(0, 1, 0)], true, 4);

    [Test]
    public async Task Should_match_native_positive_weight_hulls_and_support_side_checks()
    {
        var native = await ReadNative();
        var spline = (HomogeneousBSplineSurface)SurfaceConverter.ToKernel(Ribbon(-1, 0).Surface);
        var face = new FaceReplacementSupport3d(spline, default, false, 4);
        await Assert.That(FormSurfaceReplacement3d.TryProject(spline.ControlPoints, out var hull)).IsTrue();
        await Assert.That(FormSurfaceReplacement3d.TryGetMaximumHeight(face, Top, out var height)).IsTrue();
        var lower = Top with { Normal = new(0, 0, -1) };
        await SplineSpaceTests.Match([
            height,
            Flag(FormSurfaceReplacement3d.Inside(hull, [Top], 0)),
            Flag(FormSurfaceReplacement3d.StrictlyInside(spline, hull, [Top], 1e-9)),
            Flag(FormSurfaceReplacement3d.Coplanar(hull, Top, 1e-9)),
            Flag(!FormSurfaceReplacement3d.Inside(hull, [lower], 1e-9)),
            Flag(!FormSurfaceReplacement3d.TryProject([], out _)),
            Flag(!FormSurfaceReplacement3d.TryProject([default], out _)),
            Flag(!FormSurfaceReplacement3d.TryProject([new(new(double.NaN, 0, 0), 1)], out _)),
            Flag(!FormSurfaceReplacement3d.TryProject([new(new(1, 2, 3), 1e-12)], out _)),
        ], native["support-hulls"], "signed support");
        await Assert.That(FormSurfaceReplacement3d.StrictlyInside(spline,
            [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [Top], 1e-9)).IsFalse();
        await Assert.That(FormSurfaceReplacement3d.StrictlyInside(spline, [default], [], 0)).IsFalse();
    }

    [Test]
    public async Task Should_enclose_the_affine_revolution_against_three_native_planes()
    {
        var native = await ReadNative();
        var profile = new HomogeneousBSplineCurve(1, [new(new(3, -1, 2), 1), new(new(8, -2, 10), 2)], LinearKnots.AsSpan());
        var revolution = new PlacedRevolutionSurface3d(profile, new(1, -1, 0), new(0, 0, 7),
            new(new(4, -2, 3), new(2, 0, .75), new(.5, 1, 0), new(0, -.25, 1.5)), profileParameterFirst: true);
        var face = new FaceReplacementSupport3d(revolution, default, false, 4);
        Plane3d[] planes = [Top, Top with { Normal = new(0, 0, -1) }, new(new(2, 0, 0), new(1, 0, 0))];
        var heights = new double[planes.Length];
        for (var i = 0; i < planes.Length; i++)
        {
            var plane = planes[i];
            await Assert.That(FormSurfaceReplacement3d.TryGetMaximumHeight(face, plane, out heights[i])).IsTrue();
            var largestSample = double.NegativeInfinity;
            for (var station = 0; station <= 8; station++)
                for (var angle = 0; angle < 256; angle++)
                    largestSample = Math.Max(largestSample,
                        plane.GetSignedDistanceTo(revolution.Evaluate(station / 8d, angle * Math.Tau / 256)));
            await Assert.That(largestSample).IsLessThanOrEqualTo(heights[i] + 1e-12);
            await Assert.That(heights[i] - largestSample).IsLessThan(.002);
        }
        await SplineSpaceTests.Match(heights, native["affine-revolution"], "affine revolution support");
    }

    [Test]
    [Arguments("add-spline")]
    [Arguments("add-wrong-side")]
    [Arguments("add-flat-span")]
    [Arguments("add-fully-above")]
    [Arguments("reject-tolerance")]
    [Arguments("cut-contact")]
    [Arguments("cut-no-contact")]
    [Arguments("cut-opening-contact")]
    [Arguments("cut-double-contact")]
    [Arguments("cut-protrudes")]
    [Arguments("cut-closed-spline")]
    [Arguments("reject-edge-budget")]
    public async Task Should_match_native_contact_order_and_refusals_from_portable_face_supports(string name)
    {
        var native = await ReadNative();
        FrameRecord[]? walls = name.StartsWith("cut-", StringComparison.Ordinal) ? [Opening, Right] : null;
        FormSurfaceReplacementFaceRecord[] skin = name switch
        {
            "add-spline" => [Ribbon(0, 1)],
            "add-wrong-side" => [Ribbon(0, -1)],
            "add-flat-span" => [Ribbon(1, 0, 0, 0)],
            "add-fully-above" => [Ribbon(1, 0, 1, 2)],
            "reject-tolerance" => [],
            "cut-contact" => [Wall(1, -.5), Ribbon(-1, -.5), Wall(1, -.25)],
            "cut-no-contact" => [Ribbon(-1, 0)],
            "cut-opening-contact" => [Base],
            "cut-double-contact" => [Wall(1, -.5)],
            "cut-protrudes" => [Wall(1.01, -.5)],
            "cut-closed-spline" => [Ribbon(-1, -.5) with { Closed = true }],
            _ => [Ribbon(1, 2) with { EdgeCount = 16_385 }],
        };
        if (name == "cut-double-contact")
            walls = [Opening, Right, Right];
        var portable = JsonSerializer.Deserialize<FormSurfaceReplacementFaceRecord[]>(JsonSerializer.Serialize(skin))!;
        var accepted = FormSurfaceReplacementOperations.TryGetContacts(0, Opening, walls, 2,
            name == "reject-tolerance" ? 1e-10 : Tolerance, [Base], portable, out var contacts);
        var result = new List<double> { Flag(accepted) };
        if (accepted)
        {
            result.Add(contacts.Count);
            foreach (var (wall, faces) in contacts)
            {
                result.AddRange([wall, faces.Length]);
                result.AddRange(faces.Select(face => (double)face));
            }
        }
        await SplineSpaceTests.Match(result.ToArray(), native[name], name);
        if (!accepted)
            await Assert.That(contacts.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_refuse_a_closed_control_net_and_a_nonlinear_base_before_consuming_more_faces()
    {
        var closed = new SplineSurfaceRecord(1, 1, [new(.25, 0, -1), new(.25, 1, -1), new(.5, 0, -.5),
            new(.5, 1, -.5), new(.25, 0, -1), new(.25, 1, -1)], [0, 0, .5, 1, 1], LinearKnots, []);
        var walls = new[] { Opening, Right };
        var enumerated = 0;
        IEnumerable<FormSurfaceReplacementFaceRecord> Skin()
        {
            enumerated++;
            yield return new(closed, [], false, 4);
            enumerated++;
            yield return Ribbon(-1, -.5);
        }
        await Assert.That(FormSurfaceReplacementOperations.TryGetContacts(0, Opening, walls, 2, Tolerance,
            [Base with { HasLinearLoop = false }], Skin(), out _)).IsFalse();
        await Assert.That(enumerated).IsEqualTo(0);
        await Assert.That(FormSurfaceReplacementOperations.TryGetContacts(0, Opening, walls, 2, Tolerance,
            [Base], Skin(), out _)).IsFalse();
        await Assert.That(enumerated).IsEqualTo(1);
    }

    private static FormSurfaceReplacementFaceRecord Ribbon(params double[] level)
    {
        var controls = ImmutableArray.CreateBuilder<HomogeneousCoordinate3>(level.Length * 2);
        for (var i = 0; i < level.Length; i++)
            for (var j = 0; j < 2; j++)
            {
                var weight = 1 + i * .5 + j * .25;
                controls.Add(new(new(weight * (.25 + .125 * i), weight * j, weight * level[i]), weight));
            }
        var u = level.Length == 2 ? LinearKnots : [0, 0, .5, .5, 1, 1];
        return new(new HomogeneousSplineSurfaceRecord(1, 1, controls.MoveToImmutable(), u, LinearKnots), [], false, 4);
    }

    private static FormSurfaceReplacementFaceRecord Wall(double x, double upper) =>
        new(new PlaneSurfaceRecord(new(x, 0, 0), Y, Z),
            [Point(x, 0, -1), Point(x, 1, -1), Point(x, 1, upper), Point(x, 0, upper)], true, 4);

    private static HomogeneousCoordinate3 Point(double x, double y, double z) => new(new(x, y, z), 1);
    private static double Flag(bool value) => value ? 1 : 0;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("form_surface_replacement", "TEDTOOLKIT_FORM_SURFACE_REPLACEMENT_REFERENCE");
}
