// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceNormalAngleTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly BrepFaceId First = new(0);

    [Test]
    [Arguments("plane-aligned", 0d, 0d, 2d, 0d)]
    [Arguments("plane-across", 1d, 0d, 0d, Math.PI / 2)]
    [Arguments("plane-away", 0d, 0d, -1d, Math.PI)]
    [Arguments("plane-zero", 0d, 0d, 0d, double.NaN)]
    public async Task Should_choose_the_outward_normal_from_a_portable_solid(string key, double x, double y, double z, double expected)
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3);
        var index = FindTop(body);
        var record = BrepConverter.ToRecord(body);
        var angle = BrepOperations.GetFaceNormalAngleEnclosure(record, index, new(x, y, z));
        var native = await Native(key);
        await Assert.That(angle.HasValue).IsEqualTo(native.Length > 0);
        if (angle is not { } interval)
            return;
        await Assert.That(interval.Min).IsLessThanOrEqualTo(expected);
        await Assert.That(interval.Max).IsGreaterThanOrEqualTo(expected);
        await Assert.That(interval.Length).IsLessThan(1e-9);
        await Overlap(interval, native[0], native[1]);
    }

    [Test]
    [Arguments("paraboloid-up")]
    [Arguments("paraboloid-across")]
    [Arguments("paraboloid-trimmed")]
    [Arguments("rational-net")]
    [Arguments("extrusion")]
    [Arguments("extrusion-swapped")]
    [Arguments("cylinder")]
    [Arguments("limiting-cone")]
    [Arguments("cone")]
    [Arguments("ring-torus")]
    [Arguments("sphere")]
    [Arguments("ball-cap")]
    [Arguments("ball-wrong-center")]
    [Arguments("spline-pole")]
    public async Task Should_enclose_both_orientations_over_the_proved_trim_domain(string key)
    {
        var (body, sampled, direction) = CreateSheet(key);
        var native = await Native(key == "limiting-cone" ? "cylinder" : key);
        ParameterInterval?[] angles = [body.GetFaceNormalAngleEnclosure(new BrepFaceUse(First, false), direction),
            body.GetFaceNormalAngleEnclosure(new BrepFaceUse(First, true), direction)];
        await Assert.That(angles[0].HasValue).IsEqualTo(native.Length > 0).Because(key);
        await Assert.That(angles[1].HasValue).IsEqualTo(native.Length > 0).Because(key);
        if (angles[0] is not { } primary || angles[1] is not { } opposite)
            return;
        var (near, far) = primary.Midpoint <= opposite.Midpoint ? (primary, opposite) : (opposite, primary);
        await Overlap(near, native[0], native[1]);
        await Overlap(far, native[2], native[3]);
        var support = body.GetFace(First).NurbsForm;
        var least = Math.PI;
        var most = 0d;
        for (var i = 0; i <= 10; i++)
        for (var j = 0; j <= 10; j++)
        {
            if (!support.TryEvaluateNormal(sampled.U.Evaluate(i / 10d), sampled.V.Evaluate(j / 10d), out var normal))
                continue;
            var angle = Math.Atan2(direction.Cross(normal).Length, direction.Dot(normal));
            least = Math.Min(least, angle);
            most = Math.Max(most, angle);
        }
        await Assert.That(primary.Min).IsLessThanOrEqualTo(least + 1e-11);
        await Assert.That(primary.Max).IsGreaterThanOrEqualTo(most - 1e-11);
        await Assert.That(opposite.Min).IsLessThanOrEqualTo(Math.PI - most + 1e-11);
        await Assert.That(opposite.Max).IsGreaterThanOrEqualTo(Math.PI - least - 1e-11);

        if (key.StartsWith("paraboloid", StringComparison.Ordinal))
        {
            var cap = Math.Atan((key == "paraboloid-trimmed" ? .25 : .5) * Math.Sqrt(2));
            if (key != "paraboloid-across")
                await Assert.That(near.Max).IsGreaterThanOrEqualTo(cap - 1e-11).And.IsLessThan(cap + .05);
            else
                await Assert.That(near.Min).IsGreaterThan(Math.PI / 2 - Math.Atan(.5) - .05);
        }
        if (key.StartsWith("extrusion", StringComparison.Ordinal))
            await Assert.That(near.Max).IsGreaterThanOrEqualTo(Math.PI / 4 - 1e-11).And.IsLessThan(Math.PI / 4 + .05);
    }

    [Test]
    [Arguments("whole-cylinder")]
    [Arguments("whole-sphere")]
    public async Task Should_decline_a_closed_radial_band_with_no_containing_nappe(string key)
    {
        var body = key == "whole-cylinder" ? BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20)
            : BrepPrimitives.CreateSphere(Frame3d.Identity, 5);
        await Assert.That((await Native(key)).Length).IsEqualTo(0);
        var count = 0;
        for (var i = 0; i < body.Faces.Length; i++)
        {
            if (body.GetFace(new(i)).SurfaceLabel is not (CylinderFaceLabel or SphereFaceLabel))
                continue;
            count++;
            await Assert.That(body.GetFaceNormalAngleEnclosure(new BrepFaceId(i), X)).IsNull();
        }
        await Assert.That(count).IsGreaterThan(0);
    }

    [Test]
    public async Task Should_report_invalid_record_arguments_and_cancellation()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3);
        var record = BrepConverter.ToRecord(body);
        await Assert.That(() => BrepOperations.GetFaceNormalAngleEnclosure(record, FindTop(body), new(double.NaN, 0, 0)))
            .Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.GetFaceNormalAngleEnclosure(record, body.Faces.Length, Z))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.GetFaceNormalAngleEnclosure(First, Z, new CancellationToken(true)))
            .Throws<OperationCanceledException>();
    }

    private static (Brep Body, Bounds2d UV, Vector3d Direction) CreateSheet(string key)
    {
        if (key.StartsWith("paraboloid", StringComparison.Ordinal) || key == "rational-net")
        {
            var surface = Paraboloid(key == "rational-net");
            var domain = key == "paraboloid-trimmed" ? new Bounds2d(.25, .25, .75, .75) : surface.ActiveSurfaceBounds;
            var sheet = BrepPrimitives.CreateSurfaceSheet(surface, domain);
            if (key == "paraboloid-trimmed")
            {
                // The UV loops supply the cut even when the authored face's rectangle is the full support.
                var faces = sheet.Faces.ToArray();
                faces[0] = new(surface, faces[0].Loops.ToArray(), faces[0].FirstSideIsReversed);
                sheet = new(sheet.Vertices.ToArray(), sheet.Edges.ToArray(), sheet.Loops.ToArray(), faces,
                    sheet.Shells.ToArray(), sheet.Regions.ToArray(), sheet.Tolerance);
            }
            return (sheet, domain, key == "paraboloid-across" ? X : Z);
        }
        if (key.StartsWith("extrusion", StringComparison.Ordinal))
        {
            var profile = new BSplineCurve(2, [new(-.5, .25, 0), new(0, -.25, 0), new(.5, .25, 0)], [0, 0, 0, 2, 2, 2]);
            var mapped = new LinearExtrusionSurface3d(profile, Z).ToMappedSplineForm(new(0, 0, 2, 1), key.EndsWith("swapped", StringComparison.Ordinal));
            return (BrepPrimitives.CreateRectangularSplineSheet(mapped.Spline, mapped.FaceLabel), mapped.SplineDomain, Y);
        }
        if (key is "ball-cap" or "ball-wrong-center" or "spline-pole")
        {
            var center = new Point3d(.5, -1, 2);
            var frame = Frame3d.Identity.Translate(center.OffsetFrom(default));
            var form = SurfaceSplineForm.CreateOnOwnArcs(new SphereFaceLabel(frame, 1.5), new(Math.PI / 2, .3 * Math.PI, Math.PI, Math.PI / 2));
            var label = key == "spline-pole" ? (IBrepFaceLabel?)null : new BallPatchLabel(
                key == "ball-wrong-center" ? center.Along(X, .1) : center, 1.5);
            var cap = BrepPrimitives.CreateSurfaceSheetCore(form.Spline.Extract(form.ModeledDomain), null, label,
                1e-6, firstSideIsReversed: false, mass: null, out _);
            return (cap, cap.GetFace(First).Surface.ActiveSurfaceBounds, Z);
        }

        (IBrepFaceLabel Label, Bounds2d Domain, Vector3d Axis) analytic = key switch
        {
            "cylinder" => (new CylinderFaceLabel(Frame3d.Identity, 8), new(0, 0, 24 * Math.PI / 180, 1), Y),
            "limiting-cone" => (new ConeFaceLabel(Frame3d.Identity, 8, 0), new(0, 0, 24 * Math.PI / 180, 1), Y),
            "cone" => (new ConeFaceLabel(Frame3d.Identity, 8, Math.PI / 30), new(0, 0, .06 * Math.Tau, 1), Y),
            "ring-torus" => (new TorusFaceLabel(Frame3d.Identity, 4, 1.5, 0), new(0, 0, .025 * Math.Tau, .04 * Math.Tau), Z),
            "sphere" => (new SphereFaceLabel(Frame3d.Identity, 5), new(0, -.05 * Math.PI, .06 * Math.Tau, .05 * Math.PI), Z),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var body = BrepPrimitives.CreateSurfaceSheet(SurfaceSplineForm.CreateOnOwnArcs(analytic.Label, analytic.Domain));
        return (body, body.GetFace(First).Surface.ActiveSurfaceBounds, analytic.Axis);
    }

    private static BSplineSurface Paraboloid(bool rational)
    {
        double[] x = [-.25, 0, .25];
        double[] z = [.0625, -.0625, .0625];
        var controls = new Point3d[9];
        var weights = rational ? new double[9] : [];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        {
            controls[3 * i + j] = new(x[i], x[j], z[i] + z[j]);
            if (rational)
                weights[3 * i + j] = i == 1 || j == 1 ? 1.3 : 1;
        }
        return new(2, 2, controls, [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1], weights);
    }

    private static int FindTop(Brep body) => Array.FindIndex(body.Faces.ToArray(), face =>
        face.NurbsForm.ControlPoints.ToArray().All(point => point.Z == 3));

    private static async Task<double[]> Native(string key) =>
        (await SolidCoreReference.ReadObservations("face_normal_angles", "TEDTOOLKIT_FACE_NORMAL_ANGLES_REFERENCE"))[key];

    private static async Task Overlap(ParameterInterval range, double nativeLo, double nativeHi)
    {
        await Assert.That(range.Min).IsGreaterThanOrEqualTo(0);
        await Assert.That(range.Max).IsLessThanOrEqualTo(Math.PI);
        await Assert.That(range.Min).IsLessThanOrEqualTo(nativeHi);
        await Assert.That(range.Max).IsGreaterThanOrEqualTo(nativeLo);
    }
}
