namespace TedToolkit.Geometry.Tests;

internal sealed class BrepVolumeEnclosureTests
{
    [Test]
    [Arguments("sound-box")]
    [Arguments("sound-reversed")]
    [Arguments("sound-cylinder")]
    [Arguments("sound-sheet")]
    [Arguments("sound-empty")]
    [Arguments("sound-point")]
    public async Task Should_match_the_result_soundness_of_solid_and_nonsolid_inputs(string key)
    {
        var native = (await SolidCoreReference.ReadObservations("body_queries", "TEDTOOLKIT_BODY_QUERIES_REFERENCE"))[key];
        var body = key switch
        {
            "sound-reversed" => ReverseSides(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4)),
            "sound-cylinder" => BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3),
            "sound-sheet" => BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2),
            "sound-empty" => new Brep([], [], [], [], [], [new(true, [])]),
            "sound-point" => new Brep([new(new(1, 2, 3))], [], [], [], [new(new(0), [], [], new(0))], [new(true, [new(0)])]),
            _ => BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4),
        };

        var report = body.CheckSoundness();
        await Assert.That(report.Validation.IsValid).IsEqualTo(native[0] == 1);
        await Assert.That(report.IsManifoldSolid).IsEqualTo(native[1] == 1);
        await Assert.That(report.IsFaceless).IsEqualTo(native[2] == 1);
        var sign = native[3] switch
        {
            1 => BrepVolumeSign.Positive,
            -1 => BrepVolumeSign.Negative,
            0 => BrepVolumeSign.Undecided,
            _ => (BrepVolumeSign?)null,
        };
        await Assert.That(report.VolumeEnclosure?.Sign).IsEqualTo(sign);
        await Assert.That(report.IsSound).IsEqualTo(native[4] == 1);
        await Assert.That(report.IsSoundResult(inputWasManifoldSolid: true)).IsEqualTo(native[5] == 1);
    }

    [Test]
    [Arguments("sound-box")]
    [Arguments("sound-reversed")]
    [Arguments("sound-open")]
    public async Task Should_combine_geometric_validation_with_certified_volume_for_manifold_solids(string model)
    {
        var native = await SolidCoreReference.ReadObservations("topology_copy_and_closure", "TEDTOOLKIT_TOPOLOGY_COPY_AND_CLOSURE_REFERENCE");
        var expected = native[model];
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var body = model switch
        {
            "sound-reversed" => ReverseSides(box),
            "sound-open" => box.RemoveFaces([new(0)]),
            _ => box,
        };
        var result = body.CheckSoundness();
        await Assert.That(result.Validation.IsValid).IsEqualTo(expected[0] == 1);
        var mismatches = result.Validation.Findings.Where(finding => finding.Kind == BrepValidationKind.ExteriorRegion).ToArray();
        await Assert.That(mismatches.Length).IsEqualTo(model == "sound-reversed" ? 1 : 0);
        if (mismatches is [var mismatch])
        {
            await Assert.That(mismatch.Severity).IsEqualTo(BrepValidationSeverity.Failure);
            await Assert.That(mismatch.Entity).IsEqualTo(BrepTopologyEntity.Region);
            await Assert.That(mismatch.Index).IsEqualTo(1);
        }
        await Assert.That(result.IsManifoldSolid).IsEqualTo(expected[1] == 1);
        BrepVolumeSign? sign = expected[2] switch
        {
            1 => BrepVolumeSign.Positive,
            -1 => BrepVolumeSign.Negative,
            0 => BrepVolumeSign.Undecided,
            _ => null,
        };
        await Assert.That(result.VolumeEnclosure?.Sign).IsEqualTo(sign);
        await Assert.That(result.IsSound).IsEqualTo(expected[3] == 1);
    }

    [Test]
    public async Task Should_certify_the_curved_primitive_in_the_full_soundness_check()
    {
        var native = await SolidCoreReference.ReadObservations("topology_copy_and_closure", "TEDTOOLKIT_TOPOLOGY_COPY_AND_CLOSURE_REFERENCE");
        var expected = native["sound-cylinder"];
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3);
        var result = cylinder.CheckSoundness();
        await Assert.That(result.IsManifoldSolid).IsEqualTo(expected[1] == 1);
        await Assert.That(result.VolumeEnclosure?.Sign).IsEqualTo(expected[2] == 1 ? BrepVolumeSign.Positive : BrepVolumeSign.Undecided);
        await Assert.That(result.IsSound).IsEqualTo(expected[3] == 1);
        await Assert.That(() => cylinder.CheckSoundness(new(canceled: true))).Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments(0, false, false, 0, 24)]
    [Arguments(1, true, false, 0, 24)]
    [Arguments(2, false, true, 0, -24)]
    [Arguments(3, false, false, .02, 24.12)]
    [Arguments(4, false, false, -4, 0)]
    public async Task Should_enclose_the_signed_flux_and_the_face_gap_closures(int index, bool translated,
        bool reversed, double topShift, double exact)
    {
        var native = (await CurvatureSampleReference.Read())["brep-volume-enclosure"];
        var frame = translated ? Frame3d.Identity.Translate(new(1e6, -1e6, 1e6)) : Frame3d.Identity;
        var body = BrepPrimitives.CreateBox(frame, 2, 3, 4);
        if (reversed)
            body = ReverseSides(body);
        if (topShift != 0)
            body = MoveTop(body, topShift, warp: false);

        await Assert.That(body.TryGetVolumeEnclosure(out var result)).IsTrue();
        await Assert.That(result.Lower).IsLessThanOrEqualTo(exact);
        await Assert.That(result.Upper).IsGreaterThanOrEqualTo(exact);
        var offset = 3 * index;
        var sign = native[offset] switch
        {
            > 0 => BrepVolumeSign.Positive,
            < 0 => BrepVolumeSign.Negative,
            _ => BrepVolumeSign.Undecided,
        };
        await Assert.That(result.Sign).IsEqualTo(sign);
        await Assert.That(result.Lower).IsLessThanOrEqualTo(native[offset + 2]);
        await Assert.That(result.Upper).IsGreaterThanOrEqualTo(native[offset + 1]);
        if (topShift == 0)
            await Assert.That(result.Upper - result.Lower).IsLessThan(1e-8);
        else
            await Assert.That(result.GapAllowance).IsGreaterThan(0);
    }

    [Test]
    public async Task Should_enclose_a_bilinear_top_by_integrating_the_full_patched_boundary()
    {
        var body = MoveTop(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4), .2, warp: true);
        await Assert.That(body.TryGetVolumeEnclosure(out var volume)).IsTrue();
        const double exact = 2 * 3 * (4 + .2 / 4);
        await Assert.That(volume.Lower).IsLessThanOrEqualTo(exact);
        await Assert.That(volume.Upper).IsGreaterThanOrEqualTo(exact);
        await Assert.That(volume.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(volume.GapAllowance).IsGreaterThan(0);
        await CheckNativeVolume(volume, 5);
    }

    [Test]
    public async Task Should_enclose_two_closed_solids_that_share_an_edge()
    {
        var body = CreateTouchingBoxes();
        await Assert.That(body.TryGetVolumeEnclosure(out var volume)).IsTrue();
        await Assert.That(volume.Lower).IsLessThanOrEqualTo(2);
        await Assert.That(volume.Upper).IsGreaterThanOrEqualTo(2);
        await CheckNativeVolume(volume, 6);
    }

    [Test]
    [Arguments("width-box", 24d)]
    [Arguments("width-roof-loose", 27d)]
    [Arguments("width-roof-tight", 27d)]
    public async Task Should_reach_the_requested_width_and_enclose_the_pinned_signed_volume(string key, double exact)
    {
        var native = (await SolidCoreReference.ReadObservations("volume_flux", "TEDTOOLKIT_VOLUME_FLUX_REFERENCE"))[key];
        var body = key == "width-box" ? BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4) : AddRationalRoof(knots: false);
        await Assert.That(body.TryGetVolumeEnclosure(native[0], out var result)).IsTrue();
        await Assert.That(result.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Reached);
        await Assert.That(native[3]).IsEqualTo(0);
        await Assert.That(result.Enclosure.Width).IsLessThanOrEqualTo(native[0]);
        await CheckWidthEnclosure(result, native, exact);
        if (key == "width-roof-tight")
        {
            await Assert.That(body.TryGetVolumeEnclosure(.8, out var loose)).IsTrue();
            await Assert.That(result.Enclosure.Lower).IsGreaterThanOrEqualTo(loose.Enclosure.Lower);
            await Assert.That(result.Enclosure.Upper).IsLessThanOrEqualTo(loose.Enclosure.Upper);
            await Assert.That(result.Bisections).IsGreaterThan(loose.Bisections);
        }
    }

    [Test]
    public async Task Should_stop_at_a_proved_closure_floor_after_refining_the_paired_strips()
    {
        var reference = await SolidCoreReference.ReadObservations("volume_flux", "TEDTOOLKIT_VOLUME_FLUX_REFERENCE");
        var nativeLoose = reference["width-gap-loose"];
        var nativeTight = reference["width-gap-floor"];
        var body = MoveTop(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4), .02, warp: false);
        await Assert.That(body.TryGetVolumeEnclosure(nativeLoose[0], out var loose)).IsTrue();
        await Assert.That(body.TryGetVolumeEnclosure(nativeTight[0], out var tight)).IsTrue();
        await CheckWidthEnclosure(loose, nativeLoose, 24.12);
        await CheckWidthEnclosure(tight, nativeTight, 24.12);
        await Assert.That(nativeTight[3]).IsEqualTo(1);
        await Assert.That(tight.StopReason).IsEqualTo(BrepVolumeEnclosureStop.GapFloor);
        await Assert.That(tight.FixedGapWidth).IsGreaterThan(0);
        await Assert.That(tight.GapWidthLowerBound).IsGreaterThan(nativeTight[0]);
        await Assert.That(tight.Enclosure.Width - tight.GapWidthLowerBound).IsLessThanOrEqualTo(nativeTight[0]);
        await Assert.That(tight.Enclosure.GapAllowance).IsLessThan(loose.Enclosure.GapAllowance);
        await Assert.That(tight.Bisections).IsGreaterThan(loose.Bisections);
    }

    [Test]
    public async Task Should_return_the_enclosure_when_the_selected_certificate_cannot_be_split()
    {
        var body = CreateTouchingBoxes();
        await Assert.That(body.TryGetVolumeEnclosure(double.Epsilon, out var result)).IsTrue();
        await Assert.That(result.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Exhausted);
        await Assert.That(result.Enclosure.Lower).IsLessThanOrEqualTo(2);
        await Assert.That(result.Enclosure.Upper).IsGreaterThanOrEqualTo(2);
        await Assert.That(result.Bisections).IsEqualTo(0);
    }

    [Test]
    public async Task Should_keep_a_finite_certified_interval_when_the_refinement_budget_is_spent()
    {
        var body = AddRationalRoof(knots: false);
        await Assert.That(body.TryGetVolumeEnclosure(1e-12, out var result)).IsTrue();
        await Assert.That(result.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Budget);
        await Assert.That(result.Bisections).IsGreaterThan(0);
        await Assert.That(result.Enclosure.Width).IsGreaterThan(1e-12);
        await Assert.That(result.Enclosure.Lower).IsLessThanOrEqualTo(27);
        await Assert.That(result.Enclosure.Upper).IsGreaterThanOrEqualTo(27);
    }

    [Test]
    public async Task Should_validate_width_and_observe_cancellation_when_refinement_is_requested()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        await Assert.That(() => body.TryGetVolumeEnclosure(0, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryGetVolumeEnclosure(double.NaN, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryGetVolumeEnclosure(.1, out _, new(canceled: true))).Throws<OperationCanceledException>();
        await Assert.That(body.TryGetVolumeEnclosure(double.PositiveInfinity, out var result)).IsTrue();
        await Assert.That(result.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Reached);
        await Assert.That(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 3).TryGetVolumeEnclosure(.1, out _)).IsFalse();
    }

    private static async Task CheckWidthEnclosure(BrepVolumeRefinement result, double[] native, double exact)
    {
        await Assert.That(result.Enclosure.Lower).IsLessThanOrEqualTo(exact);
        await Assert.That(result.Enclosure.Upper).IsGreaterThanOrEqualTo(exact);
        await Assert.That(native[1]).IsLessThanOrEqualTo(exact);
        await Assert.That(native[2]).IsGreaterThanOrEqualTo(exact);
        await Assert.That(result.Enclosure.Lower).IsLessThanOrEqualTo(native[2]);
        await Assert.That(result.Enclosure.Upper).IsGreaterThanOrEqualTo(native[1]);
    }

    private static Brep CreateTouchingBoxes()
    {
        var left = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var right = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1, 1, 0)), 1, 1, 1);
        return BrepStitcher.StitchAdvanced([left, right], 1e-4,
            new(SplitEdgesAtVertices: false, ManifoldOnly: false)).Body;
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_enclose_the_signed_volume_of_a_full_annular_sweep(bool tilted, bool reversed)
    {
        var body = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 4, 1, 2, 0, 360);
        if (tilted)
            body = body.Transform(new(new(17, -8, 5), new(.6, .8, 0), new(-.48, .36, .8), new(.64, -.48, .6)));
        if (reversed)
            body = ReverseSides(body);
        var exact = reversed ? -12 * Math.PI : 12 * Math.PI;
        await Assert.That(body.TryGetVolumeEnclosure(out var enclosure)).IsTrue();
        await Assert.That(enclosure.Sign).IsEqualTo(reversed ? BrepVolumeSign.Negative : BrepVolumeSign.Positive);
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(exact);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(exact);
    }

    [Test]
    [Arguments("rational-roof", false, false, false)]
    [Arguments("rational-roof-knots", true, false, false)]
    [Arguments("rational-roof-tilted", false, true, false)]
    [Arguments("rational-roof-reversed", false, false, true)]
    public async Task Should_integrate_curved_surface_flux_and_follow_the_signed_volume(string key, bool knots, bool tilted, bool reversed)
    {
        var body = AddRationalRoof(knots);
        if (tilted)
            body = body.Transform(new(new(17, -8, 5), new(.6, .8, 0), new(-.48, .36, .8), new(.64, -.48, .6)));
        if (reversed)
            body = ReverseSides(body);
        var exact = reversed ? -27d : 27d;
        await Assert.That(body.TryGetVolumeEnclosure(out var enclosure)).IsTrue();
        await Assert.That(enclosure.Sign).IsEqualTo(reversed ? BrepVolumeSign.Negative : BrepVolumeSign.Positive);
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(exact);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(exact);
        await Assert.That(enclosure.Upper - enclosure.Lower).IsLessThan(.4);
        var native = (await SolidCoreReference.ReadObservations("volume_flux", "TEDTOOLKIT_VOLUME_FLUX_REFERENCE"))[key];
        await Assert.That(native[0]).IsEqualTo(reversed ? -1 : 1);
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(native[2]);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(native[1]);
        if (key == "rational-roof")
        {
            var signBounds = body.CheckSoundness().VolumeEnclosure;
            await Assert.That(signBounds?.Sign).IsEqualTo(BrepVolumeSign.Positive);
            await Assert.That(signBounds!.Value.Lower).IsLessThanOrEqualTo(enclosure.Lower);
            await Assert.That(signBounds.Value.Upper).IsGreaterThanOrEqualTo(enclosure.Upper);
        }
    }

    [Test]
    [Arguments("frustum", false)]
    [Arguments("frustum-tilted", true)]
    public async Task Should_enclose_a_frustum_with_rational_cap_trims(string key, bool tilted)
    {
        var body = BrepPrimitives.CreateCone(Frame3d.Identity, 2, 1, 2);
        if (tilted)
            body = body.Transform(new(new(17, -8, 5), new(.6, .8, 0), new(-.48, .36, .8), new(.64, -.48, .6)));
        var exact = 14 * Math.PI / 3;
        await Assert.That(body.TryGetVolumeEnclosure(out var enclosure)).IsTrue();
        await Assert.That(enclosure.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(exact);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(exact);
        await Assert.That(enclosure.Upper - enclosure.Lower).IsLessThan(.4);
        var native = (await SolidCoreReference.ReadObservations("volume_flux", "TEDTOOLKIT_VOLUME_FLUX_REFERENCE"))[key];
        await Assert.That(native[0]).IsEqualTo(1);
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(native[2]);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(native[1]);
    }

    [Test]
    public async Task Should_require_closed_topology_and_observe_cancellation()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 3);
        await Assert.That(sheet.TryGetVolumeEnclosure(out _)).IsFalse();
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => box.TryGetVolumeEnclosure(out _, cancellation.Token)).Throws<OperationCanceledException>();
    }

    internal static Brep ReverseSides(Brep body)
    {
        var shells = body.Shells.ToArray().Select(shell => new BrepShell(shell.Region,
            shell.Faces.ToArray().Select(side => side with { IsReversed = !side.IsReversed }).ToArray(),
            shell.WireEdges.ToArray(), shell.Vertex)).ToArray();
        return new(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), body.Faces.ToArray(),
            shells, body.Regions.ToArray(), body.Tolerance);
    }

    private static async Task CheckNativeVolume(BrepVolumeEnclosure volume, int index)
    {
        var native = (await CurvatureSampleReference.Read())["brep-volume-enclosure"];
        await Assert.That(native[3 * index]).IsEqualTo(1);
        await Assert.That(volume.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(volume.Lower).IsLessThanOrEqualTo(native[3 * index + 2]);
        await Assert.That(volume.Upper).IsGreaterThanOrEqualTo(native[3 * index + 1]);
    }

    internal static Brep MoveTop(Brep body, double shift, bool warp)
    {
        var height = body.GetBounds(modelTolerance: 0).Max.Z;
        var faces = body.Faces.ToArray();
        var index = Array.FindIndex(faces, face => face.NurbsForm.ControlPoints.ToArray().All(p => p.Z == height));
        var top = faces[index];
        var surface = top.NurbsForm;
        var controls = surface.ControlPoints.ToArray();
        for (var i = warp ? controls.Length - 1 : 0; i < controls.Length; i++)
            controls[i] = controls[i].Along(new(0, 0, 1), shift);
        faces[index] = new(new BSplineSurface(1, 1, controls, surface.KnotsU, surface.KnotsV, surface.Weights),
            top.Loops.ToArray(), top.FirstSideIsReversed);
        return new(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), faces,
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
    }

    private static Brep AddRationalRoof(bool knots)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var faces = box.Faces.ToArray();
        var index = Array.FindIndex(faces, face => face.NurbsForm.ControlPoints.ToArray().All(p => p.Z == 4));
        var face = faces[index];
        var bounds = face.NurbsForm.ActiveSurfaceBounds;
        var origin = face.NurbsForm.Evaluate(bounds.Min.X, bounds.Min.Y);
        var u = face.NurbsForm.Evaluate(bounds.Max.X, bounds.Min.Y).OffsetFrom(origin);
        var v = face.NurbsForm.Evaluate(bounds.Min.X, bounds.Max.Y).OffsetFrom(origin);
        // z = 4 + 18 u (1-u) v (1-v), stored with a linear weight 1 + u/4.
        ReadOnlySpan<double> bump = [0, 1d / 3, 5d / 12, 0];
        var controls = new Point3d[12];
        var weights = new double[12];
        for (var i = 0; i < 4; i++)
        {
            var w = 1 + i / 12d;
            var horizontal = (i / 3d + i * (i - 1) / 24d) / w;
            for (var j = 0; j < 3; j++)
            {
                controls[3 * i + j] = origin.Along(u, horizontal).Along(v, j / 2d).Along(new(0, 0, 1), j == 1 ? 9 * bump[i] / w : 0);
                weights[3 * i + j] = w;
            }
        }
        var roof = new BSplineSurface(3, 2, controls,
            [bounds.Min.X, bounds.Min.X, bounds.Min.X, bounds.Min.X, bounds.Max.X, bounds.Max.X, bounds.Max.X, bounds.Max.X],
            [bounds.Min.Y, bounds.Min.Y, bounds.Min.Y, bounds.Max.Y, bounds.Max.Y, bounds.Max.Y], weights);
        if (knots)
            roof = roof.InsertKnotU(bounds.U.Evaluate(.37)).InsertKnotV(bounds.V.Evaluate(.61));
        faces[index] = new(roof, face.Loops.ToArray(), face.FirstSideIsReversed);
        return new(box.Vertices.ToArray(), box.Edges.ToArray(), box.Loops.ToArray(), faces,
            box.Shells.ToArray(), box.Regions.ToArray(), box.Tolerance);
    }
}
