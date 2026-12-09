// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the screw and cache controls in solidcore-record/src/brep/tests.rs::a_sweep_face_is_its_definition_on_its_net.

using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeScrewSweepImportTests
{
    private const double Pitch = 1.5;
    private const double Step = Math.Tau / 8;
    private const double Half = Math.Tau / 16;
    private const double ProfileWitness = .37;
    private const double StationWitness = 1.1;

    /// <summary>Restores a native screw label over the unchanged cached spline, edges, and directed trim clocks.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    public async Task Should_adopt_a_matching_native_screw_form(bool mapped, bool rational)
    {
        var (form, profile, stations, halves) = Rebuild(rational);
        var net = mapped ? form.NurbsForm.ReverseV().Reparameterize(new Bounds2d(0, 2, Math.Tau, 4)) :
            form.NurbsForm.SwapUV();
        var payload = Payload(net, profile, mapped, form.FormDeviationBound, stations, halves);
        var record = Read(payload);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        var definition = face.ScrewSweep ?? throw new InvalidOperationException("The native screw definition was lost.");
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((1, 4, 4));
        await Assert.That(definition.Swapped).IsEqualTo(!mapped);
        await Assert.That(definition.Pitch).IsEqualTo(Pitch);
        await Assert.That(definition.Stations.SequenceEqual(stations)).IsTrue();
        await Assert.That(definition.HalfAngles.SequenceEqual(halves)).IsTrue();
        await Assert.That(definition.Profile.Weights.SequenceEqual(profile.Weights.ToArray())).IsTrue();
        await Assert.That(definition.RadialOffsets.SequenceEqual(new[] { new ScrewSweepOffsetRecord(0, 0), new(Math.Tau, -.5) }))
            .IsTrue();

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var restored = body.GetFace(new(0));
        var adopted = restored.ScrewSweepDefinition ?? throw new InvalidOperationException("The native cache did not certify.");
        var (u, v) = mapped ? (StationWitness, 2 * (2 - ProfileWitness)) : (ProfileWitness, StationWitness);
        var witness = ExactWitness();
        var (point, du, dv) = adopted.EvaluateWithDerivatives(u, v);
        await Assert.That(Distance(point, witness.Point)).IsLessThan(1e-12);
        await Assert.That(Distance(du, mapped ? witness.DerivativeV : witness.DerivativeU)).IsLessThan(1e-12);
        await Assert.That(Distance(dv, mapped ? witness.DerivativeU.Scale(-.5) : witness.DerivativeV)).IsLessThan(1e-12);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(36.921331776415386).Within(1e-6);

        var uses = body.GetLoop(restored.Loops[0]).Edges.ToArray();
        await Assert.That(uses.Select(use => use.IsReversed).SequenceEqual(new[] { false, false, true, true })).IsTrue();
        foreach (var use in uses)
        {
            var edge = body.GetEdge(use.Edge);
            await Assert.That(use.ParameterCurve!.DomainStart).IsEqualTo(edge.Interval.Min);
            await Assert.That(use.ParameterCurve!.DomainEnd).IsEqualTo(edge.Interval.Max);
            foreach (var station in new[] { .1, .37, .8 })
            {
                var uv = body.EvaluateParameterCurve(use, station);
                var pointOnNet = restored.Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(Distance(body.EvaluateEdgeUse(use, station), pointOnNet)).IsLessThan(1e-11);
            }
        }

        var exported = BrepConverter.ToRecordWithRadialUses(body);
        exported.ValidateTopology(requireMatchingTrimParameters: true);
        var exportedDefinition = exported.Faces[0].ScrewSweep ?? throw new InvalidOperationException("The exact cache lost its screw record.");
        await Assert.That(exportedDefinition.FormDeviationBound).IsGreaterThanOrEqualTo(definition.FormDeviationBound);
        await Assert.That(exportedDefinition.CertifyAuthoredFormWithinBound).IsFalse();
        await Assert.That(JsonSerializer.Serialize(exportedDefinition).Contains(
            nameof(ScrewSweepFaceDefinitionRecord.CertifyAuthoredFormWithinBound), StringComparison.Ordinal)).IsFalse();
    }

    /// <summary>Keeps the stand-in as a plain spline when the native definition or its claimed bound fails adoption.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_native_net_when_the_label_does_not_certify(bool tightBound)
    {
        var (form, profile, stations, halves) = Rebuild(false);
        var net = tightBound ? form.NurbsForm.SwapUV().Extract(new Bounds2d(0, .2, 1, 1.2)) :
            new BSplineSurface(1, 1, [new(0, 0, 0), new(0, Math.Tau, 0), new(1, 0, 0), new(1, Math.Tau, 0)],
                [0, 0, 1, 1], [0, 0, Math.Tau, Math.Tau]);
        var payload = Payload(net, profile, false, tightBound ? 0 : form.FormDeviationBound, stations, halves);
        if (tightBound)
            await Assert.That(Distance(net.Evaluate(0, .2), form.Evaluate(.2, 0))).IsGreaterThan(1e-5);

        var record = Read(payload);
        await Assert.That(record.Faces.Single().ScrewSweep is null).IsTrue();
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var face = body.GetFace(new(0));
        var at = net.ActiveSurfaceBounds.Midpoint;
        await Assert.That(Distance(face.Surface.Evaluate(at.X, at.Y), net.Evaluate(at.X, at.Y))).IsLessThan(1e-12);
    }

    /// <summary>Checks the full authored net using native station clamping and keeps a label only within its stated bound.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_check_the_authored_net_outside_the_modeled_screw_face(bool coversExtension)
    {
        var (form, profile, stations, halves) = Rebuild(false);
        var net = form.NurbsForm.SwapUV();
        var payload = Payload(net, profile, false, form.FormDeviationBound, stations, halves);
        var matching = Read(payload);
        await Assert.That(matching.Faces.Single().ScrewSweep is not null).IsTrue();

        var extended = net.ExtendToParameter(Math.Tau + .1, SurfaceParameterAxis.V, SurfaceExtensionMode.Ruled);
        var natural = extended.ActiveSurfaceBounds;
        var lowerProfile = extended.Evaluate(natural.Min.X, natural.Max.Y);
        var upperProfile = extended.Evaluate(natural.Max.X, natural.Max.Y);
        var lowerGap = Distance(lowerProfile, form.Evaluate(Math.Tau, natural.Min.X));
        var upperGap = Distance(upperProfile, form.Evaluate(Math.Tau, natural.Max.X));
        var oldLimit = form.FormDeviationBound + 1e-12 * (1 + lowerProfile.MaximumMagnitude);
        await Assert.That(lowerGap).IsGreaterThan(oldLimit);

        var middle = natural.Midpoint;
        var middleGap = Distance(extended.Evaluate(middle.X, middle.Y), form.Evaluate(middle.Y, middle.X));
        var widerClaim = Math.Max(form.FormDeviationBound, Math.Max(middleGap, Math.Max(lowerGap, upperGap))) + 1e-6;
        var face = payload["solid"]!["faces"]![0]!;
        face["nurbs"] = Surface(extended);
        if (coversExtension)
            face["surface"]!["definition"]!["bound"] = widerClaim;
        var record = Read(payload);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Faces.Single().ScrewSweep is not null).IsEqualTo(coversExtension);
        await Assert.That(record.Faces.Single().ModeledDomain).IsEqualTo(matching.Faces.Single().ModeledDomain);

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var restored = body.GetFace(new(0));
        await Assert.That(restored.ScrewSweepDefinition is not null).IsEqualTo(coversExtension);
        await Assert.That(restored.NurbsForm.DomainV).IsEqualTo(extended.DomainV);
        await Assert.That(restored.Surface.DomainV).IsEqualTo(net.DomainV);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(36.921331776415386).Within(1e-6);
    }

    /// <summary>Certifies the translated authored spline over its entire chart before retaining the screw definition.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_check_the_whole_translated_native_screw_cache(bool hasRoom)
    {
        var (form, profile, stations, halves) = Rebuild(false);
        const double displacement = .001;
        var shift = Transform3d.Identity.Translate(new(0, 0, displacement));
        var net = form.NurbsForm.SwapUV().Transform(shift);
        var claim = hasRoom ? form.FormDeviationBound + 2 * displacement : 2 * displacement;
        foreach (var uv in new Point2d[] { new(0, 0), new(1, 0), new(0, Math.Tau), new(1, Math.Tau), new(.5, Math.PI) })
            await Assert.That(Distance(net.Evaluate(uv.X, uv.Y), form.Evaluate(uv.Y, uv.X))).IsLessThan(claim);

        var exact = ExactWitness();
        var at = net.Evaluate(ProfileWitness, StationWitness);
        await Assert.That(Distance(at, exact.Point) <= claim).IsEqualTo(hasRoom);
        var record = Read(Payload(net, profile, false, claim, stations, halves));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((1, 4, 4));
        await Assert.That(record.Faces.Single().ScrewSweep is not null).IsEqualTo(hasRoom);

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var face = body.GetFace(new(0));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(36.921331776415386).Within(1e-6);
        await Assert.That(Distance(face.Surface.Evaluate(ProfileWitness, StationWitness), at)).IsLessThan(1e-12);
        await Assert.That(face.ScrewSweepDefinition is not null).IsEqualTo(hasRoom);
        if (face.ScrewSweepDefinition is not { } adopted)
            return;

        var (point, du, dv) = adopted.EvaluateWithDerivatives(ProfileWitness, StationWitness);
        await Assert.That(Distance(point, exact.Point)).IsLessThan(1e-12);
        await Assert.That(Distance(du, exact.DerivativeU)).IsLessThan(1e-12);
        await Assert.That(Distance(dv, exact.DerivativeV)).IsLessThan(1e-12);
        await Assert.That(adopted.FormDeviationBound).IsEqualTo(claim);
        await Assert.That(Distance(adopted.Evaluate(ProfileWitness, StationWitness, claim), at)).IsLessThan(1e-12);

        var exported = BrepConverter.ToRecordWithRadialUses(body);
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(exported))!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var portableFace = portable.Faces.Single();
        var carried = portableFace.ScrewSweep ?? throw new InvalidOperationException("The translated cache lost its screw record.");
        await Assert.That(carried.CertifyAuthoredFormWithinBound).IsTrue();
        var roundTrip = BrepConverter.ToKernel(portable, validateTopology: true).GetFace(new(0));
        var roundTripSweep = roundTrip.ScrewSweepDefinition ?? throw new InvalidOperationException("The portable cache did not recertify.");
        await Assert.That(roundTripSweep.FormDeviationBound).IsEqualTo(claim);
        await Assert.That(Distance(roundTrip.Surface.Evaluate(ProfileWitness, StationWitness), at)).IsLessThan(1e-12);

        var ordinary = portable with { Faces = [portableFace with { ScrewSweep = carried with { CertifyAuthoredFormWithinBound = false } }] };
        await Assert.That(BrepConverter.ToKernel(ordinary, validateTopology: true).GetFace(new(0)).ScrewSweepDefinition is null).IsTrue();
    }

    /// <summary>Rejects a displaced cache when a reparameterized sample rounds across a narrow profile span.</summary>
    [Test]
    public async Task Should_refuse_displaced_cache_proof_on_a_nonidentity_screw_chart()
    {
        var next = Math.BitIncrement(.5);
        var profile = new BSplineCurve(1, [new(5, 0, 0), new(5, 0, 0), new(6, 0, 0), new(6, 0, 0)],
            [0, 0, .5, next, 1, 1]);
        var definition = new ScrewSweepSurface3d(profile, default, new(0, 0, 1), Pitch, new(0, Math.Tau));
        var stations = Enumerable.Range(0, 9).Select(i => i * Step).ToArray();
        if (!definition.TryRebuildNurbsForm(stations, out var form))
            throw new InvalidOperationException("The narrow-span screw form did not rebuild.");

        var net = form.NurbsForm.SwapUV();
        var shift = Transform3d.Identity.Translate(new(0, 0, .001));
        var chart = new Bounds2d(0, 0, 3, Math.Tau);
        var remapped = net.Reparameterize(chart);
        var angle = new BrepSweepSurface3d.ChartAxis(0, Math.Tau, 0, Math.Tau);
        var wide = new BrepSweepSurface3d.ChartAxis(0, 3, 0, 1);
        var claim = form.FormDeviationBound + .002;
        var witness = Math.BitIncrement(1.5);
        var shiftedRemap = remapped.Transform(shift);
        await Assert.That(wide.Map(witness)).IsEqualTo(next);
        await Assert.That(Distance(shiftedRemap.Evaluate(witness, 0), form.Evaluate(0, wide.Map(witness)))).IsGreaterThan(.4);

        await Assert.That(BrepSweepSurface3d.TryAdoptScrewDefinition(form, remapped, wide, angle,
            true, Transform3d.Identity, claim, out _, certifyAuthoredFormWithinBound: true)).IsTrue();
        await Assert.That(BrepSweepSurface3d.TryAdoptScrewDefinition(form, shiftedRemap, wide, angle,
            true, Transform3d.Identity, claim, out _, certifyAuthoredFormWithinBound: true)).IsFalse();

        var identity = new BrepSweepSurface3d.ChartAxis(0, 1, 0, 1);
        if (!BrepSweepSurface3d.TryAdoptScrewDefinition(form, net.Transform(shift), identity, angle,
                true, Transform3d.Identity, claim, out var accepted, certifyAuthoredFormWithinBound: true))
            throw new InvalidOperationException("The displaced net did not certify in its original chart.");
        await Assert.That(accepted.CertifyAuthoredFormWithinBound).IsTrue();
        await Assert.That(() => accepted.Reparameterize(chart)).Throws<ArithmeticException>();
    }

    /// <summary>Refuses missing native forms and invalid sweep fields before attempting label adoption.</summary>
    [Test]
    [Arguments("net")]
    [Arguments("pitch")]
    [Arguments("halves")]
    [Arguments("map")]
    public async Task Should_refuse_invalid_authored_sweep_structure(string changed)
    {
        var (form, profile, stations, halves) = Rebuild(false);
        var payload = Payload(form.NurbsForm.SwapUV(), profile, false, form.FormDeviationBound, stations, halves);
        var face = payload["solid"]!["faces"]![0]!.AsObject();
        var definition = face["surface"]!["definition"]!;
        switch (changed)
        {
            case "net":
                _ = face.Remove("nurbs");
                break;
            case "pitch":
                definition["motion"]!["pitch"] = 0;
                break;
            case "halves":
                definition["half_angles"]!.AsArray().RemoveAt(0);
                break;
            case "map":
                definition["map"]!["b"]![0] = 0;
                break;
        }

        await Assert.That(() => Read(payload)).Throws<InvalidDataException>();
    }

    private static (ScrewSweepNurbsForm3d Form, BSplineCurve Profile, double[] Stations, double[] Halves) Rebuild(bool rational)
    {
        var profile = new BSplineCurve(1, [new(5, 0, 0), new(6, 0, .5)], [0, 0, 1, 1], rational ? [2, 2] : []);
        var law = new RadialSweepLaw(new(1, 0, 0), [(0, 0), (Math.Tau, -.5)]);
        var definition = new ScrewSweepSurface3d(profile, default, new(0, 0, 1), Pitch, new(0, Math.Tau), law);
        var stations = Enumerable.Range(0, 9).Select(i => i * Step).ToArray();
        var halves = Enumerable.Repeat(Half, 8).ToArray();
        if (!definition.TryRebuildNurbsForm(stations, halves, out var form))
            throw new InvalidOperationException("The pinned eight-span screw did not rebuild.");
        return (form, profile, stations, halves);
    }

    private static BrepRecord Read(JsonObject payload)
    {
        using var json = JsonDocument.Parse(payload.ToJsonString());
        var bytes = SolidCoreNativeBrepFile.FromPayload(json.RootElement).Encode();
        return BrepConverter.FromSolidCoreNative(SolidCoreNativeBrepFile.Decode(bytes));
    }

    private static JsonObject Payload(BSplineSurface sheet, BSplineCurve profile, bool mapped, double bound,
        double[] stations, double[] halves)
    {
        var (u0, u1) = sheet.DomainU;
        var (v0, v1) = sheet.DomainV;
        var points = new[] { sheet.Evaluate(u0, v0), sheet.Evaluate(u1, v0), sheet.Evaluate(u1, v1), sheet.Evaluate(u0, v1) };
        var edges = new JsonArray();
        var trims = new JsonArray();
        Add(0, 0, 1, true, sheet.CreateIsoCurveAtV(v0), new(u0, v0), new(u1, v0));
        Add(1, 1, 2, true, sheet.CreateIsoCurveAtU(u1), new(u1, v0), new(u1, v1));
        Add(2, 3, 2, false, sheet.CreateIsoCurveAtV(v1), new(u0, v1), new(u1, v1));
        Add(3, 0, 3, false, sheet.CreateIsoCurveAtU(u0), new(u0, v0), new(u0, v1));

        var face = new JsonObject
        {
            ["surface"] = Sweep(),
            ["nurbs"] = Surface(sheet),
            ["domain"] = new JsonArray(Pair(u0, u1), Pair(v0, v1)),
            ["loops"] = new JsonArray(new JsonObject { ["kind"] = "edges", ["edges"] = trims }),
        };

        var faces = new JsonArray(new JsonObject { ["face"] = 0, ["forward"] = true });
        var shell = new JsonObject { ["kind"] = "faces", ["faces"] = faces, ["wires"] = new JsonArray() };
        var region = new JsonObject { ["shells"] = new JsonArray(0), ["void"] = false };
        return new JsonObject
        {
            ["solid"] = new JsonObject
            {
                ["version"] = 5, ["tolerance"] = 2e-5,
                ["faces"] = new JsonArray(face), ["edges"] = edges,
                ["vertices"] = new JsonArray(points.Select(p => (JsonNode?)new JsonObject
                    { ["point"] = Point(p), ["tolerance"] = 2e-5 }).ToArray()),
                ["shells"] = new JsonArray(shell), ["regions"] = new JsonArray(region),
            },
            ["metadata"] = new JsonObject { ["version"] = 1, ["preserve_boundaries"] = false },
            ["runtime"] = new JsonObject { ["size"] = 0 },
        };

        void Add(int edge, int start, int end, bool forward, BSplineCurve source, Point2d a, Point2d b)
        {
            var first = source.DomainStart;
            var last = source.DomainEnd;
            var pcurve = new JsonObject
            {
                ["kind"] = "spline", ["knots"] = Numbers([first, first, last, last]),
                ["points"] = new JsonArray(Pair(a.X, a.Y), Pair(b.X, b.Y)),
            };
            var use = new JsonObject { ["face"] = 0, ["loop"] = 0, ["position"] = edge, ["upper"] = !forward };
            edges.Add(new JsonObject { ["curve"] = Curve(source), ["interval"] = Pair(first, last),
                ["vertices"] = new JsonArray(start, end), ["tolerance"] = 2e-5, ["uses"] = new JsonArray(use) });
            trims.Add(new JsonObject { ["edge"] = edge, ["forward"] = forward, ["pcurve"] = pcurve });
        }

        JsonObject Sweep() => new()
        {
            ["kind"] = "sweep",
            ["definition"] = new JsonObject
            {
                ["profile"] = Curve(profile),
                ["motion"] = new JsonObject { ["kind"] = "screw", ["origin"] = Numbers([0, 0, 0]),
                    ["axis"] = Numbers([0, 0, 1]), ["pitch"] = Pitch,
                    ["law"] = new JsonObject { ["direction"] = Numbers([1, 0, 0]), ["angles"] = Pair(0, Math.Tau),
                        ["offsets"] = Pair(0, -.5) } },
                ["stations"] = Numbers(stations), ["half_angles"] = Numbers(halves),
                ["map"] = new JsonObject { ["a"] = Pair(mapped ? 2 : 0, 0), ["b"] = Pair(mapped ? -.5 : 1, 1), ["swapped"] = mapped },
                ["bound"] = bound,
            },
        };
    }

    private static JsonObject Surface(BSplineSurface surface)
    {
        var rational = !surface.Weights.IsEmpty;
        var rows = new JsonArray();
        for (var u = 0; u < surface.ControlPointCountU; u++)
        {
            var row = new JsonArray();
            for (var v = 0; v < surface.ControlPointCountV; v++)
            {
                var i = u * surface.ControlPointCountV + v;
                var p = surface.ControlPoints[i];
                row.Add(rational ? Homogeneous(p, surface.Weights[i]) : Point(p));
            }
            rows.Add(row);
        }
        return new() { ["kind"] = rational ? "rational_spline" : "spline",
            ["u_knots"] = Numbers(surface.KnotsU), ["v_knots"] = Numbers(surface.KnotsV),
            [rational ? "homogeneous" : "points"] = rows };
    }

    private static JsonObject Curve(BSplineCurve curve)
    {
        var rational = !curve.Weights.IsEmpty;
        var poles = new JsonArray();
        for (var i = 0; i < curve.ControlPoints.Length; i++)
            poles.Add(rational ? Homogeneous(curve.ControlPoints[i], curve.Weights[i]) : Point(curve.ControlPoints[i]));
        return new() { ["kind"] = rational ? "rational_spline" : "spline", ["knots"] = Numbers(curve.Knots),
            [rational ? "homogeneous" : "points"] = poles };
    }

    private static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) ExactWitness()
    {
        var first = Math.Floor(StationWitness / Step) * Step;
        var tau = Math.Tan(Half / 2);
        var q = tau * (2 * (StationWitness - first) / Step - 1);
        var angle = first + Step / 2 + 2 * Math.Atan(q);
        var rate = (4 * tau / Step) / (1 + q * q);
        var (sin, cos) = Math.SinCos(angle);
        var radius = 5 + ProfileWitness - .5 * angle / Math.Tau;
        var radialSpeed = -.5 / Math.Tau;
        return (new(radius * cos, radius * sin, .5 * ProfileWitness + Pitch * angle / Math.Tau),
            new(cos, sin, .5),
            new(rate * (radialSpeed * cos - radius * sin), rate * (radialSpeed * sin + radius * cos), rate * Pitch / Math.Tau));
    }

    private static double Distance(Point3d a, Point3d b) => Distance(new Vector3d(a.X, a.Y, a.Z), new Vector3d(b.X, b.Y, b.Z));
    private static double Distance(Vector3d a, Vector3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
    private static JsonArray Point(Point3d p) => Numbers([p.X, p.Y, p.Z]);
    private static JsonArray Homogeneous(Point3d p, double w) => Numbers([p.X * w, p.Y * w, p.Z * w, w]);
    private static JsonArray Pair(double a, double b) => Numbers([a, b]);

    private static JsonArray Numbers(ReadOnlySpan<double> values)
    {
        var array = new JsonArray();
        foreach (var value in values)
            array.Add(value);
        return array;
    }
}
