// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the screw definition in solidcore-record/src/brep/sweep.rs and solidcore-convert/src/sweep.rs.

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Record.SolidCoreNativeBrepFile;

namespace TedToolkit.Geometry.Convert;

internal sealed partial class SolidCoreGeometryReader
{
    private FaceRecord ReadScrewSweepFace(JsonElement surface, SplineSurfaceRecord net, ImmutableArray<int> loops,
        FaceDomainRecord domain)
    {
        var authored = ReadNativeScrewDefinition(surface);
        var (shift, scale, swapped) = (authored.Shift, authored.Scale, authored.Swapped);
        var u = swapped ? Map(domain.UStart, domain.UEnd, shift.Y, scale.Y) : Map(domain.UStart, domain.UEnd, shift.X, scale.X);
        var v = swapped ? Map(domain.VStart, domain.VEnd, shift.X, scale.X) : Map(domain.VStart, domain.VEnd, shift.Y, scale.Y);
        return new(net, loops, false, null)
        {
            ModeledDomain = domain,
            ScrewSweep = u.IsValid && v.IsValid ? authored.Sweep with { U = u, V = v } : null,
        };

        static ScrewSweepChartAxisRecord Map(double start, double end, double shift, double scale) =>
            new(start, end, shift + scale * start, shift + scale * end);
    }

    internal sealed record NativeScrewDefinition(CurveRecord Profile, ScrewSweepFaceDefinitionRecord Sweep, Coordinate2 Shift,
        Coordinate2 Scale, bool Swapped);

    internal NativeScrewDefinition ReadNativeScrewDefinition(JsonElement surface)
    {
        Fields(surface, ["kind", "definition"]);
        Check(Kind(surface, "kind") == "sweep", "A native screw label must be a sweep surface.");
        Count(1);
        var definition = Member(surface, "definition");
        Fields(definition, ["profile", "motion", "stations", "half_angles", "map", "bound"]);
        var source = Member(definition, "profile");
        Check(Kind(source, "kind") is "spline" or "rational_spline", "A native sweep profile must be a spline.");
        var authoredProfile = Curve(source, depth: 1);
        var profile = authoredProfile switch
        {
            SplineCurveRecord spline => spline,
            HomogeneousSplineCurveRecord rational => new SplineCurveRecord(rational.Degree, [.. rational.Controls.Select(
                pole => new Coordinate3(pole.Numerator.X / pole.Weight, pole.Numerator.Y / pole.Weight, pole.Numerator.Z / pole.Weight))],
                rational.Knots, [.. rational.Controls.Select(pole => pole.Weight)]),
            _ => throw new InvalidDataException("A native sweep profile must be a spline."),
        };

        var motion = Member(definition, "motion");
        Fields(motion, ["kind", "origin", "axis", "pitch", "law"]);
        Check(Kind(motion, "kind") == "screw", "A native sweep motion must be a screw.");
        Count(2);
        var origin = Point3(Member(motion, "origin"));
        var axis = Point3(Member(motion, "axis"));
        var pitch = Scalar(Member(motion, "pitch"));

        var stations = Array(Member(definition, "stations"));
        var halves = Array(Member(definition, "half_angles"));
        var count = stations.GetArrayLength();
        Check(count is >= 2 and <= 12_001 && halves.GetArrayLength() == count - 1,
            "A native sweep requires two to 12001 stations and one half angle per span.");
        Count(count + halves.GetArrayLength());

        var map = Member(definition, "map");
        Fields(map, ["a", "b", "swapped"]);
        var shift = Point2(Member(map, "a"));
        var scale = Point2(Member(map, "b"));
        Check(scale.X != 0 && scale.Y != 0, "A native sweep's chart scales must be nonzero.");
        var nativeSwapped = Flag(Member(map, "swapped"));

        // The native definition is profile first. The managed screw builder is angle first.
        // Validate the definition before mapping the modeled rectangle to an endpoint chart.
        var identity = new ScrewSweepChartAxisRecord(0, 1, 0, 1);
        var sweep = new ScrewSweepFaceDefinitionRecord(profile, origin, axis, pitch,
            [.. stations.EnumerateArray().Select(Scalar)], identity, identity, !nativeSwapped, Scalar(Member(definition, "bound")))
        {
            HalfAngles = [.. halves.EnumerateArray().Select(Scalar)],
            CertifyAuthoredFormWithinBound = true,
        };
        if (Optional(motion, "law") is { } law)
            sweep = ReadScrewRadialLaw(sweep, law);
        sweep.ValidateStructure();

        return new(authoredProfile, sweep, shift, scale, nativeSwapped);
    }

    private ScrewSweepFaceDefinitionRecord ReadScrewRadialLaw(ScrewSweepFaceDefinitionRecord sweep, JsonElement law)
    {
        Fields(law, ["direction", "angles", "offsets"]);
        var angles = Array(Member(law, "angles"));
        var offsets = Array(Member(law, "offsets"));
        var count = angles.GetArrayLength();
        Check(count is >= 1 and <= 1024 && offsets.GetArrayLength() == count,
            "A native screw radial law requires one offset per angle.");
        Count(1 + count + count);
        var samples = ImmutableArray.CreateBuilder<ScrewSweepOffsetRecord>(count);
        for (var i = 0; i < count; i++)
            samples.Add(new(Scalar(angles[i]), Scalar(offsets[i])));
        return sweep with
        {
            RadialDirection = Point3(Member(law, "direction")),
            RadialOffsets = samples.MoveToImmutable(),
        };
    }
}
