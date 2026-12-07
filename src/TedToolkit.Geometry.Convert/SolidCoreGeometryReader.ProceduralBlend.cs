// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts procedural definitions in solidcore-record/src/brep/blend.rs and solidcore-convert/src/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Record.SolidCoreNativeBrepFile;

namespace TedToolkit.Geometry.Convert;

internal sealed partial class SolidCoreGeometryReader
{
    private const double EqualAreaThumbweight = 2;
    private const double ImportedStationTolerance = 1e-9;

    private ProceduralBlendFaceRecord ReadProceduralBlend(JsonElement value, FaceDomainRecord domain)
    {
        Fields(value, ["supports", "sides", "radius", "order", "thumbweight", "leader", "seeds", "bound", "map", "chamfer"]);
        var supports = Array(Member(value, "supports"), 2);
        var seeds = Array(Member(value, "seeds"), 2);
        var sides = Array(Member(value, "sides"), 2);
        var (sideA, sideB) = (Scalar(sides[0]), Scalar(sides[1]));
        Check(sideA is -1 or 1 && sideB is -1 or 1, "A native procedural support side must be −1 or +1.");

        var (firstOffset, secondOffset, law) = ReadBlendRadius(Member(value, "radius"));
        var order = Index(Member(value, "order"));
        var weight = Scalar(Member(value, "thumbweight"));
        var map = Member(value, "map");
        Fields(map, ["a", "b", "swapped"]);
        var correspondence = new ProceduralBlendMapRecord(Point2(Member(map, "a")), Point2(Member(map, "b")),
            Flag(Member(map, "swapped")));

        var definition = new ProceduralBlendDefinitionRecord(
            ReadProceduralSupport(supports[0], seeds[0], sideA * firstOffset),
            ReadProceduralSupport(supports[1], seeds[1], sideB * secondOffset),
            ReadBlendLeader(Member(value, "leader")), order, ImportedStationTolerance, law,
            order >= 2 && weight != EqualAreaThumbweight ? weight : null,
            Optional(value, "chamfer") is { } chamfer ? ReadChamfer(chamfer) : null);

        var mapped = SurfaceConverter.ReadBlendMap(correspondence);
        var first = mapped.ToDefinition(domain.UStart, domain.VStart).Y;
        var last = mapped.ToDefinition(domain.UEnd, domain.VEnd).Y;
        return new(definition, Scalar(Member(value, "bound")), correspondence)
        {
            HasSectionContinuation = Math.Min(first, last) < 0 || Math.Max(first, last) > 1,
        };
    }

    private ProceduralBlendSupportRecord ReadProceduralSupport(JsonElement support, JsonElement seed, double offset)
    {
        if (support.ValueKind == JsonValueKind.Object && support.TryGetProperty("Blend", out _))
            throw new NotSupportedException("Native blends on procedural supports require certified nested support derivatives.");
        var (kind, form) = ReadNurbsSupport(support);
        var seedCurve = ReadBlendLeader(seed) switch
        {
            SplineCurveRecord polynomial => (UvCurveRecord)new SplineCurve2dRecord(polynomial.Degree,
                [.. polynomial.Controls.Select(p => new Coordinate2(p.X, p.Y))], polynomial.Knots),
            HomogeneousSplineCurveRecord rational => new HomogeneousSplineCurve2dRecord(rational.Degree,
                [.. rational.Controls.Select(p => new HomogeneousCoordinate2(new(p.Numerator.X, p.Numerator.Y), p.Weight))], rational.Knots),
            _ => throw new InvalidDataException("The native contact seed is invalid."),
        };
        return new(kind == BlendSupportKindRecord.Free ? form : FaceSpline(form), seedCurve, offset)
        {
            SplineKind = (ProceduralBlendSupportKindRecord)kind,
        };
    }

    private (double First, double Second, SplineCurveRecord? Law) ReadBlendRadius(JsonElement radius)
    {
        Fields(radius, ["Constant", "Law"]);
        Check(radius.EnumerateObject().Count() == 1, "A native blend radius must name one kind.");
        if (radius.TryGetProperty("Constant", out var constant))
        {
            Fields(constant, ["offsets"]);
            var pair = Array(Member(constant, "offsets"), 2);
            return (Radius(pair[0]), Radius(pair[1]), null);
        }

        var law = ReadBlendLeader(Member(radius, "Law"));
        if (law is SplineCurveRecord polynomial)
            return (1, 1, polynomial);
        // The kernel's radius law uses Cartesian controls and a positive weight vector.
        var rational = (HomogeneousSplineCurveRecord)law;
        Check(rational.Controls.All(p => p.Weight > 0), "A native radius law requires positive weights.");
        return (1, 1, new(rational.Degree,
            [.. rational.Controls.Select(p => new Coordinate3(p.Numerator.X / p.Weight, 0, 0))],
            rational.Knots, [.. rational.Controls.Select(p => p.Weight)]));
    }
}
