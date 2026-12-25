// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts exact round definitions in solidcore-record/src/brep/blend.rs and solidcore-convert/src/blend.rs.

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Record.SolidCoreNativeBrepFile;

namespace TedToolkit.Geometry.Convert;

internal sealed partial class SolidCoreGeometryReader
{
    private FaceRecord ReadBlendFace(JsonElement surface, SplineSurfaceRecord form, ImmutableArray<int> loops, FaceDomainRecord domain)
    {
        Fields(surface, ["kind", "definition"]);
        var definition = Member(surface, "definition");
        Fields(definition, ["exact_round", "procedural", "offset", "blend_offset"]);
        Check(definition.EnumerateObject().Count() == 1, "A native blend must name one definition kind.");
        var face = new FaceRecord(form, loops, false, null) { ModeledDomain = domain };
        if (definition.TryGetProperty("exact_round", out var exact))
            return face with { SurfaceLabel = ReadExactRound(exact) };
        if (definition.TryGetProperty("procedural", out var procedural))
            return face with { ProceduralBlend = ReadProceduralBlend(procedural, domain) };
        Check(_version >= 5, "A native offset definition requires geometry schema version five.");
        if (!definition.TryGetProperty("offset", out var offset))
            throw new NotSupportedException("An offset of a blend needs a certificate for the blend's first partials.");
        Fields(offset, ["base", "distance", "bound", "map"]);
        var map = Member(offset, "map");
        Fields(map, ["a", "b", "swapped"]);
        return face with { SurfaceLabel = new OffsetFaceDefinitionRecord(ReadBlendForm(Member(offset, "base")),
            Scalar(Member(offset, "distance")), Scalar(Member(offset, "bound")),
            new(Point2(Member(map, "a")), Point2(Member(map, "b")), Flag(Member(map, "swapped")))) };
    }

    private ExactRoundSurfaceRecord ReadExactRound(JsonElement round)
    {
        Fields(round, ["class", "supports", "radius", "order", "leader", "inputs", "chamfer", "leader_map", "net_kind"]);
        var @class = EnumValue<ExactRoundClassRecord>(Member(round, "class"));
        var net = EnumValue<ExactRoundNetKindRecord>(Member(round, "net_kind"));
        var supports = Array(Member(round, "supports"), 2);
        var inputs = Member(round, "inputs");
        Fields(inputs, ["uv", "offsets", "centre", "tol", "ball_on_collapsed", "radii_can_change"]);
        var uv = Array(Member(inputs, "uv"), 2);
        var offsets = Array(Member(inputs, "offsets"), 2);
        var radius = Scalar(Member(round, "radius"));
        var firstOffset = Scalar(offsets[0]);
        var secondOffset = Scalar(offsets[1]);
        var tolerance = Scalar(Member(inputs, "tol"));
        var map = Member(round, "leader_map");
        Fields(map, ["a", "b", "along_v"]);

        // SolidCore can derive the two offsets independently at a common ball radius.
        // Stabilize their magnitudes for the exact solver while keeping each contact side.
        var roundoff = Math.Min(tolerance, Math.ScaleB(radius, -49));
        if (@class != ExactRoundClassRecord.Chord && radius > 0 && firstOffset != 0 && secondOffset != 0 &&
            Math.Abs(Math.Abs(firstOffset) - radius) <= roundoff && Math.Abs(Math.Abs(secondOffset) - radius) <= roundoff)
        {
            firstOffset = Math.CopySign(radius, firstOffset);
            secondOffset = Math.CopySign(radius, secondOffset);
        }

        return new(@class, Contact(supports[0], uv[0], firstOffset), Contact(supports[1], uv[1], secondOffset),
            radius, Index(Member(round, "order")), Point3(Member(inputs, "centre")),
            tolerance, Flag(Member(inputs, "ball_on_collapsed")), Flag(Member(inputs, "radii_can_change")),
            Optional(round, "leader") is { } leader ? ReadBlendLeader(leader) : null,
            new(Scalar(Member(map, "a")), Scalar(Member(map, "b")), Flag(Member(map, "along_v"))), net,
            Optional(round, "chamfer") is { } chamfer ? ReadChamfer(chamfer) : null);
    }

    private ExactRoundContactRecord Contact(JsonElement support, JsonElement uv, double offset)
    {
        var (kind, form) = ReadNurbsSupport(support);
        return new(kind, form, Point2(uv), offset);
    }

    private (BlendSupportKindRecord Kind, SurfaceRecord Form) ReadNurbsSupport(JsonElement support)
    {
        Fields(support, ["Nurbs"]);
        var nurbs = Member(support, "Nurbs");
        Fields(nurbs, ["kind", "form", "revolution", "plane"]);
        var kind = EnumValue<BlendSupportKindRecord>(Member(nurbs, "kind"));
        var form = ReadBlendForm(Member(nurbs, "form"));
        if (Optional(nurbs, "revolution") is { } revolution)
            VerifyBlendRevolution(kind, form, revolution);
        if (Optional(nurbs, "plane") is { } plane)
            VerifyBlendPlane(kind, form, plane);
        return (kind, form);
    }

    private static void VerifyBlendRevolution(BlendSupportKindRecord kind, SurfaceRecord form, JsonElement revolution)
    {
        Fields(revolution, ["origin", "x_axis", "y_axis", "radius", "semi_angle_deg"]);
        var frame = CoordinateConversion.ReadFrame(new FrameRecord(Point3(Member(revolution, "origin")),
            Point3(Member(revolution, "x_axis")), Point3(Member(revolution, "y_axis"))));
        var radius = Scalar(Member(revolution, "radius"));
        var angle = Scalar(Member(revolution, "semi_angle_deg"));
        ISurface3d? support = kind switch
        {
            BlendSupportKindRecord.Cylinder when angle == 0 => new CylinderSurface3d(frame, radius),
            BlendSupportKindRecord.Cone when angle != 0 => new ConeSurface3d(frame, radius, angle * (Math.PI / 180)),
            _ => null,
        };
        var spline = ExactRoundBuilder.ReadRoundSupportSpline(SurfaceConverter.ToKernel(form));
        Check(support is not null && spline is not null && spline.LiesOnAnalyticSupport(support),
            "The native support's revolution does not agree with its spline form.");
    }

    private SurfaceRecord ReadBlendForm(JsonElement form)
    {
        Fields(form, ["u_degree", "v_degree", "u_count", "v_count", "u_knots", "v_knots", "points", "weights"]);
        var points = Array(Member(form, "points"));
        var countU = Index(Member(form, "u_count"));
        var countV = Index(Member(form, "v_count"));
        Check((long)countU * countV == points.GetArrayLength(), "The native blend surface control grid has the wrong size.");
        Count(points.GetArrayLength());
        var u = Knots(Member(form, "u_knots"), countU, out var degreeU);
        var v = Knots(Member(form, "v_knots"), countV, out var degreeV);
        Check(degreeU == Index(Member(form, "u_degree")) && degreeV == Index(Member(form, "v_degree")),
            "The native blend surface degrees disagree with its knots.");
        if (Optional(form, "weights") is not { } rawWeights)
            return new SplineSurfaceRecord(degreeU, degreeV, [.. points.EnumerateArray().Select(Point3)], u, v, []);
        var weights = Array(rawWeights, points.GetArrayLength());
        Count(weights.GetArrayLength());
        return new HomogeneousSplineSurfaceRecord(degreeU, degreeV,
            [.. points.EnumerateArray().Select((point, i) => new HomogeneousCoordinate3(Point3(point), Scalar(weights[i])))], u, v);
    }

    private CurveRecord ReadBlendLeader(JsonElement curve)
    {
        Fields(curve, ["dim", "points_3d", "degree", "knots", "points", "weights"]);
        var dimension = Index(Member(curve, "dim"));
        var spatial = Flag(Member(curve, "points_3d"));
        Check(dimension == 2 || dimension == 3 && spatial, "The native blend leader's dimension is invalid.");
        var points = Array(Member(curve, "points"));
        Count(points.GetArrayLength());
        var knots = Knots(Member(curve, "knots"), points.GetArrayLength(), out var degree);
        Check(degree == Index(Member(curve, "degree")), "The native blend leader degree disagrees with its knots.");
        var controls = points.EnumerateArray().Select(point =>
        {
            var p = Point3(point);
            return spatial ? p : p with { Z = 0 };
        });
        if (Optional(curve, "weights") is not { } rawWeights)
            return new SplineCurveRecord(degree, [.. controls], knots, []);
        var weights = Array(rawWeights, points.GetArrayLength());
        Count(weights.GetArrayLength());
        return new HomogeneousSplineCurveRecord(degree,
            [.. controls.Select((point, i) => new HomogeneousCoordinate3(point, Scalar(weights[i])))], knots);
    }

    private static ExactChamferRecord ReadChamfer(JsonElement chamfer)
    {
        Fields(chamfer, ["size", "wedge"]);
        var wedge = Scalar(Member(chamfer, "wedge"));
        var size = Member(chamfer, "size");
        Fields(size, ["Distances", "DistanceAngle", "Chord"]);
        Check(size.EnumerateObject().Count() == 1, "A native chamfer must name one size kind.");
        if (size.TryGetProperty("Distances", out var distances))
        {
            _ = Array(distances, 2);
            return new SetbackChamferRecord(Scalar(distances[0]), Scalar(distances[1]), wedge);
        }
        if (size.TryGetProperty("DistanceAngle", out var angle))
        {
            Fields(angle, ["distance", "angle"]);
            return new AngledChamferRecord(Scalar(Member(angle, "distance")), Scalar(Member(angle, "angle")), wedge);
        }
        return new ChordChamferRecord(Scalar(Member(size, "Chord")), wedge);
    }

    private static T EnumValue<T>(JsonElement value) where T : struct, Enum
    {
        Check(value.ValueKind == JsonValueKind.String, "A native blend kind must be a string.");
        var name = value.GetString();
        Check(Enum.TryParse<T>(name, out var result) && Enum.GetName(result) == name, "The native blend kind is invalid.");
        return result;
    }
}
