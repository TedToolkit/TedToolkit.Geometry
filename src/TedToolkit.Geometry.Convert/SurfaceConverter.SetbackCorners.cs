// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the setback corner exchange in SolidCore's surface/procedural_blend/convert.rs.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

public static partial class SurfaceConverter
{
    private static SetbackCornerSurfaceRecord WriteSetbackCorner(SetbackCornerSurface3d patch) =>
        new(WriteSetbackDefinition(patch.Definition), WriteSpline(patch.Surface));

    internal static SetbackCornerDefinitionRecord WriteSetbackDefinition(SetbackCornerFaceLabel patch,
        Dictionary<SetbackFillDefinition3d, SetbackFillRecord>? fills = null)
    {
        var definition = patch.Fill;
        if (fills is not null && fills.TryGetValue(definition, out var existing))
            return new(existing, patch.PatchIndex);
        var fill = new SetbackFillRecord(
            [.. definition.Faces.Select(WriteSetbackSupport)],
            [.. definition.Rounds.Select(round => new SetbackRoundRecord(WriteSpline(round.Surface),
                round.Along == SurfaceParameterAxis.U, round.End, round.CornerAbove))],
            definition.Order, definition.Tolerance, definition.Convex, definition.Containment);
        fills?.Add(definition, fill);
        return new(fill, patch.PatchIndex);
    }

    private static SetbackCornerSurface3d ReadSetbackCorner(SetbackCornerSurfaceRecord patch)
    {
        patch.ValidateStructure();
        try
        {
            return SetbackCornerSurface3d.Rebuild(ReadSetbackDefinition(patch.Definition), ReadSpline(patch.Form));
        }
        catch (ArithmeticException error)
        {
            throw new ArgumentException("The setback corner rule cannot be certified.", nameof(patch), error);
        }
    }

    internal static SetbackCornerFaceLabel ReadSetbackDefinition(SetbackCornerDefinitionRecord patch, SetbackFillImports? cache = null)
    {
        patch.ValidateStructure();
        var definition = cache is null ? ReadSetbackFill(patch.Fill) : cache.GetOrCreate(patch.Fill);
        return new(definition, patch.PatchIndex);
    }

    private static SetbackFillDefinition3d ReadSetbackFill(SetbackFillRecord fill)
    {
        return new([.. fill.Planes.Select(ReadSetbackSupport)],
            [.. fill.Rounds.Select(round => new SetbackRound(ReadSpline(round.Form),
                round.AlongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V, round.End, round.CornerAbove))],
            fill.Order, fill.Tolerance, fill.Convex, fill.Containment);
    }

    private static SetbackPlaneRecord WriteSetbackSupport(SetbackFace face)
    {
        var normal = Write(face.DefinitionNormal);
        var inside = face.OrientOffset(1) > 0;
        return face.Surface switch
        {
            PlanarSurface3d plane => new(Write(plane.Origin), normal),
            CylinderSurface3d cylinder => new(Write(cylinder.Frame.Origin), normal)
            {
                Quadric = new(SetbackQuadricKind.Cylinder, Write(cylinder.Frame.ZAxis), cylinder.Radius, 0, inside),
            },
            ConeSurface3d cone => new(Write(cone.Frame.Origin), normal)
            {
                Quadric = new(SetbackQuadricKind.Cone, Write(cone.Frame.ZAxis), cone.RadiusAtOrigin, cone.Slope, inside),
            },
            SphereSurface3d sphere => new(Write(sphere.Frame.Origin), normal)
            {
                Quadric = new(SetbackQuadricKind.Sphere, Write(sphere.Frame.ZAxis), sphere.Radius, 0, inside),
            },
            _ => throw new InvalidOperationException("The setback support is not a supported quadric."),
        };
    }

    private static SetbackFace ReadSetbackSupport(SetbackPlaneRecord record)
    {
        var point = Read(record.Point);
        var normal = ReadVector(record.Normal);
        if (record.Quadric is not { } quadric)
        {
            var plane = Frame3d.FromPlane(normal, 0);
            return new(new PlanarSurface3d(point, plane.XAxis, plane.YAxis), normal);
        }

        var frame = Frame3d.FromPlane(ReadVector(quadric.Axis), 0).Translate(point.OffsetFrom(default));
        ISurface3d surface = quadric.Kind switch
        {
            SetbackQuadricKind.Cylinder => new CylinderSurface3d(frame, quadric.Radius),
            SetbackQuadricKind.Cone => new ConeSurface3d(frame, quadric.Radius, Math.Atan(quadric.Slope)),
            SetbackQuadricKind.Sphere => new SphereSurface3d(frame, quadric.Radius),
            _ => throw new ArgumentException("Unsupported setback quadric.", nameof(record)),
        };
        return new(surface, normal, quadric.MaterialInside);
    }

    // JSON gives each face its own copy of the data. Share the rebuild only
    // after comparing the complete definitions, including every round control.
    internal sealed class SetbackFillImports
    {
        private readonly List<(SetbackFillRecord Record, SetbackFillDefinition3d Definition)> _loaded = [];

        internal SetbackFillDefinition3d GetOrCreate(SetbackFillRecord fill)
        {
            foreach (var entry in _loaded)
                if (SameFill(entry.Record, fill))
                    return entry.Definition;
            var built = ReadSetbackFill(fill);
            _loaded.Add((fill, built));
            return built;
        }

        private static bool SameFill(SetbackFillRecord a, SetbackFillRecord b)
        {
            if (ReferenceEquals(a, b))
                return true;
            if (a.Order != b.Order || a.Convex != b.Convex || a.Containment != b.Containment || a.Tolerance != b.Tolerance ||
                !a.Planes.AsSpan().SequenceEqual(b.Planes.AsSpan()) || a.Rounds.Length != b.Rounds.Length)
                return false;
            for (var i = 0; i < a.Rounds.Length; i++)
            {
                var first = a.Rounds[i];
                var second = b.Rounds[i];
                if (first.End != second.End || first.AlongU != second.AlongU || first.CornerAbove != second.CornerAbove ||
                    !SameForm(first.Form, second.Form))
                    return false;
            }
            return true;
        }

        private static bool SameForm(SplineSurfaceRecord a, SplineSurfaceRecord b) =>
            a.DegreeU == b.DegreeU && a.DegreeV == b.DegreeV && a.Controls.AsSpan().SequenceEqual(b.Controls.AsSpan()) &&
            a.KnotsU.AsSpan().SequenceEqual(b.KnotsU.AsSpan()) && a.KnotsV.AsSpan().SequenceEqual(b.KnotsV.AsSpan()) &&
            a.Weights.AsSpan().SequenceEqual(b.Weights.AsSpan());
    }
}
