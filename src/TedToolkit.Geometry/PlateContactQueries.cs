// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the oriented plane and strip selection in SolidCore's plate_contact.rs.

namespace TedToolkit.Geometry;

/// <summary>Classifies the relationship between two outward unit normals.</summary>
public enum PlateFaceBearing
{
    /// <summary>The normals point in the same direction within the angular slack.</summary>
    Same,
    /// <summary>The normals point in opposite directions within the angular slack.</summary>
    Opposite,
    /// <summary>The normals are perpendicular within the angular slack.</summary>
    Square,
    /// <summary>The normals have an intermediate angle.</summary>
    Oblique,
}

/// <summary>Describes the relative orientation of two plate faces.</summary>
/// <param name="Bearing">The orientation classification.</param>
/// <param name="AngleRadians">The angle between their outward normals in radians.</param>
public readonly record struct PlateFaceAngle(PlateFaceBearing Bearing, double AngleRadians);

/// <summary>Two opposite faces bounding the thickness of a plate across a contact strip.</summary>
/// <param name="Lower">The face with outward normal pointing toward the lower levels.</param>
/// <param name="Upper">The face with outward normal pointing toward the higher levels.</param>
/// <param name="Thickness">The distance between the two face levels.</param>
public readonly record struct PlateThicknessFaces(Plane3d Lower, Plane3d Upper, double Thickness);

/// <summary>Classifies the choice of plate faces that bound the contact strip.</summary>
public enum PlateThicknessStatus
{
    /// <summary>No opposite square-facing pair bounds the strip across its thickness.</summary>
    NoPair,
    /// <summary>Multiple pairs share the least thickness within tolerance.</summary>
    Ambiguous,
    /// <summary>A unique pair determines the thickness.</summary>
    Found,
}

/// <summary>The selected plate thickness or the reason no unique pair was selected.</summary>
/// <param name="Status">The result of the selection.</param>
/// <param name="Faces">The thickness-defining planes when a unique pair exists.</param>
public readonly record struct PlateThicknessResult(PlateThicknessStatus Status, PlateThicknessFaces? Faces = null);

/// <summary>Measures oriented contact geometry for pairs of plates.</summary>
public static partial class PlateContactQueries
{
    private const double AngularSlack = 1e-6;
    private const double UnitSlack = 1.7763568394002505e-15;

    /// <summary>Measures the orientation between two plate normals.</summary>
    /// <param name="first">The first outward unit normal.</param>
    /// <param name="second">The second outward unit normal.</param>
    /// <returns>The relative orientation and angle in radians.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A vector is not finite and unit length.</exception>
    public static PlateFaceAngle GetBearing(Vector3d first, Vector3d second)
    {
        ValidateUnit(first, nameof(first));
        ValidateUnit(second, nameof(second));
        return ReadAngle(first, second);
    }

    /// <summary>Measures the signed offset of a face that opposes and touches the receiving plane.</summary>
    /// <param name="face">The oriented plane of the touching plate's face.</param>
    /// <param name="receiving">The outward oriented receiving plane.</param>
    /// <param name="tolerance">The finite, nonnegative maximum distance from the receiving plane.</param>
    /// <returns>The signed offset along the receiving normal, or null if the face does not oppose and touch the plane.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A plane or tolerance is invalid.</exception>
    public static double? GetTouchOffset(Plane3d face, Plane3d receiving, double tolerance)
    {
        ValidateTolerance(tolerance);
        var faceOffset = ReadPlaneOffset(face, nameof(face));
        var receivingOffset = ReadPlaneOffset(receiving, nameof(receiving));
        if (ReadAngle(receiving.Normal, face.Normal).Bearing != PlateFaceBearing.Opposite)
            return null;
        var delta = -faceOffset - receivingOffset;
        return Math.Abs(delta) <= tolerance ? delta : null;
    }

    /// <summary>Selects the unique narrow pair of outward planes that bounds the thickness across a contact strip.</summary>
    /// <param name="candidates">The outward planar faces incident to the strip.</param>
    /// <param name="contactNormal">The unit outward normal of the receiving plane.</param>
    /// <param name="tolerance">The finite nonnegative tolerance for matching strip levels and thicknesses.</param>
    /// <param name="stripExtent">Reports the minimum and maximum spatial levels along an in-plane direction.</param>
    /// <returns>The thickness-defining pair, a tie, or no pair.</returns>
    /// <exception cref="ArgumentNullException">The projection callback is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A plane, normal, tolerance or projected extent is invalid.</exception>
    public static PlateThicknessResult GetPlateFaces(ReadOnlySpan<Plane3d> candidates, Vector3d contactNormal, double tolerance,
        Func<Vector3d, ParameterInterval> stripExtent)
    {
        ArgumentNullException.ThrowIfNull(stripExtent);
        ValidateTolerance(tolerance);
        ValidateUnit(contactNormal, nameof(contactNormal));
        Span<double> offsets = candidates.Length <= 64 ? stackalloc double[candidates.Length] : new double[candidates.Length];
        for (var i = 0; i < candidates.Length; i++)
            offsets[i] = ReadPlaneOffset(candidates[i], nameof(candidates));

        PlateThicknessFaces? best = null;
        var tied = false;
        for (var i = 0; i < candidates.Length; i++)
        {
            var a = candidates[i];
            if (ReadAngle(contactNormal, a.Normal).Bearing != PlateFaceBearing.Square)
                continue;
            for (var j = i + 1; j < candidates.Length; j++)
            {
                var b = candidates[j];
                if (ReadAngle(a.Normal, b.Normal).Bearing != PlateFaceBearing.Opposite)
                    continue;

                var bLeads = Leads(b.Normal);
                var direction = bLeads ? b.Normal : a.Normal;
                var low = bLeads ? -offsets[i] : -offsets[j];
                var high = bLeads ? offsets[j] : offsets[i];
                var thickness = high - low;
                if (!(thickness > tolerance && double.IsFinite(thickness)))
                    continue;
                var extent = ReadExtent(direction);
                if (Math.Abs(extent.Min - low) > tolerance || Math.Abs(extent.Max - high) > tolerance)
                    continue;
                var cross = contactNormal.Cross(direction);
                if (!cross.TryNormalizeDirection(out var along) || thickness > ReadExtent(along).Length + tolerance)
                    continue;
                if (best is { } current)
                {
                    if (Math.Abs(current.Thickness - thickness) <= tolerance)
                    {
                        tied = true;
                        continue;
                    }
                    if (current.Thickness < thickness)
                        continue;
                }
                best = bLeads ? new(a, b, thickness) : new(b, a, thickness);
                tied = false;
            }
        }

        if (!best.HasValue)
            return new(PlateThicknessStatus.NoPair);
        return tied ? new(PlateThicknessStatus.Ambiguous) : new(PlateThicknessStatus.Found, best);

        ParameterInterval ReadExtent(Vector3d axis)
        {
            var extent = stripExtent(axis);
            if (!double.IsFinite(extent.Min) || !double.IsFinite(extent.Max) || !(extent.Min <= extent.Max))
                throw new ArgumentOutOfRangeException(nameof(stripExtent), "The strip's projected extent is invalid.");
            return extent;
        }
    }

    private static PlateFaceAngle ReadAngle(Vector3d first, Vector3d second)
    {
        var angle = Math.Atan2(first.Cross(second).Length, first.Dot(second));
        var bearing = angle <= AngularSlack ? PlateFaceBearing.Same :
            Math.PI - angle <= AngularSlack ? PlateFaceBearing.Opposite :
            Math.Abs(angle - Math.PI / 2) <= AngularSlack ? PlateFaceBearing.Square : PlateFaceBearing.Oblique;
        return new(bearing, angle);
    }

    private static bool Leads(Vector3d normal) =>
        Math.Abs(normal.X) > AngularSlack ? normal.X > 0 :
        Math.Abs(normal.Y) > AngularSlack ? normal.Y > 0 : normal.Z > 0;

    private static double ReadPlaneOffset(Plane3d plane, string parameterName)
    {
        ValidateUnit(plane.Normal, parameterName);
        var offset = plane.Normal.Dot(plane.Origin.OffsetFrom(default));
        if (!plane.Origin.IsFinite || !double.IsFinite(offset))
            throw new ArgumentOutOfRangeException(parameterName, "The oriented plane must have a finite origin and offset.");
        return offset;
    }

    private static void ValidateUnit(Vector3d normal, string parameterName)
    {
        if (!(Math.Abs(normal.LengthSquared - 1) <= UnitSlack))
            throw new ArgumentOutOfRangeException(parameterName, "The normal must be a finite unit vector.");
    }

    private static void ValidateTolerance(double tolerance)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }
}
