// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts EndChamfer, chamfer_section and chamfer_plane in solidcore/src/teeth/section.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Why a chamfer tool section cannot be made at the end of a round face.</summary>
public enum EndChamferRefusal
{
    /// <summary>The section can be made.</summary>
    None,
    /// <summary>A required input or output coordinate is not finite.</summary>
    Nonfinite,
    /// <summary>The round face or one of the chamfer setbacks has no positive size.</summary>
    NoSize,
    /// <summary>A step leaves no exposed corner to chamfer.</summary>
    NoCorner,
    /// <summary>The tool section reaches the axis or passes through it.</summary>
    ReachesAxis,
}

/// <summary>The counterclockwise corners of a chamfer tool in a plane containing the round face's axis.</summary>
/// <param name="Corners">The section polygons' corners measured radially and axially from the face end.</param>
/// <param name="SlopeIndex">The zero-based edge index of the angled cut. The edge ends at the next corner, wrapping to zero.</param>
public sealed record EndChamferSection(ImmutableArray<Point2d> Corners, int SlopeIndex);

/// <summary>The axial and radial setbacks of a chamfer at the end of a round face.</summary>
/// <param name="Radius">The round face's radius.</param>
/// <param name="RadialSetback">The chamfer setback measured across the end.</param>
/// <param name="AxialSetback">The chamfer setback measured along the face.</param>
/// <param name="BeyondFaceEnd">The axial distance by which the body end lies past the face end.</param>
/// <param name="FlushRadius">The radius of a step that continues past the face end, when present.</param>
public readonly record struct EndChamfer(double Radius, double RadialSetback, double AxialSetback, double BeyondFaceEnd,
    double? FlushRadius = null)
{
    /// <summary>Constructs the radial and axial polygon used as the chamfer tool's section.</summary>
    /// <param name="margin">The additional reach beyond the face and body end.</param>
    /// <param name="materialSide">Inside for the outside of a shaft or outside for the inside of a bore.</param>
    /// <param name="section">The section on success.</param>
    /// <param name="refusal">Why the section could not be made.</param>
    public bool TryCreateSection(double margin, ToothMaterialSide materialSide, [NotNullWhen(true)] out EndChamferSection? section,
        out EndChamferRefusal refusal)
    {
        if (materialSide is not ToothMaterialSide.Inside and not ToothMaterialSide.Outside)
            throw new ArgumentOutOfRangeException(nameof(materialSide));
        section = null;
        if (!(double.IsFinite(Radius) && double.IsFinite(RadialSetback) && double.IsFinite(AxialSetback) &&
              double.IsFinite(BeyondFaceEnd) && double.IsFinite(margin)))
        {
            refusal = EndChamferRefusal.Nonfinite;
            return false;
        }
        if (!(Radius > 0 && RadialSetback > 0 && AxialSetback > 0))
        {
            refusal = EndChamferRefusal.NoSize;
            return false;
        }
        var outside = materialSide == ToothMaterialSide.Inside;
        var sign = outside ? 1 : -1;
        var onEnd = new Point2d(Radius - sign * RadialSetback, -BeyondFaceEnd);
        var onFace = new Point2d(Radius, -BeyondFaceEnd + AxialSetback);
        var along = onFace.OffsetFrom(onEnd);
        var extra = margin / Math.Min(RadialSetback, AxialSetback);
        var top = onFace.Along(along, extra);
        var low = FlushRadius.HasValue ? onEnd : onEnd.Along(along, -extra);
        var corner = new Point2d(top.X, low.Y);
        ImmutableArray<Point2d> points;
        var slope = 2;
        if (FlushRadius is { } neck && (outside ? neck > low.X : neck < low.X))
        {
            if (outside ? neck >= Radius : neck <= Radius)
            {
                refusal = EndChamferRefusal.NoCorner;
                return false;
            }
            var clamped = new Point2d(neck, low.Y);
            var cut = new Point2d(neck, low.Y + AxialSetback * (outside ? neck - low.X : low.X - neck) / RadialSetback);
            points = outside ? [clamped, corner, top, cut] : [corner, clamped, cut, top];
        }
        else if (outside)
            points = [low, corner, top];
        else
        {
            points = [corner, low, top];
            slope = 1;
        }

        if (points.Any(point => !point.IsFinite))
        {
            refusal = EndChamferRefusal.Nonfinite;
            return false;
        }
        if (points.Any(point => !(point.X > 0)))
        {
            refusal = EndChamferRefusal.ReachesAxis;
            return false;
        }
        section = new(points, slope);
        refusal = EndChamferRefusal.None;
        return true;
    }

    /// <summary>Places the section through the axis of an end plane, with section X radial and Y along the axis.</summary>
    /// <param name="endPlane">The plane normal to the axis at the end of the round face.</param>
    /// <param name="inward">The signed axial scale applied to the end plane normal. Use 1 or -1 for unit travel.</param>
    /// <param name="seamRadians">The angular position of the radial X direction in the end plane.</param>
    public static Transform3d GetSectionPlacement(Frame3d endPlane, double inward, double seamRadians) =>
        GetSectionPlacement(new Transform3d(endPlane.Origin, endPlane.XAxis, endPlane.YAxis), inward, seamRadians);

    /// <summary>Places the section using the supplied radial axes and their cross product in the end plane.</summary>
    /// <param name="endPlane">The origin and basis vectors of the end plane.</param>
    /// <param name="inward">The signed scale of the end plane's axial normal.</param>
    /// <param name="seamRadians">The angular position of the radial X direction in the end plane.</param>
    public static Transform3d GetSectionPlacement(Transform3d endPlane, double inward, double seamRadians)
    {
        var (sine, cosine) = Math.SinCos(seamRadians);
        return new(endPlane.Origin, endPlane.XAxis.Scale(cosine).Add(endPlane.YAxis.Scale(sine)),
            endPlane.XAxis.Cross(endPlane.YAxis).Scale(inward));
    }
}
