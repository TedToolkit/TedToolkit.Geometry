// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts WallQuery, WallVerdict, WallRun and WallScan in solidcore-ops/src/wall_scan.rs.

namespace TedToolkit.Geometry.Ops;

/// <summary>Describes the mating plane and samples for a wall scan.</summary>
/// <param name="Faces">One to 64 coplanar mating faces in record order.</param>
/// <param name="Origin">The plane origin where the first wall's thickness is reported.</param>
/// <param name="X">The first in-plane unit axis.</param>
/// <param name="Y">The second in-plane unit axis. X cross Y points into the member.</param>
/// <param name="SectionAxis">The longitudinal member axis used to test for a hollow section.</param>
/// <param name="Reach">Positive scan depth behind the plane, up to 2000 mm.</param>
/// <param name="Front">Distance in front of the plane to check for obstructions, from 0 to 2000 mm.</param>
/// <param name="Points">Up to 4096 sample points in plane coordinates, in mm.</param>
/// <param name="Lines">Up to 256 directed segments in plane coordinates, in mm.</param>
public sealed record WallQuery(BrepFaceId[] Faces, Point3d Origin, Vector3d X, Vector3d Y, Vector3d SectionAxis,
    double Reach, double Front, Point2d[] Points, (Point2d Start, Point2d End)[] Lines);

/// <summary>Classifies a ray along the inward normal of a mating plane.</summary>
public enum WallVerdict
{
    /// <summary>The ray passes through the expected wall or both walls of a tube.</summary>
    Flat,
    /// <summary>The ray enters a concave radius at the mating face.</summary>
    RootRadius,
    /// <summary>The ray enters a convex radius at the mating face.</summary>
    CornerRadius,
    /// <summary>Material extends behind the wall or the exit fails the slope or flatness test.</summary>
    Behind,
    /// <summary>The ray misses the outer boundary of the mating faces.</summary>
    Off,
    /// <summary>The ray passes through an opening inside a mating face.</summary>
    Open,
    /// <summary>Material protrudes in front of the plane.</summary>
    Proud,
}

/// <summary>One interval of a directed scan line.</summary>
/// <param name="From">Fraction along the line where the interval starts, from 0 to 1.</param>
/// <param name="Verdict">Classification up to the next interval or the end of the line.</param>
public readonly record struct WallRun(double From, WallVerdict Verdict);

/// <summary>The wall geometry and classifications in query order.</summary>
/// <param name="Thickness">Depth in mm to the nearest qualifying back plane at the origin, or zero if absent.</param>
/// <param name="Tube">Whether a point or line sample passed through a second wall across an enclosed hollow.</param>
/// <param name="Taper">Whether the nearest qualifying back plane at the origin slopes.</param>
/// <param name="Points">Verdicts at the requested points.</param>
/// <param name="Exits">Exit depths in mm at flat points, including the far wall for a tube. Other points have zero depth.</param>
/// <param name="Lines">Ordered runs for each line, beginning at fraction zero.</param>
/// <param name="RayCount">Total number of ray queries used by the scan.</param>
public sealed record WallScan(double Thickness, bool Tube, bool Taper, WallVerdict[] Points, double[] Exits,
    WallRun[][] Lines, int RayCount)
{
    /// <summary>Minimum cosine between the exit normal and the scan direction, allowing a 14% slope.</summary>
    public const double TaperCosine = 0.990_341_746_674_330_2;

    /// <summary>Line transition resolution in mm. A coarser body tolerance takes precedence.</summary>
    public const double LineTolerance = 0.01;
}
