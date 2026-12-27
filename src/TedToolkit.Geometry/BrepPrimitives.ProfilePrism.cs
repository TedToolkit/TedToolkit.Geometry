// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's prism/extrude.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Extrudes a single planar region with its holes to a capped solid.</summary>
    /// <param name="region">The closed planar material boundary and its interior hole loops.</param>
    /// <param name="frame">The orthonormal chart whose normal is the sweep direction.</param>
    /// <param name="lowerLevel">The signed normal level of the first cap.</param>
    /// <param name="upperLevel">The signed normal level of the last cap, above the first.</param>
    /// <param name="joinTolerance">The positive base tolerance for matching profile joints.</param>
    /// <param name="zoneTolerance">The positive distance for circular edge construction.</param>
    /// <returns>The resulting manifold solid.</returns>
    /// <exception cref="ArgumentException">The profile cannot form a single solid or the placement frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A level or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The placed profile or swept solid exceeds double precision.</exception>
    public static Brep CreateProfilePrism(PlanarProfileRegion region, Frame3d frame, double lowerLevel, double upperLevel,
        double joinTolerance = 1e-7, double zoneTolerance = Brep.DefaultTolerance)
    {
        ArgumentNullException.ThrowIfNull(region);
        var height = upperLevel - lowerLevel;
        if (!(height > 0 && double.IsFinite(height) && double.IsFinite(lowerLevel) && double.IsFinite(upperLevel)))
            throw new ArgumentOutOfRangeException(nameof(upperLevel), "Prism levels must be finite and increasing with finite separation.");
        if (PlanarProfileTopology.GetRefusal([region], joinTolerance, zoneTolerance) is { } refusal)
            throw new ArgumentException($"The planar topology profile was refused ({refusal}).", nameof(region));

        var count = region.Outer.Segments.Length;
        if (!region.Holes.IsDefaultOrEmpty)
            foreach (var hole in region.Holes)
                count += hole.Segments.Length;
        var curves = new BSplineCurve[count];
        var next = 0;
        LiftLoop(region.Outer);
        if (!region.Holes.IsDefaultOrEmpty)
            foreach (var hole in region.Holes)
                LiftLoop(hole);
        var sweep = CreateLinearSweepCore(curves, frame.ZAxis, height, 1, capEnds: true, tolerance: 10 * joinTolerance,
            labelWall: null, analyticCaps: true, analyticWalls: true);
        if (!sweep.IsManifoldSolid || sweep.GetMaterialCensus().SolidCount != 1)
            throw new ArgumentException("The supplied loops cannot form a single capped solid.", nameof(region));
        return sweep;

        void LiftLoop(PlanarProfileLoop loop)
        {
            foreach (var segment in loop.Segments)
            {
                var placed = PlanarProfilePlacement.LiftForTopology(segment, frame, lowerLevel, zoneTolerance);
                curves[next++] = placed.Curve switch
                {
                    LineSegment3d line => line.ToBSplineCurve(),
                    Circle3d circle => new CircularArc3d(circle, placed.Interval.Min, placed.Interval.Max).ToBSplineCurve(),
                    BSplineCurve spline => spline,
                    _ => throw new ArgumentException("The placed profile curve cannot be swept.", nameof(region)),
                };
            }
        }
    }

    /// <summary>Returns positive and negative wing levels for a symmetric extrusion.</summary>
    /// <param name="gap">The clearance from the central plane, as a magnitude.</param>
    /// <param name="halfLength">The nonnegative extent of each wing.</param>
    /// <returns>The positive wing followed by the negative wing.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The levels are invalid or exceed the finite range.</exception>
    public static (ParameterInterval Positive, ParameterInterval Negative) GetSymmetricPrismIntervals(double gap, double halfLength)
    {
        gap = Math.Abs(gap);
        var outer = gap + halfLength;
        if (!(halfLength >= 0 && double.IsFinite(outer)))
            throw new ArgumentOutOfRangeException(nameof(halfLength));
        return (new(gap, outer), new(-outer, -gap));
    }

    /// <summary>Returns near and middle probe points in both wings of a symmetric extrusion.</summary>
    /// <param name="basePoint">The point from which the signed distances are measured.</param>
    /// <param name="normal">The displacement direction, normally the unit frame normal.</param>
    /// <param name="startOffset">The signed base-plane offset used to position the symmetric wings.</param>
    /// <param name="totalLength">The overall extent, shared equally by the two wings.</param>
    /// <param name="nearLimit">The finite nonnegative maximum displacement of a near probe from its wing's inner level.</param>
    /// <returns>Positive near, positive middle, negative near, and negative middle points.</returns>
    /// <exception cref="ArgumentException">The inputs or calculated coordinates are invalid.</exception>
    public static (Point3d PositiveNear, Point3d PositiveMiddle, Point3d NegativeNear, Point3d NegativeMiddle)
        GetSymmetricPrismProbePoints(Point3d basePoint, Vector3d normal, double startOffset, double totalLength, double nearLimit)
    {
        if (!(basePoint.IsFinite && normal.IsFinite && double.IsFinite(startOffset) && double.IsFinite(totalLength) &&
              nearLimit >= 0 && double.IsFinite(nearLimit)))
            throw new ArgumentException("Prism probes require finite offsets and a nonnegative finite near distance.");
        var gap = Math.Abs(startOffset);
        var middle = Math.Abs(totalLength) * .25;
        var near = Math.Min(middle, nearLimit);
        return (Probe(-startOffset + gap + near), Probe(-startOffset + gap + middle),
            Probe(-startOffset - gap - near), Probe(-startOffset - gap - middle));

        Point3d Probe(double delta)
        {
            var point = basePoint.Along(normal, delta);
            return point.IsFinite ? point : throw new ArgumentException("A prism probe exceeds the finite coordinate range.");
        }
    }
}
