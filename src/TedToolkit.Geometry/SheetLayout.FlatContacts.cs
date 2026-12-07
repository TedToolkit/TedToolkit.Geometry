// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the flat slit and bend contact measurements in SolidCore's develop/slit.rs and develop/meet.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    /// <summary>Finds the zero-width tear at one end of a flat bend.</summary>
    /// <param name="from">The intersection of the bend end and the continuing panel tangent.</param>
    /// <param name="toward">A point along the bend end toward the panel that ends there.</param>
    /// <param name="depth">The cut's reach back into the continuing panel.</param>
    /// <param name="ends">The ending panel's anchor in its local flat chart.</param>
    /// <param name="along">The location on the anchor, measured from its origin in its direction.</param>
    /// <param name="outline">The ending panel's local outline.</param>
    /// <param name="placement">The orientation and position of that panel in the flat.</param>
    /// <param name="slit">The line from the inset point to the farthest eligible outline corner.</param>
    /// <returns>True when an outline corner on the anchor's end line reaches beyond the tangent.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="outline"/> is null.</exception>
    public static bool TryGetTearSlit(Point2d from, Point2d toward, double depth, SheetJointAnchor ends, double along,
        PlanarProfileLoop outline, RigidTransform2d placement, [NotNullWhen(true)] out ProfileLine? slit)
    {
        ArgumentNullException.ThrowIfNull(outline);
        slit = null;
        if (!TryFlatDirection(toward.OffsetFrom(from), out var direction) || !double.IsFinite(depth) || !double.IsFinite(along))
            return false;
        var corner = ends.Origin.Along(ends.Direction, along);
        var reach = double.NegativeInfinity;
        foreach (var segment in outline.Segments)
        {
            var start = segment.Start;
            if (Math.Abs(start.OffsetFrom(corner).Dot(ends.Direction)) <= 1e-9)
                reach = Math.Max(reach, placement.Transform(start).OffsetFrom(default).Dot(direction));
        }
        var tangent = from.OffsetFrom(default).Dot(direction);
        if (!(reach > tangent + 1e-9 && double.IsFinite(reach)))
            return false;
        slit = new(from.Along(direction, -depth), from.Along(direction, reach - tangent));
        return true;
    }

    /// <summary>Gets the mean of the four tangent endpoints of a bend in the flat sheet.</summary>
    public static Point2d GetFlatBendCenter(ProfileLine near, ProfileLine far) => new(
        (near.Start.X + near.End.X + far.Start.X + far.End.X) * .25,
        (near.Start.Y + near.End.Y + far.Start.Y + far.End.Y) * .25);

    /// <summary>Checks whether two nondegenerate bend directions are nonparallel.</summary>
    /// <param name="first">The near tangent of one flat bend.</param>
    /// <param name="second">The near tangent of the other flat bend.</param>
    /// <returns>True when the absolute sine of the angle between the bends exceeds 10⁻⁶.</returns>
    public static bool FlatBendDirectionsCross(ProfileLine first, ProfileLine second) =>
        TryFlatDirection(first.End.OffsetFrom(first.Start), out var a) &&
        TryFlatDirection(second.End.OffsetFrom(second.Start), out var b) && Math.Abs(a.Cross(b)) > 1e-6;

    /// <summary>Measures flat-sheet material overlap across a bend on the side of the supplied piece.</summary>
    /// <param name="piece">The region whose overrun is measured.</param>
    /// <param name="common">The planar Boolean intersection of the overlapping material.</param>
    /// <param name="near">The first tangent of the bend zone.</param>
    /// <param name="far">The second tangent of the bend zone.</param>
    /// <param name="result">The distance the piece extends beyond the near overlap and the total overlap reach.</param>
    /// <returns>True when the bend direction and the regions' extents can be resolved.</returns>
    /// <exception cref="ArgumentNullException">The piece is null.</exception>
    public static bool TryMeasureFlatOverlap(PlanarProfileRegion piece, ReadOnlySpan<PlanarProfileRegion> common,
        ProfileLine near, ProfileLine far, out (double Overrun, double Overlap) result)
    {
        ArgumentNullException.ThrowIfNull(piece);
        result = default;
        if (!TryFlatDirection(near.End.OffsetFrom(near.Start), out var along) || !TryReadFlatBox(piece.Outer, out var box))
            return false;
        var normal = new Vector2d(-along.Y, along.X);
        var center = GetFlatBendCenter(near, far);
        var midpoint = new Point2d(box.Min.X * .5 + box.Max.X * .5, box.Min.Y * .5 + box.Max.Y * .5);
        if (midpoint.OffsetFrom(center).Dot(normal) < 0)
            normal = -normal;
        if (!TryMeasureFlatExtent(piece.Outer, normal, out var extent))
            return false;
        var min = double.PositiveInfinity;
        var max = double.NegativeInfinity;
        foreach (var region in common)
        {
            if (!TryMeasureFlatExtent(region.Outer, normal, out var next))
                return false;
            min = Math.Min(min, next.Min);
            max = Math.Max(max, next.Max);
        }
        result = (Math.Max(0, extent.Max - min), Math.Max(0, max - min));
        return true;
    }

    /// <summary>Measures the lengths of shared straight boundaries running along or across a bend in the flat.</summary>
    /// <param name="first">The first flat material region, including any inner boundaries.</param>
    /// <param name="second">The other flat material region.</param>
    /// <param name="near">The near tangent of the bend in the flat.</param>
    /// <param name="result">The total shared line lengths along and across the bend.</param>
    /// <returns>True when the bend tangent has a usable direction.</returns>
    public static bool TryMeasureSharedFlatEdges(PlanarProfileRegion first, PlanarProfileRegion second, ProfileLine near,
        out (double Along, double Across) result)
    {
        result = default;
        if (!TryFlatDirection(near.End.OffsetFrom(near.Start), out var bend))
            return false;
        const double contact = 1e-7;
        var others = StraightEdges(second).ToArray();
        foreach (var a in StraightEdges(first))
        {
            var axis = a.End.OffsetFrom(a.Start);
            var length = double.Hypot(axis.X, axis.Y);
            if (!TryFlatDirection(axis, out var direction))
                continue;
            foreach (var b in others)
            {
                var firstOffset = b.Start.OffsetFrom(a.Start);
                var secondOffset = b.End.OffsetFrom(a.Start);
                if (Math.Abs(direction.Cross(firstOffset)) > contact || Math.Abs(direction.Cross(secondOffset)) > contact)
                    continue;
                var (u, v) = (firstOffset.Dot(direction), secondOffset.Dot(direction));
                var lengthShared = Math.Min(Math.Max(u, v), length) - Math.Max(Math.Min(u, v), 0);
                if (lengthShared <= contact)
                    continue;
                if (Math.Abs(direction.Cross(bend)) < .1)
                    result.Along += lengthShared;
                else if (Math.Abs(direction.Dot(bend)) < .1)
                    result.Across += lengthShared;
            }
        }
        return true;

        static IEnumerable<ProfileLine> StraightEdges(PlanarProfileRegion region)
        {
            foreach (var segment in region.Outer.Segments.OfType<ProfileLine>())
                yield return segment;
            if (region.Holes.IsDefaultOrEmpty)
                yield break;
            foreach (var hole in region.Holes)
            foreach (var segment in hole.Segments.OfType<ProfileLine>())
                yield return segment;
        }
    }

    private static bool TryReadFlatBox(PlanarProfileLoop outline, out Bounds2d bounds)
    {
        var box = Bounds2d.Empty;
        foreach (var segment in outline.Segments)
        {
            box = box.Include(segment.Start).Include(segment.End);
            if (segment is ProfileArc arc)
            {
                for (var i = 0; i < 4; i++)
                {
                    var angle = i * Math.PI / 2;
                    if (IsOnFlatArc(arc, angle))
                        box = box.Include(arc.PointAtAngle(angle));
                }
            }
            else if (segment is ProfileConic conic)
                box = box.Include(conic.Apex);
            else if (segment is ProfileBezier bezier)
            {
                foreach (var point in bezier.Controls)
                    box = box.Include(point);
            }
        }
        bounds = box;
        return box.IsBounded;
    }

    private static bool TryMeasureFlatExtent(PlanarProfileLoop outline, Vector2d direction, out (double Min, double Max) extent)
    {
        extent = (double.PositiveInfinity, double.NegativeInfinity);
        if (!Frame3d.TryCreate(default, new(direction.X, -direction.Y, 0), new(direction.Y, direction.X, 0), out var frame))
            return false;
        try
        {
            foreach (var segment in outline.Segments)
            {
                var a = segment.Start.OffsetFrom(default).Dot(direction);
                var b = segment.End.OffsetFrom(default).Dot(direction);
                extent = (Math.Min(extent.Min, Math.Min(a, b)), Math.Max(extent.Max, Math.Max(a, b)));
                if (segment is ProfileArc arc)
                {
                    var angle = Math.Atan2(direction.Y, direction.X);
                    var center = arc.Center.OffsetFrom(default).Dot(direction);
                    if (IsOnFlatArc(arc, angle))
                        extent.Max = Math.Max(extent.Max, center + arc.Radius);
                    if (IsOnFlatArc(arc, angle + Math.PI))
                        extent.Min = Math.Min(extent.Min, center - arc.Radius);
                }
                else if (segment is not ProfileLine)
                {
                    var placement = PlanarProfilePlacement.Lift(segment, frame);
                    if (!placement.Curve.TryGetTightBounds(placement.Interval, 1e-9, out var bound))
                        return false;
                    extent = (Math.Min(extent.Min, bound.Min.X), Math.Max(extent.Max, bound.Max.X));
                }
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return false;
        }
        return double.IsFinite(extent.Min) && double.IsFinite(extent.Max);
    }

    private static bool IsOnFlatArc(ProfileArc arc, double angle)
    {
        var distance = ((angle - arc.StartAngleRadians) * Math.Sign(arc.SweepRadians)) % Math.Tau;
        return (distance < 0 ? distance + Math.Tau : distance) <= Math.Abs(arc.SweepRadians);
    }

    private static bool TryFlatDirection(Vector2d axis, out Vector2d direction)
    {
        direction = default;
        var length = double.Hypot(axis.X, axis.Y);
        if (!(length > 1e-9 && double.IsFinite(length)))
            return false;
        direction = new(axis.X / length, axis.Y / length);
        return true;
    }
}
