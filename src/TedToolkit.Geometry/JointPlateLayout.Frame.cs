// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/plate_layout.rs::plane_point through lines_pass_near
// and feature-frames/src/joint_plate.rs::joint_frame, axes, laid, lifted,
// levels and thin_gaps.

namespace TedToolkit.Geometry;

/// <summary>A projected member segment, with both ends relative to the plate origin in millimetres.</summary>
/// <param name="Start">The first end in the plate plane.</param>
/// <param name="End">The second end in the plate plane.</param>
/// <param name="Direction">The in-plane direction from Start to End, normalized after projection.</param>
public readonly record struct JointPlateProjection(Vector2d Start, Vector2d End, Vector2d Direction);

/// <summary>Why a spatial line cannot be used in the plate plane.</summary>
public enum JointPlateProjectionRefusal
{
    /// <summary>The length is zero or nonfinite.</summary>
    NoLength,
    /// <summary>The absolute normal component of the unit direction exceeds the requested limit.</summary>
    NotParallel,
}

/// <summary>A member's direction in the joint plane and its world-to-section transform.</summary>
/// <param name="Direction">The projected unit direction away from the joint, or along a through member.</param>
/// <param name="Through">Whether the member extends past the joint in both directions.</param>
/// <param name="ToLocal">Maps world points to distances along, left of and above the member axis at the joint.</param>
public readonly record struct JointPlateAxes(Vector2d Direction, bool Through, Transform3d ToLocal);

/// <summary>The footprint and heights of a squarely seated member, in millimetres.</summary>
public readonly record struct JointPlateMember(Vector2d Direction, double Side, double Width, double Flat,
    bool Through, double Start, double End, double Reach, double Top, double Bottom, bool HasBodyEnds = true)
{
    /// <summary>Creates a member with a known support start but no measured body ends for hole placement.</summary>
    /// <remarks>Use measured body bounds before trimming packers or placing the plate in space.</remarks>
    public static JointPlateMember Unmeasured(Vector2d direction, double side, double width, double flat,
        bool through, double start, double reach) => new(direction, side, width, flat, through, start, 0, reach, 0, 0, false);

    /// <summary>The plate support starts at the joint on a through member and at the body end on a branch.</summary>
    public double SupportStart => Through ? 0 : Start;

    /// <summary>The projected body extends both ways on a through member.</summary>
    public JointPlateStrip Strip => new(Direction, Side, Width, Through ? null : Start);
}

/// <summary>Plate extrusion ranges and the individual gaps in input order, in millimetres.</summary>
public sealed record JointPlateLevels(double Top, double Bottom, (double Start, double End) NearPlate,
    (double Start, double End) FarPlate, IReadOnlyList<double> NearGaps, IReadOnlyList<double> FarGaps);

/// <summary>Geometry for joint plates laid over the ends of structural members. Lengths are in millimetres.</summary>
public static partial class JointPlateLayout
{
    private const double MeetingTolerance = .5;
    private const double MaximumCoordinate = 1e6;

    /// <summary>Locates the joint on the selected face by averaging the pairwise intersections of projected member lines.</summary>
    /// <remarks>Parallel pairs contribute no intersection. Each infinite line must pass within 0.5 mm of the mean.
    /// Testing whether the finite member reaches the joint belongs to <see cref="GetMemberAxes"/>.</remarks>
    /// <exception cref="ArgumentException">The face or the two to six members are invalid or have no common meeting.</exception>
    public static Frame3d GetJointFrame(Frame3d face, ReadOnlySpan<LineSegment3d> members)
    {
        ValidatePlateFrame(face);
        if (members.Length is < 2 or > 6)
            throw new ArgumentOutOfRangeException(nameof(members), "A plate joins two to six members.");
        Span<JointPlateProjection> lines = stackalloc JointPlateProjection[members.Length];
        for (var i = 0; i < members.Length; i++)
            lines[i] = ProjectMember(face, members[i]);

        if (!TryMeanIntersection(lines, out var joint))
            throw new ArgumentException("All projected members are parallel.", nameof(members));
        if (!AllLinesPassNear(lines, joint, MeetingTolerance))
            throw new ArgumentException("The member lines miss a common joint.", nameof(members));
        return MovePlateOrigin(face, new(joint.X, joint.Y), 0);
    }

    /// <summary>Classifies a through member or a branch and constructs its local measuring axes.</summary>
    /// <exception cref="ArgumentException">The member is invalid or its projection fails to reach the joint.</exception>
    public static JointPlateAxes GetMemberAxes(Frame3d joint, LineSegment3d member)
    {
        ValidatePlateFrame(joint);
        var line = ProjectMember(joint, member);
        if (!TryLocateAtOrigin(line, MeetingTolerance, out var direction, out var through))
            throw new ArgumentException("The member neither crosses nor ends at the joint.", nameof(member));
        return new(direction, through, GetMemberTransform(joint, direction));
    }

    /// <summary>Maps a world point into the member frame at the joint. The local Y axis points left.</summary>
    /// <param name="joint">The joint plane with its stored X and Y axes.</param>
    /// <param name="direction">The member's unit direction in the joint plane, used as supplied.</param>
    /// <returns>The world-to-member transform, including translation by the projected joint origin.</returns>
    public static Transform3d GetMemberTransform(Frame3d joint, Vector2d direction)
    {
        var z = joint.XAxis.Cross(joint.YAxis);
        var x = joint.XAxis.Scale(direction.X).Add(joint.YAxis.Scale(direction.Y));
        var y = z.Cross(x);
        var origin = joint.Origin.OffsetFrom(default);
        return new(new(-x.Dot(origin), -y.Dot(origin), -z.Dot(origin)),
            new(x.X, y.X, z.X), new(x.Y, y.Y, z.Y), new(x.Z, y.Z, z.Z));
    }

    /// <summary>Reads a tube's exact bounds in member coordinates. Its two section sizes can be in either order.</summary>
    /// <exception cref="ArgumentException">The bounds, section, outer corner radius or reach are invalid.</exception>
    /// <exception cref="NotSupportedException">The section is turned off square to the plate.</exception>
    public static JointPlateMember MeasureMember(JointPlateAxes axes, Bounds3d bounds, double sectionWidth,
        double sectionHeight, double outerRadius, double reach)
    {
        var low = bounds.Min;
        var high = bounds.Max;
        if (!bounds.IsValid || !WithinLimit(low) || !WithinLimit(high) || low.Y >= high.Y ||
            !(sectionWidth > 0 && sectionWidth <= MaximumCoordinate && sectionHeight > 0 && sectionHeight <= MaximumCoordinate) ||
            !(outerRadius >= 0 && outerRadius <= MaximumCoordinate && Math.Abs(reach) <= MaximumCoordinate))
            throw new ArgumentException("Invalid member bounds, section dimensions, corner radius or reach.");
        var width = high.Y - low.Y;
        var depth = high.Z - low.Z;
        if (!(Same(width, sectionWidth) && Same(depth, sectionHeight) || Same(width, sectionHeight) && Same(depth, sectionWidth)))
            throw new NotSupportedException("The member is turned off square to the plate.");
        var flat = width - 2 * outerRadius;
        if (flat < 0)
            throw new ArgumentOutOfRangeException(nameof(outerRadius));
        return new(axes.Direction, (low.Y + high.Y) * .5, width, flat, axes.Through, low.X, high.X, reach, high.Z, low.Z);

        static bool Same(double a, double b) => Math.Abs(a - b) <= 1e-6 * Math.Max(a, b);
    }

    /// <summary>Offsets a plate or packer plane by a signed height along its normal.</summary>
    /// <exception cref="ArgumentException">The frame is invalid or the height exceeds the finite coordinate range.</exception>
    public static Frame3d Lift(Frame3d frame, double height)
    {
        ValidatePlateFrame(frame);
        if (!(Math.Abs(height) <= MaximumCoordinate))
            throw new ArgumentOutOfRangeException(nameof(height));
        return MovePlateOrigin(frame, default, height);
    }

    /// <summary>Finds the highest and lowest faces, the two outward extrusion ranges and all packer gaps.</summary>
    /// <exception cref="ArgumentException">Requires two to six finite height pairs and a positive thickness up to 1e6 mm.</exception>
    public static JointPlateLevels GetLevels(ReadOnlySpan<JointPlateMember> members, double thickness)
    {
        if (members.Length is < 2 or > 6)
            throw new ArgumentOutOfRangeException(nameof(members), "A plate joins two to six members.");
        if (!(thickness > 0 && thickness <= MaximumCoordinate))
            throw new ArgumentOutOfRangeException(nameof(thickness));
        var top = double.NegativeInfinity;
        var bottom = double.PositiveInfinity;
        foreach (var member in members)
        {
            if (!(Math.Abs(member.Top) <= MaximumCoordinate && Math.Abs(member.Bottom) <= MaximumCoordinate))
                throw new ArgumentException("Invalid member heights.", nameof(members));
            top = Math.Max(top, member.Top);
            bottom = Math.Min(bottom, member.Bottom);
        }

        var near = new double[members.Length];
        var far = new double[members.Length];
        for (var i = 0; i < members.Length; i++)
        {
            near[i] = top - members[i].Top;
            far[i] = members[i].Bottom - bottom;
        }
        return new(top, bottom, (0, thickness), (-thickness, 0), Array.AsReadOnly(near), Array.AsReadOnly(far));
    }

    /// <summary>Lists gaps above the flush tolerance but too thin for a 0.5 mm packer, in member order.</summary>
    public static IReadOnlyList<(int Index, double Gap)> GetThinGaps(IReadOnlyList<double> gaps)
    {
        ArgumentNullException.ThrowIfNull(gaps);
        var thin = new List<(int, double)>();
        for (var i = 0; i < gaps.Count; i++)
            if (gaps[i] is > 1e-6 and < .5)
                thin.Add((i, gaps[i]));
        return thin;
    }

    private static Frame3d MovePlateOrigin(Frame3d frame, Point2d point, double height)
    {
        var origin = PlatePoint(frame, point, height);
        if (!Frame3d.TryReadOrthonormalAxes(origin, frame.XAxis, frame.YAxis, out var result))
            throw new ArgumentException("The plate origin must be finite.", nameof(frame));
        return result;
    }

    private static bool WithinLimit(Point3d point) => point.MaximumMagnitude <= MaximumCoordinate;

    private static void ValidatePlateFrame(Frame3d frame)
    {
        if (!IsOrthonormalPlane(frame.Origin, frame.XAxis, frame.YAxis))
            throw new ArgumentException("The plate requires a finite orthonormal frame.", nameof(frame));
    }

    private static JointPlateProjection ProjectMember(Frame3d frame, LineSegment3d line)
    {
        if (!WithinLimit(line.Start) || !WithinLimit(line.End))
            throw new ArgumentException("Member endpoints must be finite and within 1e6 mm on each axis.", nameof(line));
        if (!TryProjectLine(frame, line, 1e-6, out var projection, out var refusal))
        {
            if (refusal == JointPlateProjectionRefusal.NoLength)
                throw new ArgumentException("A member must have positive length.", nameof(line));
            throw new ArgumentException("The member must run parallel to the plate.", nameof(line));
        }
        if (!double.IsFinite(projection.Direction.LengthSquared))
            throw new ArgumentException("The projected member has no direction.", nameof(line));
        return projection;
    }

    /// <summary>Evaluates plate coordinates and then adds the elevation along the stored axes' cross product.</summary>
    /// <remarks>The normal is not rescaled. Nonfinite coordinates propagate through the calculation.</remarks>
    public static Point3d PlatePoint(Frame3d frame, Point2d coordinates, double level) =>
        frame.EvaluatePlane(coordinates).Along(frame.XAxis.Cross(frame.YAxis), level);

    /// <summary>Tests a finite plane for unit axis lengths and perpendicularity, each within 1e-12.</summary>
    /// <remarks>Checks the raw directions before fitting or normalizing the axes.</remarks>
    public static bool IsOrthonormalPlane(Point3d origin, Vector3d xAxis, Vector3d yAxis)
    {
        const double tolerance = 1e-12;
        return origin.IsFinite && xAxis.IsFinite && yAxis.IsFinite &&
            Math.Abs(Math.Sqrt(xAxis.LengthSquared) - 1) <= tolerance &&
            Math.Abs(Math.Sqrt(yAxis.LengthSquared) - 1) <= tolerance && Math.Abs(xAxis.Dot(yAxis)) <= tolerance;
    }

    /// <summary>Projects two endpoints and normalizes the line's direction in plate coordinates.</summary>
    /// <param name="frame">The plate plane, assumed orthonormal.</param>
    /// <param name="line">The directed segment in world coordinates, in millimetres.</param>
    /// <param name="flat">Upper bound on the absolute normal component of the unit direction.</param>
    /// <param name="projection">Projected coordinates and direction on success.</param>
    /// <param name="refusal">The first failed length or slope test, otherwise null.</param>
    /// <returns>False for a zero or nonfinite length, or if the absolute rise per unit length is greater than flat.</returns>
    /// <remarks>A NaN limit disables the slope test. A limit of one can admit a vertical line with an undefined
    /// projected direction. The frame recipe additionally bounds endpoints and uses 1e-6.</remarks>
    public static bool TryProjectLine(Frame3d frame, LineSegment3d line, double flat,
        out JointPlateProjection projection, out JointPlateProjectionRefusal? refusal)
    {
        projection = default;
        var offset = line.End.OffsetFrom(line.Start);
        var length = Math.Sqrt(offset.LengthSquared);
        if (!(double.IsFinite(length) && length > 0))
        {
            refusal = JointPlateProjectionRefusal.NoLength;
            return false;
        }
        var unit = offset.Scale(1 / length);
        if (Math.Abs(unit.Dot(frame.XAxis.Cross(frame.YAxis))) > flat)
        {
            refusal = JointPlateProjectionRefusal.NotParallel;
            return false;
        }

        var direction = new Vector2d(unit.Dot(frame.XAxis), unit.Dot(frame.YAxis));
        var span = direction.Length;
        var a = frame.DropToPlane(line.Start);
        var b = frame.DropToPlane(line.End);
        projection = new(new(a.X, a.Y), new(b.X, b.Y), new(direction.X / span, direction.Y / span));
        refusal = null;
        return true;
    }

    /// <summary>Classifies a projected segment as running through or ending at the plate origin.</summary>
    /// <param name="line">The endpoints and unit direction as projected on the plate.</param>
    /// <param name="tolerance">Meeting tolerance in millimetres.</param>
    /// <param name="direction">The original direction for a crossing or start, reversed for an end.</param>
    /// <param name="through">True for a crossing more than the tolerance past both ends of the meeting zone.</param>
    /// <returns>False if any coordinate or the tolerance is nonfinite, or the line misses the joint.</returns>
    public static bool TryLocateAtOrigin(JointPlateProjection line, double tolerance,
        out Vector2d direction, out bool through)
    {
        var (a, b, u) = line;
        direction = default;
        through = false;
        if (!(double.IsFinite(a.X) && double.IsFinite(a.Y) && double.IsFinite(b.X) && double.IsFinite(b.Y) &&
            double.IsFinite(u.X) && double.IsFinite(u.Y) && double.IsFinite(tolerance)))
            return false;

        if (Math.Abs(a.Cross(u)) <= tolerance && a.Dot(u) < -tolerance && b.Dot(u) > tolerance)
        {
            direction = u;
            through = true;
            return true;
        }
        if (a.Length <= tolerance)
        {
            direction = u;
            return true;
        }
        if (b.Length <= tolerance)
        {
            direction = -u;
            return true;
        }
        return false;
    }

    /// <summary>Averages the intersections of all nonparallel pairs of infinite projected lines.</summary>
    /// <remarks>The caller supplies unit directions and bounds the quadratic pair count.</remarks>
    /// <returns>False when there are no nonparallel pairs.</returns>
    public static bool TryMeanIntersection(ReadOnlySpan<JointPlateProjection> lines, out Vector2d point)
    {
        var sum = new Vector2d();
        var count = 0d;
        for (var i = 0; i < lines.Length; i++)
        {
            var a = lines[i];
            foreach (var b in lines[(i + 1)..])
            {
                var denominator = a.Direction.Cross(b.Direction);
                if (!(Math.Abs(denominator) >= ParallelTolerance))
                    continue;
                var distance = (b.Start - a.Start).Cross(b.Direction) / denominator;
                sum += a.Start + a.Direction * distance;
                count++;
            }
        }
        point = count > 0 ? sum * (1d / count) : default;
        return count > 0;
    }

    /// <summary>Tests the perpendicular distance to each infinite line whose projected direction is a unit vector.</summary>
    /// <returns>True when every distance is at most the tolerance in millimetres, including for no lines.</returns>
    public static bool AllLinesPassNear(ReadOnlySpan<JointPlateProjection> lines, Vector2d point, double tolerance)
    {
        foreach (var line in lines)
            if (!(Math.Abs((point - line.Start).Cross(line.Direction)) <= tolerance))
                return false;
        return true;
    }
}
