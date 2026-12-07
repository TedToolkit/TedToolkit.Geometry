// Adapts the line–quadric intersection in SolidCore's blend/blend_corner/ball.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Finds the rolling ball shared by a ring of supports and builds its exact spherical corner.</summary>
    /// <param name="supports">At least three planes, or three supports drawn from planes, spheres, cylinders, and cones, in cyclic contact order. The signed offsets have one common magnitude.</param>
    /// <param name="centerHint">A finite point near the intended ball. With two planes it ranks the isolated intersections by distance. With fewer planes it seeds a local solve.</param>
    /// <param name="corner">The open shell bounded by the contact arcs, on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance used to verify tangency to each support.</param>
    /// <param name="inwardNormals">Whether the natural face normals point toward the ball center.</param>
    /// <returns>False if the supports do not give an isolated, usable center or their contacts cannot bound a spherical corner.</returns>
    /// <exception cref="ArgumentException">The hint is nonfinite or the offsets do not describe one positive finite radius.</exception>
    /// <exception cref="ArgumentNullException">A support surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonpositive or nonfinite.</exception>
    public static bool TryCreateBallCorner(ReadOnlySpan<RollingBallSupport> supports, Point3d centerHint,
        [NotNullWhen(true)] out Brep? corner, double tolerance = 1e-8, bool inwardNormals = false)
    {
        if (!centerHint.IsFinite)
            throw new ArgumentException("The center hint must be finite.", nameof(centerHint));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        corner = null;
        if (supports.Length < 3)
            return false;
        var radius = Math.Abs(supports[0].SignedOffset);
        RadialSurfaceEvaluation.RequirePositiveRadius(radius, nameof(supports));

        var planarCount = 0;
        foreach (var support in supports)
        {
            ArgumentNullException.ThrowIfNull(support.Surface);
            if (Math.Abs(support.SignedOffset) != radius)
                throw new ArgumentException("Each support must have the same positive finite offset magnitude.", nameof(supports));
            if (support.Surface is PlanarSurface3d)
                planarCount++;
        }
        if (planarCount == supports.Length)
            return TryCreatePlanarBallCorner(supports, out corner, tolerance, inwardNormals);
        if (supports.Length != 3)
            return false;

        Span<RevolvedSupport> geometry = stackalloc RevolvedSupport[3];
        Span<int> planes = stackalloc int[2];
        var planeIndex = 0;
        var quadric = 0;
        for (var i = 0; i < supports.Length; i++)
        {
            if (!TryReadRevolvedSupport(supports[i].Surface, out geometry[i]) || geometry[i].Kind == BlendSupportKind.Torus)
                return false;
            if (geometry[i].Kind is BlendSupportKind.Sphere or BlendSupportKind.Cylinder &&
                !(geometry[i].Radius + supports[i].SignedOffset > tolerance))
                return false;
            if (geometry[i].Kind == BlendSupportKind.Plane)
                planes[planeIndex++] = i;
            else
                quadric = i;
        }
        Span<Vector3d> contacts = stackalloc Vector3d[3];
        if (planarCount < 2)
            return TryFindCertifiedBallCenter(geometry, supports, centerHint, radius, out var center) &&
                TryReadBallCornerContacts(geometry, supports, center, tolerance, contacts) &&
                BrepPrimitives.TryCreateBallCorner(center, radius, contacts, out corner, inwardNormals);

        var a = planes[0];
        var b = planes[1];
        if (!TryReadOffsetPlaneLine(geometry[a], supports[a].SignedOffset, geometry[b], supports[b].SignedOffset,
                geometry[quadric].Origin, out var line))
            return false;

        Span<double> roots = stackalloc double[2];
        var count = ReadBallCornerRoots(geometry[quadric], supports[quadric].SignedOffset, line, centerHint, roots);
        // Candidate parameters are ordered by distance to the hint's projection on the line.
        for (var i = 0; i < count; i++)
        {
            var candidate = line.Evaluate(roots[i]);
            if (TryReadBallCornerContacts(geometry, supports, candidate, tolerance, contacts) &&
                BrepPrimitives.TryCreateBallCorner(candidate, radius, contacts, out corner, inwardNormals))
                return true;
        }
        return false;
    }

    private static bool TryReadOffsetPlaneLine(RevolvedSupport first, double firstOffset, RevolvedSupport second,
        double secondOffset, Point3d reference, out Line3d line)
    {
        line = default;
        var direction = first.Axis.Cross(second.Axis);
        var square = direction.LengthSquared;
        if (!(square > 1e-12))
            return false;
        var h0 = firstOffset + first.Axis.Dot(first.Origin.OffsetFrom(reference));
        var h1 = secondOffset + second.Axis.Dot(second.Origin.OffsetFrom(reference));
        var relative = second.Axis.Cross(direction).Scale(h0 / square).Add(direction.Cross(first.Axis).Scale(h1 / square));
        var origin = reference.Along(relative, 1);
        if (!origin.IsFinite)
            return false;
        line = new(origin, direction.Divide(Math.Sqrt(square)));
        return true;
    }

    private static int ReadBallCornerRoots(RevolvedSupport support, double offset, Line3d line, Point3d hint, Span<double> roots)
    {
        var radial = line.Origin.OffsetFrom(support.Origin);
        var radialDirection = line.Direction;
        var sectionRadius = support.Radius + offset;
        var sectionSlope = 0d;
        if (support.Kind != BlendSupportKind.Sphere)
        {
            var height = radial.Dot(support.Axis);
            var rise = radialDirection.Dot(support.Axis);
            radial = radial.Subtract(support.Axis.Scale(height));
            radialDirection = radialDirection.Subtract(support.Axis.Scale(rise));
            if (support.Kind == BlendSupportKind.Cone)
            {
                var (sin, cos) = Math.SinCos(support.Additional);
                sectionRadius = support.Radius + (offset + height * sin) / cos;
                sectionSlope = rise * (sin / cos);
            }
        }
        // Rescale the length variable before forming the quadratic. The coupled
        // roots q/a and c/q retain accuracy near zero without subtracting like terms.
        var scale = Math.Max(radial.MaximumMagnitude, Math.Abs(sectionRadius));
        if (!(scale > 0 && double.IsFinite(scale)))
            return 0;
        radial = radial.Divide(scale);
        sectionRadius /= scale;
        var a = radialDirection.LengthSquared - sectionSlope * sectionSlope;
        var b = radial.Dot(radialDirection) - sectionRadius * sectionSlope;
        var length = radial.Length;
        var c = (length - sectionRadius) * (length + sectionRadius);
        if (Math.Abs(a) <= 1e-12)
        {
            if (Math.Abs(b) <= 1e-12)
                return 0;
            roots[0] = -(c / (2 * b)) * scale;
            return 1;
        }
        var discriminant = Math.FusedMultiplyAdd(b, b, -a * c);
        if (!(discriminant >= 0))
            return 0;
        var q = -(b + Math.CopySign(Math.Sqrt(discriminant), b));
        var first = q / a;
        if (discriminant == 0 || q == 0)
        {
            roots[0] = first * scale;
            return 1;
        }
        var second = c / q;
        var hintParameter = hint.OffsetFrom(line.Origin).Dot(line.Direction);
        var midpoint = (first * 0.5 + second * 0.5) * scale;
        if ((hintParameter <= midpoint) != (first <= second))
            (first, second) = (second, first);
        roots[0] = first * scale;
        roots[1] = second * scale;
        return 2;
    }

    private static bool TryReadBallCornerContacts(ReadOnlySpan<RevolvedSupport> geometry, ReadOnlySpan<RollingBallSupport> supports,
        Point3d center, double tolerance, Span<Vector3d> contacts)
    {
        for (var i = 0; i < geometry.Length; i++)
        {
            var shape = geometry[i];
            var offset = supports[i].SignedOffset;
            if (!TryReadSignedDistance(shape, center, out var distance, out var normal) || !(Math.Abs(distance - offset) <= tolerance))
                return false;
            contacts[i] = normal.Scale(-Math.Sign(offset));
            if (shape.Kind == BlendSupportKind.Cone)
            {
                var foot = center.Along(normal, -offset);
                var height = foot.OffsetFrom(shape.Origin).Dot(shape.Axis);
                if (!(shape.Radius + height * Math.Tan(shape.Additional) > tolerance))
                    return false;
            }
        }
        return true;
    }
}
