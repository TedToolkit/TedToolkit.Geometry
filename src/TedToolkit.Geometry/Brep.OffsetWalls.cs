// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/offset_wall.rs::analytic_thickness and the analytic branch of offset_relation.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Reads the nominal distance between two analytic offset supports.</summary>
    /// <param name="face">The first support face on this body.</param>
    /// <param name="other">The body carrying the second support. It can be this body.</param>
    /// <param name="otherFace">The second support face on <paramref name="other"/>.</param>
    /// <returns>The distance in model units, or null if the supports disagree or the distance is within the model zone.</returns>
    /// <remarks>Checks the underlying planes, cylinders, cones, spheres or ring tori using the first body's tolerance
    /// and the kernel half-degree angular tolerance. Face trims, occupancy and face-use senses are independent of this query.</remarks>
    /// <exception cref="ArgumentNullException">The second body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID is invalid.</exception>
    public double? GetAnalyticOffsetThickness(BrepFaceId face, Brep other, BrepFaceId otherFace)
    {
        ArgumentNullException.ThrowIfNull(other);
        return MeasureAnalyticWall(RequireFaceForQuery(face), other.RequireFaceForQuery(otherFace))?.Thickness;
    }

    /// <summary>Checks the analytic support offset against a measured thickness and a deviation budget.</summary>
    /// <param name="face">The first support face on this body.</param>
    /// <param name="other">The body carrying the second support. It can be this body.</param>
    /// <param name="otherFace">The second support face on <paramref name="other"/>.</param>
    /// <param name="reading">The finite positive thickness measured in model units.</param>
    /// <param name="budget">The finite positive limit for both the reading error and the alignment bound.</param>
    /// <returns>The nominal thickness and its deviation bound over the two face charts, or null if the
    /// analytic relation cannot be established within the budget.</returns>
    /// <remarks>The caller determines which faces bound the same material. This checks their analytic geometry.</remarks>
    /// <exception cref="ArgumentNullException">The second body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID, thickness reading or budget is invalid.</exception>
    public (double Thickness, double Bound)? GetAnalyticOffsetRelation(BrepFaceId face, Brep other, BrepFaceId otherFace,
        double reading, double budget)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (!(double.IsFinite(reading) && reading > 0))
            throw new ArgumentOutOfRangeException(nameof(reading));
        if (!(double.IsFinite(budget) && budget > 0))
            throw new ArgumentOutOfRangeException(nameof(budget));
        var first = RequireFaceForQuery(face);
        var second = other.RequireFaceForQuery(otherFace);
        if (MeasureAnalyticWall(first, second) is not { } wall || Math.Abs(wall.Thickness - reading) > budget)
            return null;

        var bound = wall.Offset;
        if (wall.Slope > 0)
        {
            var a = new BrepFaceSurface3d(first);
            var b = new BrepFaceSurface3d(second);
            if (!a.TryGetCertifiedPieceBounds(a.Domain, out var left) || !b.TryGetCertifiedPieceBounds(b.Domain, out var right))
                return null;
            bound += wall.Slope * left.Union(right).Size.Length;
        }
        return bound <= budget ? (wall.Thickness, bound) : null;
    }

    /// <summary>Constructs the complete sheet halfway through an analytic wall, starting from one outward face.</summary>
    /// <param name="face">The supporting cylinder, cone, sphere or ring torus.</param>
    /// <param name="span">Additional faces whose bounds determine the axial extent of a cone or cylinder.</param>
    /// <param name="inside">A finite point in the wall near the selected support.</param>
    /// <param name="thickness">The finite positive wall thickness in model units.</param>
    /// <returns>The untrimmed sheet of revolution and the midpoint across the wall, or null if the support,
    /// oriented normal or regular profile cannot be read.</returns>
    /// <remarks>Projects the interior hint onto the analytic surface, then moves half the thickness opposite
    /// the outward normal. The generator of a cone or cylinder spans the faces with an extra thickness at
    /// either end. A cone ends at its apex if the span would continue onto its other nappe.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A face ID, point coordinate or thickness is invalid.</exception>
    /// <exception cref="ArithmeticException">The projection or swept geometry exceeds double precision.</exception>
    public (Brep Sheet, Point3d Midpoint)? CreateAnalyticWallMidSurface(BrepFaceId face, ReadOnlySpan<BrepFaceId> span,
        Point3d inside, double thickness)
    {
        if (!inside.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(inside));
        if (!(thickness > 0 && double.IsFinite(thickness)))
            throw new ArgumentOutOfRangeException(nameof(thickness));
        var entity = RequireFaceForQuery(face);
        foreach (var rim in span)
            RequireFaceForQuery(rim);
        if (ReadAnalyticFootSupport(entity) is not { } support)
            return null;
        // Chart sense depends on the tube's radial normal, independent of its angular origin.
        // Preserve the authored phase when evaluating the foot and its derivatives.
        var chartSupport = support.Surface is TorusSurface3d tube
            ? new ToroidalSurface3d(tube.Frame, tube.MajorRadius, tube.MinorRadius)
            : support.Surface;
        if (ReadAnalyticChart(entity.Surface, chartSupport) is not { } sense ||
            LazyInitializer.EnsureInitialized(ref _outwardFaceSides, ReadOutwardSides)[face.Index] is not { } reversed ||
            !TryGetFaceNormalAtUv(new(face, reversed), new BrepFaceSurface3d(entity).Domain.Midpoint, out _) ||
            ReadAnalyticFoot(support.Surface, support.Frame, inside, Tolerance) is not { } foot)
            return null;

        // The analytic chart and the stored rational chart can have opposite senses.
        var (_, du, dv) = support.Surface.EvaluateWithDerivatives(foot.Parameters.X, foot.Parameters.Y);
        if (!du.Cross(dv).TryNormalizeDirection(out var normal))
            return null;
        var mid = foot.Position.Along(normal, (reversed == sense.ReverseNormal ? -.5 : .5) * thickness);
        if (!mid.IsFinite)
            return null;

        var frame = support.Frame;
        var origin = frame.Origin;
        var axis = frame.ZAxis;
        var delta = mid.OffsetFrom(origin);
        if (support.Surface is SphereSurface3d)
        {
            var radius = delta.Length;
            if (!(radius > 0 && double.IsFinite(radius)))
                return null;
            var polar = Frame3d.Identity.Translate(origin.OffsetFrom(default));
            return Sheet(SurfaceOfRevolution3d.CreateSphere(polar, radius), new SphereFaceLabel(polar, radius));
        }

        var axial = delta.Dot(axis);
        if (!delta.Subtract(axis.Scale(axial)).TryGetLengthAndDirection(out var rho, out var radial))
            return null;
        if (support.Surface is TorusSurface3d torus)
        {
            var minor = double.Hypot(rho - torus.MajorRadius, axial);
            if (!(minor > 0 && minor < torus.MajorRadius) ||
                !Frame3d.TryCreate(origin, radial, axis.Cross(radial), out var ring))
                return null;
            return Sheet(SurfaceOfRevolution3d.CreateTorus(ring, torus.MajorRadius, minor),
                new TorusFaceLabel(ring, torus.MajorRadius, minor, 0));
        }

        // Project each face separately. Combining their boxes first would invent corners
        // spanning disjoint rims when the axis is oblique.
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        IncludeStations(GetFaceBounds(face));
        foreach (var rim in span)
            IncludeStations(GetFaceBounds(rim));
        low -= thickness;
        high += thickness;
        var slope = support.Surface is ConeSurface3d cone ? cone.Slope : 0;
        var radiusAtOrigin = rho - slope * axial;
        if (slope > 0)
            low = Math.Max(low, -radiusAtOrigin / slope);
        else if (slope < 0)
            high = Math.Min(high, -radiusAtOrigin / slope);
        if (!(high > low && double.IsFinite(high - low)) ||
            !Frame3d.TryCreate(origin.Along(axis, low), radial, axis.Cross(radial), out var placement))
            return null;
        var start = Math.Max(0, radiusAtOrigin + slope * low);
        var end = Math.Max(0, radiusAtOrigin + slope * high);
        if (!(Math.Max(start, end) > 0 && double.IsFinite(start) && double.IsFinite(end)))
            return null;
        var chart = SurfaceOfRevolution3d.CreateCone(placement, start, end, high - low);
        IBrepFaceLabel label = slope == 0
            ? new CylinderFaceLabel(placement, start)
            : new ConeFaceLabel(placement, start, Math.Atan(slope));
        return Sheet(chart, label);

        void IncludeStations(Bounds3d box)
        {
            var near = new Point3d(axis.X < 0 ? box.Max.X : box.Min.X, axis.Y < 0 ? box.Max.Y : box.Min.Y,
                axis.Z < 0 ? box.Max.Z : box.Min.Z);
            var far = new Point3d(axis.X < 0 ? box.Min.X : box.Max.X, axis.Y < 0 ? box.Min.Y : box.Max.Y,
                axis.Z < 0 ? box.Min.Z : box.Max.Z);
            low = Math.Min(low, near.GetSignedProjection(origin, axis));
            high = Math.Max(high, far.GetSignedProjection(origin, axis));
        }

        (Brep, Point3d) Sheet(SurfaceOfRevolution3d surface, IBrepFaceLabel supportLabel)
        {
            var sheet = BrepPrimitives.CreateSurfaceSheetCore(surface.ToBSplineSurface(), null, supportLabel,
                DefaultTolerance, false, null, out _);
            if (sheet.IsClosedManifold)
            {
                // A full sphere or torus has two sides and no material. The closed
                // boundary separates the exterior from a bounded void in the record.
                sheet = new Brep(sheet.Vertices.ToArray(), sheet.Edges.ToArray(), sheet.Loops.ToArray(), sheet.Faces.ToArray(),
                    [new(new(0), [new(new(0), false)]), new(new(1), [new(new(0), true)])],
                    [new(true, [new(0)]), new(false, [new(1)], isVoid: true)], sheet.Tolerance);
            }
            return (sheet, mid);
        }
    }

    private (double Thickness, double Offset, double Slope)? MeasureAnalyticWall(BrepFace first, BrepFace second)
    {
        var sine = Math.Sin(Math.PI / 360);
        double thickness;
        double offset;
        double slope;
        if (first.Plane is { } a && second.Plane is { } b)
        {
            if (!a.AxisU.Cross(a.AxisV).TryNormalizeDirection(out var normal) ||
                !b.AxisU.Cross(b.AxisV).TryNormalizeDirection(out var otherNormal))
                return null;
            thickness = Math.Abs(b.Origin.OffsetFrom(a.Origin).Dot(normal));
            offset = 0;
            slope = normal.Cross(otherNormal).Length;
            if (slope > sine)
                return null;
        }
        else
        {
            // Verify that the face's actual spline form lies on its labelled analytic support.
            if (ReadAnalyticFootSupport(first) is not { } left || ReadAnalyticFootSupport(second) is not { } right)
                return null;
            var delta = right.Frame.Origin.OffsetFrom(left.Frame.Origin);
            var axis = left.Frame.ZAxis;
            var otherAxis = right.Frame.ZAxis;
            var tilt = axis.Cross(otherAxis).Length;
            switch (left.Surface, right.Surface)
            {
                case (SphereSurface3d outer, SphereSurface3d inner):
                    thickness = Math.Abs(outer.Radius - inner.Radius);
                    offset = delta.Length;
                    slope = 0;
                    if (offset > Tolerance)
                        return null;
                    break;
                case (TorusSurface3d x, TorusSurface3d y):
                    var ringGap = Math.Abs(x.MajorRadius - y.MajorRadius);
                    if (delta.Length > Tolerance || tilt > sine || ringGap > Tolerance)
                        return null;
                    thickness = Math.Abs(x.MinorRadius - y.MinorRadius);
                    offset = delta.Length + ringGap;
                    slope = tilt;
                    break;
                case (ConeSurface3d or CylinderSurface3d, ConeSurface3d or CylinderSurface3d):
                    var (radius, tangent) = ConeData(left.Surface);
                    var (otherRadius, otherTangent) = ConeData(right.Surface);
                    var sign = axis.Dot(otherAxis) < 0 ? -1 : 1;
                    var difference = Math.Abs(sign * otherTangent - tangent);
                    offset = delta.Cross(axis).Length;
                    if (offset > Tolerance || tilt > sine || difference > sine)
                        return null;
                    // Express both radii at the same station before measuring normal separation.
                    var atOrigin = otherRadius + otherTangent * left.Frame.Origin.OffsetFrom(right.Frame.Origin).Dot(otherAxis);
                    thickness = Math.Abs(atOrigin - radius) / Math.Sqrt(1 + tangent * tangent);
                    slope = tilt + difference;
                    break;
                default:
                    return null;
            }
        }
        return double.IsFinite(thickness) && thickness > Tolerance ? (thickness, offset, slope) : null;

        static (double Radius, double Slope) ConeData(ISurface3d support) => support is ConeSurface3d cone
            ? (cone.RadiusAtOrigin, cone.Slope)
            : (((CylinderSurface3d)support).Radius, 0);
    }
}
