// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the affine maps, regularity proof and moved-box bound in SolidCore's math.rs.

namespace TedToolkit.Geometry;

public readonly partial record struct Transform3d
{
    /// <summary>Creates a translation by a finite displacement.</summary>
    /// <param name="offset">The displacement in world coordinates.</param>
    /// <returns>The translation map.</returns>
    /// <exception cref="ArgumentException">The displacement is nonfinite.</exception>
    public static Transform3d CreateTranslation(Vector3d offset) => offset.IsFinite
        ? Identity.Translate(offset) : throw new ArgumentException("The translation must be finite.", nameof(offset));

    /// <summary>Creates a right-handed rotation around a line.</summary>
    /// <param name="pivot">A point on the rotation axis.</param>
    /// <param name="axis">A direction with a representable squared length of at least 1e-24.</param>
    /// <param name="radians">The signed rotation angle in radians.</param>
    /// <returns>The rotation map about the supplied pivot.</returns>
    /// <exception cref="ArgumentException">The axis, pivot, or angle cannot define a finite rotation.</exception>
    public static Transform3d CreateAxisRotation(Point3d pivot, Vector3d axis, double radians)
    {
        if (!pivot.IsFinite || !double.IsFinite(radians) || !axis.TryUnitize(out var unit))
            throw new ArgumentException("A rotation requires a finite pivot, angle and usable axis.");
        return RequireFinite(CreateRotationFromUnit(pivot, unit, radians));
    }

    /// <summary>Creates a uniform dilation about a fixed point.</summary>
    /// <param name="center">The fixed point.</param>
    /// <param name="factor">The finite nonzero scale. A negative scale also reverses directions through the center.</param>
    /// <returns>The uniform scale map.</returns>
    /// <exception cref="ArgumentException">The center, factor, or resulting map is invalid.</exception>
    public static Transform3d CreateUniformScale(Point3d center, double factor)
    {
        if (!(center.IsFinite && double.IsFinite(factor) && factor != 0))
            throw new ArgumentException("A uniform scale requires a finite center and nonzero finite factor.");
        var linear = new Transform3d(default, UnitXRow.Vector.Scale(factor), UnitYRow.Vector.Scale(factor), UnitZRow.Vector.Scale(factor));
        return RequireFinite(linear.WithOrigin(linear.GetPivotDisplacement(center).AsPoint()));
    }

    /// <summary>Creates a reflection in the plane through the supplied point.</summary>
    /// <param name="point">A finite point on the reflection plane.</param>
    /// <param name="normal">The plane's normal with a representable squared length of at least 1e-24.</param>
    /// <returns>The reflection map.</returns>
    /// <exception cref="ArgumentException">The data does not define a finite reflection.</exception>
    public static Transform3d CreatePlaneReflection(Point3d point, Vector3d normal)
    {
        if (!point.IsFinite || !Identity.TryReflect(point, normal, out var result))
            throw new ArgumentException("A reflection requires a finite plane point and usable normal.");
        return RequireFinite(result);
    }

    /// <summary>Composes this map and then the supplied map, checking all input and output coefficients.</summary>
    /// <param name="next">The map to apply after this one.</param>
    /// <returns>The composed homogeneous map.</returns>
    /// <exception cref="ArgumentException">An input or output coefficient is nonfinite.</exception>
    public Transform3d ThenChecked(Transform3d next)
    {
        RequireFinite(this);
        RequireFinite(next);
        return RequireFinite(Then(next));
    }

    /// <summary>Maps points in place in their existing order.</summary>
    /// <param name="points">The points to replace with their affine images.</param>
    public void TransformPoints(Span<Point3d> points)
    {
        for (var i = 0; i < points.Length; i++)
            points[i] = Transform(points[i]);
    }

    /// <summary>Returns the translation that makes the linear part fix a pivot.</summary>
    /// <param name="pivot">The point that the map should leave fixed.</param>
    /// <returns>The pivot minus its linear image.</returns>
    /// <exception cref="ArgumentException">A coefficient, pivot coordinate, or displacement is nonfinite.</exception>
    public Vector3d GetPivotDisplacement(Point3d pivot)
    {
        RequireFinite(this);
        var displacement = Vector(pivot).Subtract(Transform(Vector(pivot)));
        if (!displacement.IsFinite)
            throw new ArgumentException("The pivot displacement must be finite.", nameof(pivot));
        return displacement;
    }

    /// <summary>Bounds the exact affine image of a finite axis-aligned box.</summary>
    /// <param name="box">The finite source corners. A reversed box is returned untouched.</param>
    /// <returns>The coordinate bounds rounded outward, including arithmetic underflow and rounding.</returns>
    /// <exception cref="ArgumentException">The map, nonempty box, or computed enclosure exceeds the finite range, or a bound is NaN.</exception>
    public Bounds3d TransformBounds(Bounds3d box)
    {
        RequireFinite(this);
        var lo = box.Min;
        var hi = box.Max;
        if (double.IsNaN(lo.X) || double.IsNaN(lo.Y) || double.IsNaN(lo.Z) ||
            double.IsNaN(hi.X) || double.IsNaN(hi.Y) || double.IsNaN(hi.Z))
            throw new ArgumentException("Box corners cannot contain NaN.", nameof(box));
        if (lo.X > hi.X || lo.Y > hi.Y || lo.Z > hi.Z)
            return box;
        if (!lo.IsFinite || !hi.IsFinite)
            throw new ArgumentException("A nonempty box requires finite corners.", nameof(box));

        Span<double> minimum = stackalloc double[3];
        Span<double> maximum = stackalloc double[3];
        ReadOnlySpan<Vector3d> columns = [new(XAxis.X, YAxis.X, ZAxis.X), new(XAxis.Y, YAxis.Y, ZAxis.Y), new(XAxis.Z, YAxis.Z, ZAxis.Z)];
        ReadOnlySpan<double> offset = [Origin.X, Origin.Y, Origin.Z];
        var gamma = CertifiedGeometry.Gamma(5);
        for (var i = 0; i < 3; i++)
        {
            minimum[i] = double.PositiveInfinity;
            maximum[i] = double.NegativeInfinity;
            for (var k = 0; k < 8; k++)
            {
                var column = columns[i];
                var a = column.X * ((k & 1) == 0 ? lo.X : hi.X);
                var b = column.Y * ((k & 2) == 0 ? lo.Y : hi.Y);
                var c = column.Z * ((k & 4) == 0 ? lo.Z : hi.Z);
                var value = offset[i] + a + b + c;
                const double minimumNormal = 2.2250738585072014e-308;
                var error = gamma * (Math.Abs(offset[i]) + Math.Abs(a) + Math.Abs(b) + Math.Abs(c)) + minimumNormal;
                minimum[i] = Math.Min(minimum[i], Math.BitDecrement(value - error));
                maximum[i] = Math.Max(maximum[i], Math.BitIncrement(value + error));
            }
            if (!double.IsFinite(minimum[i]) || !double.IsFinite(maximum[i]))
                throw new ArgumentException("The mapped box cannot be enclosed with finite coordinates.", nameof(box));
        }
        return new Bounds3d(minimum[0], minimum[1], minimum[2], maximum[0], maximum[1], maximum[2]);
    }

    /// <summary>Maps the axes of a plane by a rigid motion, preserving their parameter scales.</summary>
    /// <param name="axisU">The source U axis.</param>
    /// <param name="axisV">The source V axis.</param>
    /// <param name="mappedU">The resulting U axis on success.</param>
    /// <param name="mappedV">The resulting V axis on success.</param>
    /// <returns>True when the mapped axes can be evaluated.</returns>
    /// <remarks>The caller supplies a rigid map. Square axes are re-orthogonalized to prevent accumulated
    /// skew. Genuinely skew axes use their direct linear images.</remarks>
    public bool TryTransformRigidPlaneAxes(Vector3d axisU, Vector3d axisV, out Vector3d mappedU, out Vector3d mappedV)
    {
        mappedU = mappedV = default;
        var uLength = Math.Sqrt(axisU.LengthSquared);
        var vLength = Math.Sqrt(axisV.LengthSquared);
        if (!(uLength > 0 && vLength > 0 && double.IsFinite(uLength * vLength) && HasFiniteCoefficients))
            return false;
        var u = Transform(axisU);
        var v = Transform(axisV);
        if (!u.IsFinite || !v.IsFinite)
            return false;
        if (Math.Abs(axisU.Dot(axisV)) <= CertifiedGeometry.Gamma(3) * uLength * vLength)
        {
            if (!v.TryUnitize(out var unitV) || !Frame3d.TryCreateAxes(u, unitV, out var unitU, out unitV, out _))
                return false;
            u = unitU.Scale(uLength);
            v = unitV.Scale(vLength);
        }
        mappedU = u;
        mappedV = v;
        return true;
    }

    private bool HasFiniteCoefficients => Origin.IsFinite && XAxis.IsFinite && YAxis.IsFinite && ZAxis.IsFinite &&
        double.IsFinite(XRow.W) && double.IsFinite(YRow.W) && double.IsFinite(ZRow.W) && double.IsFinite(WRow.W);

    private static Transform3d RequireFinite(Transform3d transform) => transform.HasFiniteCoefficients
        ? transform : throw new ArgumentException("The transform contains a nonfinite coefficient.");
}
