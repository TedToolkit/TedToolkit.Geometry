// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/affine_fit.rs.

namespace TedToolkit.Geometry;

/// <summary>The classification and transformation fitted to a set of point correspondences.</summary>
/// <param name="Transform">The map from the source points to the corresponding target points.</param>
/// <param name="IsRigid">Whether the map is a proper rotation, a translation, or their composition.</param>
public readonly record struct PointSetTransformFit(Transform3d Transform, bool IsRigid);

public readonly partial record struct Transform3d
{
    private const double FitDirectionTolerance = 1e-9;
    private const double PointFitTolerance = 1e-8;
    private const double FitDeterminantFloor = 1e-12;

    /// <summary>Fits a proper rigid transform or a positive-determinant affine transform to ordered point pairs.</summary>
    /// <param name="source">The finite source points in correspondence order.</param>
    /// <param name="target">The finite target points in the same order.</param>
    /// <param name="fit">The verified transform and its classification, or default on failure.</param>
    /// <returns>True when a verified map fits every pair.</returns>
    /// <remarks>Translations are preferred within 1e-9 model units. Other fits require a residual below 1e-8
    /// for every pair. Coplanar data extends along the mapped normal by the geometric mean of the in-plane scales.</remarks>
    public static bool TryFitPointSets(ReadOnlySpan<Point3d> source, ReadOnlySpan<Point3d> target, out PointSetTransformFit fit)
    {
        fit = default;
        if (source.IsEmpty || source.Length != target.Length)
            return false;
        for (var i = 0; i < source.Length; i++)
            if (!source[i].IsFinite || !target[i].IsFinite)
                return false;

        var a = source[0];
        var b = target[0];
        var shift = b.OffsetFrom(a);
        if (!shift.IsFinite)
            return false;
        var translation = true;
        for (var i = 1; i < source.Length; i++)
            if (!(target[i].OffsetFrom(source[i]).Subtract(shift).Length < FitDirectionTolerance))
            {
                translation = false;
                break;
            }
        if (translation)
        {
            fit = new(CreateTranslation(shift), true);
            return true;
        }

        var second = FarthestFitIndex(source, point => point.OffsetFrom(a).Length);
        var e1 = source[second].OffsetFrom(a);
        var d1 = target[second].OffsetFrom(b);
        if (TryFitRigid(source, target, a, b, e1, d1, out var rigid))
        {
            fit = new(rigid, true);
            return true;
        }
        var third = FarthestFitIndex(source, point => point.OffsetFrom(a).Cross(e1).LengthSquared);
        var e2 = source[third].OffsetFrom(a);
        var d2 = target[third].OffsetFrom(b);
        var sourceCross = e1.Cross(e2);
        if (!TryGetFitDirection(sourceCross, out var normal))
            return false;
        var fourth = FarthestFitIndex(source, point => Math.Abs(point.OffsetFrom(a).Dot(normal)));
        var e3 = source[fourth].OffsetFrom(a);
        var d3 = target[fourth].OffsetFrom(b);
        if (Math.Abs(e3.Dot(normal)) <= PointFitTolerance)
        {
            var targetCross = d1.Cross(d2);
            if (!TryGetFitDirection(targetCross, out var mappedNormal))
                return false;
            e3 = normal;
            d3 = mappedNormal.Scale(Math.Sqrt(targetCross.Length / sourceCross.Length));
        }
        var determinant = e1.Dot(e2.Cross(e3));
        if (!double.IsFinite(determinant) || Math.Abs(determinant) < FitDeterminantFloor * e1.Length * e2.Length * e3.Length)
            return false;
        var g1 = e2.Cross(e3).Divide(determinant);
        var g2 = e3.Cross(e1).Divide(determinant);
        var g3 = e1.Cross(e2).Divide(determinant);
        var x = Map(UnitXRow.Vector);
        var y = Map(UnitYRow.Vector);
        var z = Map(UnitZRow.Vector);
        if (!FloatingPointExpansion.TryDeterminant(x, y, z, out var exact))
            return false;
        var difference = FloatingPointExpansion.Subtract(exact, [FitDeterminantFloor]);
        if (!Array.TrueForAll(difference, double.IsFinite) || FloatingPointExpansion.Sign(difference) <= 0)
            return false;
        var affine = new Transform3d(b.Along(Map(a.OffsetFrom(default)), -1), x, y, z);
        if (affine.CheckAffineRegularity(FitDeterminantFloor) != ToleranceVerdict.Yes || !FitsEveryPoint(source, target, affine))
            return false;
        fit = new(affine, false);
        return true;

        Vector3d Map(Vector3d v) => d1.Scale(v.Dot(g1)).Add(d2.Scale(v.Dot(g2))).Add(d3.Scale(v.Dot(g3)));
    }

    /// <summary>Creates a rotation around the supplied line followed by a translation.</summary>
    /// <param name="translation">The finite displacement after rotation.</param>
    /// <param name="pivot">A finite point on the rotation line.</param>
    /// <param name="axis">The direction of the rotation line.</param>
    /// <param name="angleRadians">The finite signed rotation angle.</param>
    /// <param name="transform">The calculated map on success.</param>
    /// <param name="angleTolerance">At or below this angular magnitude, use the world Z direction.</param>
    /// <returns>True when the inputs define a finite map. An active direction must have length greater than 1e-9.</returns>
    public static bool TryCreateRigidMotion(Vector3d translation, Point3d pivot, Vector3d axis, double angleRadians,
        out Transform3d transform, double angleTolerance = 1e-12)
    {
        transform = default;
        if (!translation.IsFinite || !pivot.IsFinite || !double.IsFinite(angleRadians) ||
            !(angleTolerance >= 0 && double.IsFinite(angleTolerance)))
            return false;
        var unit = UnitZRow.Vector;
        if (Math.Abs(angleRadians) > angleTolerance && !TryGetFitDirection(axis, out unit))
            return false;
        var candidate = CreateRotationFromUnit(pivot, unit, angleRadians).Then(CreateTranslation(translation));
        if (!candidate.HasFiniteCoefficients)
            return false;
        transform = candidate;
        return true;
    }

    /// <summary>Checks whether three directions form a right-handed orthonormal basis at the given tolerance.</summary>
    /// <param name="x">The first axis.</param>
    /// <param name="y">The second axis.</param>
    /// <param name="z">The third axis.</param>
    /// <param name="tolerance">The permitted error in squared length, dot product and handedness, in [0, 1).</param>
    /// <returns>True when the three axes form a proper basis.</returns>
    public static bool AreProperFrameAxes(Vector3d x, Vector3d y, Vector3d z, double tolerance) =>
        tolerance is >= 0 and < 1 && IsUnit(x, tolerance) && IsUnit(y, tolerance) && IsUnit(z, tolerance) &&
        Math.Abs(x.Dot(y)) <= tolerance && Math.Abs(y.Dot(z)) <= tolerance && Math.Abs(z.Dot(x)) <= tolerance &&
        x.Cross(y).Dot(z) >= 1 - tolerance;

    /// <summary>Maps the first two frame directions and constructs a right-handed orthonormal basis from them.</summary>
    /// <param name="xAxis">The source first direction.</param>
    /// <param name="xyDirection">A second source direction in the frame plane.</param>
    /// <param name="axes">The mapped axes on success.</param>
    /// <returns>True when the transformed directions can define a frame independently.</returns>
    public bool TryMapFrameAxes(Vector3d xAxis, Vector3d xyDirection, out (Vector3d X, Vector3d Y, Vector3d Z) axes)
    {
        axes = default;
        if (!TryGetFitDirection(Transform(xAxis), out var x) || !TryGetFitDirection(x.Cross(Transform(xyDirection)), out var z))
            return false;
        axes = (x, z.Cross(x), z);
        return true;
    }

    private static bool TryFitRigid(ReadOnlySpan<Point3d> source, ReadOnlySpan<Point3d> target, Point3d a, Point3d b,
        Vector3d fromDirection, Vector3d toDirection, out Transform3d rigid)
    {
        rigid = default;
        if (!TryGetFitDirection(fromDirection, out var x) || !TryGetFitDirection(toDirection, out var u))
            return false;
        var third = FarthestFitIndex(source, point => point.OffsetFrom(a).Cross(x).LengthSquared);
        if (!TryGetFitDirection(x.Cross(source[third].OffsetFrom(a)), out var z) ||
            !TryGetFitDirection(u.Cross(target[third].OffsetFrom(b)), out var w))
            return false;
        var y = z.Cross(x);
        var v = w.Cross(u);
        var candidate = new Transform3d(b.Along(Rotate(a.OffsetFrom(default)), -1),
            Rotate(UnitXRow.Vector), Rotate(UnitYRow.Vector), Rotate(UnitZRow.Vector));
        if (!candidate.HasFiniteCoefficients || !FitsEveryPoint(source, target, candidate))
            return false;
        rigid = candidate;
        return true;

        Vector3d Rotate(Vector3d p) => u.Scale(p.Dot(x)).Add(v.Scale(p.Dot(y))).Add(w.Scale(p.Dot(z)));
    }

    private static int FarthestFitIndex(ReadOnlySpan<Point3d> source, Func<Point3d, double> distance)
    {
        var index = 0;
        var best = double.NegativeInfinity;
        for (var i = 0; i < source.Length; i++)
        {
            var value = distance(source[i]);
            if (value >= best)
            {
                index = i;
                best = value;
            }
        }
        return index;
    }

    private static bool FitsEveryPoint(ReadOnlySpan<Point3d> source, ReadOnlySpan<Point3d> target, Transform3d transform)
    {
        for (var i = 0; i < source.Length; i++)
            if (!(target[i].OffsetFrom(transform.Transform(source[i])).Length < PointFitTolerance))
                return false;
        return true;
    }

    private static bool TryGetFitDirection(Vector3d direction, out Vector3d unit) =>
        direction.TryGetLengthAndDirection(out var length, out unit) && double.IsFinite(length) && length > FitDirectionTolerance;

    private static bool IsUnit(Vector3d axis, double tolerance) => Math.Abs(axis.LengthSquared - 1) <= tolerance;
}
