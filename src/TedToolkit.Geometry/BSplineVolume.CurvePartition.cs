// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the aligned lattice case of SolidCore's intersect/curve_class/p8.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineVolume
{
    /// <summary>Partitions a UVW spline at contacts with the volume's bounded knot planes.</summary>
    /// <param name="curve">The spline whose XYZ coordinates are volume U, V, and W.</param>
    /// <param name="interval">The closed source interval to partition, or null for the spline domain.</param>
    /// <param name="parameterSpaceTolerance">The nonnegative tolerance for the edges of the knot plane rectangles.</param>
    /// <returns>The consecutive closed intervals in source order, including portions outside the volume.</returns>
    /// <remarks>If every interior knot guarantees first-order continuity, the input interval is returned unchanged.
    /// Otherwise all distinct knot planes participate. A coplanar span contributes its endpoints.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">Spline intersection exceeds the available precision.</exception>
    public ParameterInterval[] PartitionParameterCurve(BSplineCurve curve, ParameterInterval? interval = null,
        double parameterSpaceTolerance = 1e-7)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(parameterSpaceTolerance >= 0 && double.IsFinite(parameterSpaceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(parameterSpaceTolerance));
        var domain = interval ?? new(curve.DomainStart, curve.DomainEnd);
        if (domain.Min < curve.DomainStart || domain.Max > curve.DomainEnd || !(domain.Length >= 0 && double.IsFinite(domain.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (domain.Length == 0)
            return [domain];

        var u = GetKnotContinuities(VolumeParameterAxis.U);
        var v = GetKnotContinuities(VolumeParameterAxis.V);
        var w = GetKnotContinuities(VolumeParameterAxis.W);
        if (u.MinimumInteriorOrder is not < 1 && v.MinimumInteriorOrder is not < 1 && w.MinimumInteriorOrder is not < 1)
            return [domain];

        var cuts = new List<double>();
        AddContacts(u.Knots, new(1, 0, 0));
        AddContacts(v.Knots, new(0, 1, 0));
        AddContacts(w.Knots, new(0, 0, 1));
        cuts.Sort();

        var result = new List<ParameterInterval>(cuts.Count + 1);
        var start = domain.Min;
        foreach (var cut in cuts)
        {
            if (cut <= start)
                continue;
            result.Add(new(start, cut));
            start = cut;
        }
        result.Add(new(start, domain.Max));
        return result.ToArray();

        void AddContacts(VolumeKnotContinuity[] knots, Vector3d normal)
        {
            foreach (var knot in knots)
            {
                var plane = new Plane3d(default(Point3d).Along(normal, knot.Parameter), normal);
                foreach (var hit in curve.IntersectPlane(plane, domain))
                {
                    AddCut(hit.Parameters.Min, hit.Point, normal);
                    if (hit.IsRange && hit.Parameters.Max < domain.Max)
                        AddCut(hit.Parameters.Max, curve.Evaluate(hit.Parameters.Max, SplineKnotSide.Left), normal);
                }
            }
        }

        void AddCut(double parameter, Point3d point, Vector3d normal)
        {
            if (parameter <= domain.Min || parameter >= domain.Max)
                return;
            // The intersection already constrains the normal coordinate. Test the two
            // tangent coordinates against the rectangle, even at a grazing contact.
            var min = ParameterDomain.Min;
            var max = ParameterDomain.Max;
            if ((normal.X != 0 || WithinPlaneBounds(point.X, min.X, max.X)) &&
                (normal.Y != 0 || WithinPlaneBounds(point.Y, min.Y, max.Y)) &&
                (normal.Z != 0 || WithinPlaneBounds(point.Z, min.Z, max.Z)))
                cuts.Add(parameter);
        }

        bool WithinPlaneBounds(double value, double min, double max) =>
            value >= min - parameterSpaceTolerance && value <= max + parameterSpaceTolerance;
    }
}
