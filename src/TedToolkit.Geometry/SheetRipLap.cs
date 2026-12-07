// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Lap::cuts in solidcore/src/develop/sheet.rs.

namespace TedToolkit.Geometry;

/// <summary>Determines how far each panel is cut back from a shared edge.</summary>
public abstract record SheetRipLap
{
    private SheetRipLap() { }

    /// <summary>Gets the distance to cut into each panel, square to the edge on its surface.</summary>
    /// <param name="turnRadians">The signed turn from the first panel to the second, positive toward the material.</param>
    /// <param name="thickness">The sheet material thickness.</param>
    /// <returns>The first and second panel cutbacks.</returns>
    public abstract (double First, double Second) GetCutbacks(double turnRadians, double thickness);

    /// <summary>Keeps each panel's full thickness half the gap away from the plane that bisects the turn.</summary>
    /// <param name="Gap">The total gap between the panels.</param>
    public sealed record Miter(double Gap) : SheetRipLap
    {
        private const double AlongTolerance = 1e-9;

        /// <inheritdoc/>
        public override (double First, double Second) GetCutbacks(double turnRadians, double thickness)
        {
            var (sine, cosine) = Math.SinCos(turnRadians);
            var intoFirst = new Vector3d(0, 0, -1);
            var intoSecond = new Vector3d(0, sine, cosine);
            var upSecond = new Vector3d(0, cosine, -sine);
            var bisector = new Vector3d(0, 1 - cosine, sine);
            var length = bisector.Length;
            var normal = length > AlongTolerance && double.IsFinite(length) ? bisector.Divide(length) : intoFirst;
            if (normal.Dot(intoFirst) < 0)
                normal = normal.Scale(-1);
            return (Cut(intoFirst, new(0, 1, 0), normal), Cut(intoSecond, upSecond, normal.Scale(-1)));

            double Cut(Vector3d into, Vector3d up, Vector3d fromPlane)
            {
                var along = into.Dot(fromPlane);
                return along > AlongTolerance
                    ? double.MaxNumber(0, (Gap / 2 - double.MinNumber(0, thickness * up.Dot(fromPlane))) / along)
                    : 0;
            }
        }
    }

    /// <summary>Cuts each panel back a fixed distance independent of the turn.</summary>
    /// <param name="FirstDistance">The setback on the first panel.</param>
    /// <param name="SecondDistance">The setback on the second panel.</param>
    public sealed record Fixed(double FirstDistance, double SecondDistance) : SheetRipLap
    {
        /// <inheritdoc/>
        public override (double First, double Second) GetCutbacks(double turnRadians, double thickness) =>
            (double.MaxNumber(0, FirstDistance), double.MaxNumber(0, SecondDistance));
    }
}
