// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar tab and slot outlines in SolidCore's tab_slot.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class TabSlotPlanner
{
    /// <summary>Creates the counterclockwise profile of a tab in its plate's longitudinal-depth coordinates.</summary>
    /// <param name="tab">The placed tab's longitudinal start and positive width.</param>
    /// <param name="length">The slot plate's thickness plus the signed protrusion. The free tip lies at minus this value.</param>
    /// <param name="rootLevel">The level at which the tab joins the plate, in the same depth coordinates.</param>
    /// <param name="profile">The closed planar profile on success.</param>
    /// <param name="tipChamfer">A finite, nonnegative setback along both edges at each free tip corner.</param>
    /// <returns>True for a positive tab length. A nonpositive length leaves no tab.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A dimension is invalid or the chamfer reaches the tab center or root.</exception>
    /// <exception cref="ArithmeticException">The profile cannot be represented without a collapsed edge.</exception>
    public static bool TryCreateTabOutline(TabPlacement tab, double length, double rootLevel,
        [NotNullWhen(true)] out PlanarProfileRegion? profile, double tipChamfer = 0)
    {
        ValidateTab(tab);
        if (!double.IsFinite(length))
            throw new ArgumentOutOfRangeException(nameof(length));
        if (!double.IsFinite(rootLevel))
            throw new ArgumentOutOfRangeException(nameof(rootLevel));
        CheckNonnegative(tipChamfer, nameof(tipChamfer));
        profile = null;
        if (length <= 0)
            return false;
        var tip = -length;
        if (!(rootLevel > tip))
            throw new ArgumentOutOfRangeException(nameof(rootLevel), "The root must lie beyond the tab's free tip.");
        if (tipChamfer > 0 && (tipChamfer >= tab.Width / 2 || tipChamfer >= length || !(tip + tipChamfer < rootLevel)))
            throw new ArgumentOutOfRangeException(nameof(tipChamfer));
        var x0 = tab.Start;
        var x1 = tab.End;
        profile = tipChamfer == 0
            ? MakeOutline([new(x0, tip), new(x1, tip), new(x1, rootLevel), new(x0, rootLevel)])
            : MakeOutline([new(x0 + tipChamfer, tip), new(x1 - tipChamfer, tip), new(x1, tip + tipChamfer),
                new(x1, rootLevel), new(x0, rootLevel), new(x0, tip + tipChamfer)]);
        return true;
    }

    /// <summary>Creates a counterclockwise rectangular slot profile in the receiving plane's coordinates.</summary>
    /// <param name="tab">The placed tab's longitudinal start and positive width.</param>
    /// <param name="plateFaces">The distinct transverse levels of the tab plate's two faces.</param>
    /// <param name="longitudinalClearance">The finite, nonnegative clearance at each end of the tab.</param>
    /// <param name="thicknessClearance">The clearance outside each plate face. Defaults to the longitudinal clearance.</param>
    /// <param name="direction">The unit direction of the stretch in the receiving plane. Defaults to positive X.</param>
    /// <returns>The four-segment slot profile.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A dimension or direction is invalid.</exception>
    /// <exception cref="ArithmeticException">The profile cannot be represented without a collapsed edge.</exception>
    public static PlanarProfileRegion CreateSlotOutline(TabPlacement tab, ParameterInterval plateFaces,
        double longitudinalClearance, double? thicknessClearance = null, Vector2d? direction = null)
    {
        ValidateTab(tab);
        CheckNonnegative(longitudinalClearance, nameof(longitudinalClearance));
        var transverse = thicknessClearance ?? longitudinalClearance;
        CheckNonnegative(transverse, nameof(thicknessClearance));
        if (!(double.IsFinite(plateFaces.Min) && double.IsFinite(plateFaces.Max) && plateFaces.Min < plateFaces.Max))
            throw new ArgumentOutOfRangeException(nameof(plateFaces));
        var axis = direction ?? new Vector2d(1, 0);
        if (!(Math.Abs(double.Hypot(axis.X, axis.Y) - 1) <= 1e-9))
            throw new ArgumentOutOfRangeException(nameof(direction), "The receiving plane direction must be a unit vector.");

        var u0 = tab.Start - longitudinalClearance;
        var u1 = tab.End + longitudinalClearance;
        var v0 = plateFaces.Min - transverse;
        var v1 = plateFaces.Max + transverse;
        return MakeOutline([Turn(u0, v0), Turn(u1, v0), Turn(u1, v1), Turn(u0, v1)]);

        Point2d Turn(double u, double v) => new(u * axis.X - v * axis.Y, u * axis.Y + v * axis.X);
    }

    private static void ValidateTab(TabPlacement tab)
    {
        if (!double.IsFinite(tab.Start) || !(tab.Width > 0 && double.IsFinite(tab.Width)))
            throw new ArgumentOutOfRangeException(nameof(tab));
        if (!(double.IsFinite(tab.End) && tab.Start < tab.End))
            throw new ArithmeticException("The tab endpoints cannot be represented.");
    }

    private static PlanarProfileRegion MakeOutline(ReadOnlySpan<Point2d> points)
    {
        var segments = ImmutableArray.CreateBuilder<PlanarProfileSegment>(points.Length);
        for (var i = 0; i < points.Length; i++)
        {
            var point = points[i];
            var next = points[(i + 1) % points.Length];
            if (!point.IsFinite || point == next)
                throw new ArithmeticException("An edge of the outline exceeds coordinate precision.");
            segments.Add(new ProfileLine(point, next));
        }
        return new(new PlanarProfileLoop(segments.MoveToImmutable()));
    }
}
