// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts slot_prism and tab_prism in SolidCore's plate_contact.rs.

namespace TedToolkit.Geometry;

public static partial class TabSlotPlanner
{
    /// <summary>Extrudes a slot outline through the receiving plate and past both faces.</summary>
    /// <param name="outline">The slot outline expressed in the receiving contact frame.</param>
    /// <param name="receiving">The outward oriented receiving plane.</param>
    /// <param name="thickness">The finite positive plate thickness measured below that plane.</param>
    /// <param name="overshoot">The finite nonnegative extra tool length at each face.</param>
    /// <returns>The manifold slot-cutting prism.</returns>
    /// <exception cref="ArgumentNullException">The outline is null.</exception>
    /// <exception cref="ArgumentException">The outline, plane, thickness or overshoot is invalid.</exception>
    /// <exception cref="ArithmeticException">The extrusion cannot be represented.</exception>
    public static Brep CreateSlotCutter(PlanarProfileRegion outline, Plane3d receiving, double thickness, double overshoot)
    {
        ArgumentNullException.ThrowIfNull(outline);
        if (!(thickness > 0 && double.IsFinite(thickness)))
            throw new ArgumentOutOfRangeException(nameof(thickness));
        CheckNonnegative(overshoot, nameof(overshoot));
        var frame = PlateContactQueries.CreateContactFrame(receiving);
        return BrepPrimitives.CreateProfilePrism(outline, frame, -thickness - overshoot, overshoot);
    }

    /// <summary>Extrudes a tab outline from one face of the tab plate to its opposite face.</summary>
    /// <param name="outline">The tab's outline in longitudinal and depth coordinates.</param>
    /// <param name="receiving">The outward oriented receiving plane.</param>
    /// <param name="run">The finite unit direction of the strip in the receiving contact frame.</param>
    /// <param name="plateFaces">The finite, increasing face levels to the left of the strip's run.</param>
    /// <returns>The manifold tab solid.</returns>
    /// <exception cref="ArgumentNullException">The outline is null.</exception>
    /// <exception cref="ArgumentException">The outline, plane, strip direction or face levels are invalid.</exception>
    /// <exception cref="ArithmeticException">The extrusion cannot be represented.</exception>
    public static Brep CreateTabSolid(PlanarProfileRegion outline, Plane3d receiving, Vector2d run, ParameterInterval plateFaces)
    {
        ArgumentNullException.ThrowIfNull(outline);
        if (!(Math.Abs(double.Hypot(run.X, run.Y) - 1) <= 1e-9))
            throw new ArgumentOutOfRangeException(nameof(run));
        if (!(double.IsFinite(plateFaces.Min) && double.IsFinite(plateFaces.Max) && plateFaces.Min < plateFaces.Max))
            throw new ArgumentOutOfRangeException(nameof(plateFaces));
        var contact = PlateContactQueries.CreateContactFrame(receiving);
        var along = contact.XAxis.Scale(run.X).Add(contact.YAxis.Scale(run.Y));
        if (!Frame3d.TryCreate(contact.Origin, along, contact.ZAxis, out var frame))
            throw new ArgumentException("The tab extrusion frame is invalid.", nameof(run));

        // The profile normal points to the right of the run, while transverse levels increase to the left.
        return BrepPrimitives.CreateProfilePrism(outline, frame, -plateFaces.Max, -plateFaces.Min);
    }
}
