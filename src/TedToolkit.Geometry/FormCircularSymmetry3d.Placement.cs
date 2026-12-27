// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/forms_prototype/symmetry.rs::make_circular and
// engine/src/cmd/forms_prototype.rs::make_circular for resolved model axes.

namespace TedToolkit.Geometry;

public sealed partial class FormCircularSymmetry3d
{
    /// <summary>Repeats a component-local cage around an axis selected in model coordinates.</summary>
    /// <param name="cage">The original unrefined control cage in its own frame.</param>
    /// <param name="placement">Placement of the Form in the model, including its enclosing occurrence.</param>
    /// <param name="axisPoint">A point on the displayed axis, in model coordinates.</param>
    /// <param name="axisDirection">The direction of the displayed axis in the same coordinates.</param>
    /// <param name="sectors">Number of equal turns from two through 64.</param>
    /// <param name="projection">Edited controls and sector correspondence in the original Form frame.</param>
    /// <param name="refusal">Additional information about the first refusal.</param>
    /// <param name="sectorControl">Local station to retain, or null to average the sectors.</param>
    /// <param name="tolerance">Movement threshold for the report, in millimetres.</param>
    /// <returns>The status returned by the local circular projection.</returns>
    /// <remarks>Resolve a named or cylindrical axis in the owning component first. Use that component's
    /// placement for the axis and the edited Form's placement for the cage. They can differ.</remarks>
    public static FormCircularProjectionStatus ProjectPlaced(FormControlCage3d cage, Frame3d placement,
        Point3d axisPoint, Vector3d axisDirection, int sectors, out FormCircularProjection3d? projection,
        out FormCircularRefusal refusal, int? sectorControl = null, double tolerance = .01)
    {
        ArgumentNullException.ThrowIfNull(cage);
        if (!placement.IsValid() || !placement.Origin.IsFinite)
        {
            projection = null;
            refusal = default;
            return FormCircularProjectionStatus.InvalidInput;
        }
        return Project(cage, placement.ToLocal(axisPoint), placement.ToLocal(axisDirection), sectors,
            out projection, out refusal, sectorControl, tolerance);
    }
}
