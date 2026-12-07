// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts update_solution_objects in SolidCore's topology/trimming_tools/curve_loops.rs.

namespace TedToolkit.Geometry;

/// <summary>A trim intersection's reference to a boundary curve and its original curve parameter.</summary>
public readonly record struct TrimCurveContact(int CurveIndex, double Parameter);

public sealed partial class TrimCurveLoops
{
    /// <summary>Updates the curve indices of contacts after splitting a trim curve in its original parameterization.</summary>
    /// <param name="contacts">The contacts in caller order.</param>
    /// <param name="retainedIndex">The curve index that keeps the original identity.</param>
    /// <param name="retained">The piece that remains associated with the original identity.</param>
    /// <param name="additionalIndex">The index assigned to the additional piece.</param>
    /// <param name="additional">The additional piece with parameters in the original chart.</param>
    /// <param name="tolerance">The nonnegative distance used to map contact tolerance into curve parameters.</param>
    /// <returns>The updated contacts in the same order, with their parameters preserved.</returns>
    /// <remarks>A contact moves only if its parameter is outside the retained interval by more than the
    /// mapped tolerance and within that tolerance of the additional interval. At a near-zero tangent the
    /// parameter tolerance is one hundredth of the retained interval's length.</remarks>
    /// <exception cref="ArgumentException">A piece has no positive finite domain, or a contact on the retained piece has a nonfinite parameter.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The curve indices are invalid or the tolerance is invalid.</exception>
    public static TrimCurveContact[] ReassignSplitContacts(ReadOnlySpan<TrimCurveContact> contacts,
        int retainedIndex, ICurve3d retained, int additionalIndex, ICurve3d additional,
        double tolerance = Brep.DefaultTolerance)
    {
        ArgumentNullException.ThrowIfNull(retained);
        ArgumentNullException.ThrowIfNull(additional);
        if (retainedIndex < 0)
            throw new ArgumentOutOfRangeException(nameof(retainedIndex));
        if (additionalIndex < 0 || additionalIndex == retainedIndex)
            throw new ArgumentOutOfRangeException(nameof(additionalIndex));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var oldDomain = RequireDomain(retained, nameof(retained));
        var newDomain = RequireDomain(additional, nameof(additional));
        var output = contacts.ToArray();
        for (var i = 0; i < output.Length; i++)
        {
            var contact = output[i];
            if (contact.CurveIndex != retainedIndex)
                continue;
            if (!double.IsFinite(contact.Parameter))
                throw new ArgumentException("A contact on the retained piece requires a finite parameter.", nameof(contacts));
            if (oldDomain.Contains(contact.Parameter))
                continue;

            var parameter = Math.Clamp(contact.Parameter, oldDomain.Min, oldDomain.Max);
            var speed = retained.EvaluateJet(parameter, SplineKnotSide.Left).FirstDerivative.Length;
            var allowance = speed < 1e-12 ? oldDomain.Length / 100 : tolerance / speed;
            if (!oldDomain.Contains(contact.Parameter, allowance) && newDomain.Contains(contact.Parameter, allowance))
                output[i] = contact with { CurveIndex = additionalIndex };
        }
        return output;

        static ParameterInterval RequireDomain(ICurve3d curve, string name)
        {
            if (!(curve.DomainStart < curve.DomainEnd && double.IsFinite(curve.DomainEnd - curve.DomainStart)))
                throw new ArgumentException("A curve piece requires a positive finite domain.", name);
            return new(curve.DomainStart, curve.DomainEnd);
        }
    }
}
