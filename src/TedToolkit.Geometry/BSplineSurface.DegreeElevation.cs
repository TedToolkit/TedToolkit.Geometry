// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmBSplineSurface::DegreeElevate and N_SrfElevateDegree in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Raises the U degree while preserving the surface in its active parameterization.</summary>
    /// <param name="targetDegree">The resulting U degree, at least the current U degree.</param>
    /// <returns>The elevated surface, or this instance when the U degree already matches.</returns>
    /// <remarks>Positive elevation clamps the active U endpoints and raises each interior U knot multiplicity by the degree increment.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The degree is too small or the resulting grid or knots exceed array capacity.</exception>
    /// <exception cref="ArithmeticException">The elevated controls or weights cannot be represented.</exception>
    public BSplineSurface ElevateDegreeU(int targetDegree) => ElevateDegree(alongU: true, targetDegree);

    /// <summary>Raises the V degree while preserving the surface in its active parameterization.</summary>
    /// <param name="targetDegree">The resulting V degree, at least the current V degree.</param>
    /// <returns>The elevated surface, or this instance when the V degree already matches.</returns>
    /// <remarks>Positive elevation clamps the active V endpoints and raises each interior V knot multiplicity by the degree increment.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The degree is too small or the resulting grid or knots exceed array capacity.</exception>
    /// <exception cref="ArithmeticException">The elevated controls or weights cannot be represented.</exception>
    public BSplineSurface ElevateDegreeV(int targetDegree) => ElevateDegree(alongU: false, targetDegree);

    private BSplineSurface ElevateDegree(bool alongU, int targetDegree)
    {
        var degree = alongU ? DegreeU : DegreeV;
        ArgumentOutOfRangeException.ThrowIfLessThan(targetDegree, degree);
        if (targetDegree == degree)
            return this;

        var knots = alongU ? _knotsU : _knotsV;
        var active = knots.AsSpan(degree, knots.Length - 2 * degree);
        var transverseCount = alongU ? ControlPointCountV : ControlPointCountU;
        ValidateElevationCapacity(active, degree, targetDegree, transverseCount);
        return EditControlLines(alongU, line => (line.ElevateDegree(targetDegree), null)).First!;
    }

    internal static void ValidateElevationCapacity(ReadOnlySpan<double> active, int degree, int targetDegree, int transverseCount)
    {
        var increment = targetDegree - degree;
        var knotCount = 2L * (targetDegree + 1L);
        for (var i = 1; i < active.Length - 1; i++)
        {
            var knot = active[i];
            if (knot > active[0] && knot < active[^1])
                knotCount += knot == active[i - 1] ? 1L : increment + 1L;
        }

        var controlCount = knotCount - targetDegree - 1;
        if (knotCount > Array.MaxLength || controlCount > Array.MaxLength / transverseCount)
            throw new ArgumentOutOfRangeException(nameof(targetDegree), "The elevated control grid or knot vector would be too large.");
    }
}
