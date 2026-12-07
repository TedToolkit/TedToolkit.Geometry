// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_PROJECTED_TANGENCY in SmCurve::GlobalCurveSolve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A line tangent to two orthogonally projected traces.</summary>
/// <param name="FirstParameters">A point or an interval of contact on the first spline.</param>
/// <param name="SecondParameters">A point or an interval of contact on the second spline.</param>
/// <param name="Witness">An original spatial point pair with distinct projected positions.</param>
/// <param name="Direction">The unit direction from the first projected witness toward the second.</param>
/// <param name="Residual">The larger perpendicular distance from either projected witness to the tangent line through the other.</param>
public readonly record struct ProjectedBitangent(ParameterInterval FirstParameters, ParameterInterval SecondParameters,
    CurvePairWitness Witness, Vector3d Direction, double Residual)
{
    /// <summary>Gets whether at least one contact is an interval on a straight projected trace.</summary>
    public bool IsRange => FirstParameters.Length > 0 || SecondParameters.Length > 0;
}

public sealed partial class BSplineCurve
{
    /// <summary>Finds common tangent lines of two bounded spline traces in an orthogonal projection.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="projection">An orthogonal plane with a finite origin and a finite nonzero normal.</param>
    /// <param name="distanceTolerance">The finite nonnegative minimum separation of the projected witnesses in model units.</param>
    /// <param name="interval">A closed interval on this spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the other spline, or null for its natural domain.</param>
    /// <returns>Contact pairs and straight contact spans ordered by their first and second parameters.</returns>
    /// <remarks>
    /// Projected spans that collapse to a point contribute no tangent. A stationary parameter uses
    /// a one-sided limiting tangent. On a shared supporting line, parameters in the two contact
    /// intervals vary independently. The witness separates the projected points even if the intervals overlap.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentException">The projection is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public ProjectedBitangent[] FindProjectedBitangents(BSplineCurve other, PlaneProjection3d projection,
        double distanceTolerance = 1e-9, ParameterInterval? interval = null, ParameterInterval? otherInterval = null)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
        var a = ValidatePairInterval(this, interval, nameof(interval));
        var b = ValidatePairInterval(other, otherInterval, nameof(otherInterval));
        return new ProjectedBitangentSearch(this, other, GetPointQueryNormal(projection), distanceTolerance).Run(a, b);
    }
}
