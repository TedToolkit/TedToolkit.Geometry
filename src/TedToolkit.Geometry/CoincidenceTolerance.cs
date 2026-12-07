// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the contact and coincidence tolerance rules in SolidCore's geom/tol.rs.

namespace TedToolkit.Geometry;

/// <summary>Compares contact and coincidence distances with model tolerance and floating-point allowance.</summary>
public static class CoincidenceTolerance
{
    private const double ThirtyTwoRoundings = 3.5527136788005009e-15;
    private const double CopyRoundoffFactor = ThirtyTwoRoundings / (1 - ThirtyTwoRoundings);

    /// <summary>Checks a distance against the contact tolerance with allowance for independently computed geometry.</summary>
    /// <param name="distance">The measured distance.</param>
    /// <param name="contactTolerance">The contact tolerance in model units.</param>
    /// <param name="coordinateMagnitude">The largest absolute coordinate of either geometric witness.</param>
    /// <returns>Whether the distance lies within the contact tolerance and rounding allowance.</returns>
    public static bool IsWithinContact(double distance, double contactTolerance, double coordinateMagnitude) =>
        distance <= contactTolerance + CopyRoundoffFactor * Math.Abs(coordinateMagnitude);

    /// <summary>Gets the coincidence distance using the larger of the contact tolerance and the two object tolerances.</summary>
    /// <param name="firstTolerance">The first object's tolerance.</param>
    /// <param name="secondTolerance">The second object's tolerance.</param>
    /// <param name="coordinateMagnitude">The largest absolute coordinate of either geometric witness.</param>
    /// <param name="contactTolerance">The minimum tolerance for a contact.</param>
    /// <returns>The maximum coincidence distance including rounding allowance, or NaN if a tolerance or magnitude is NaN.</returns>
    public static double GetReach(double firstTolerance, double secondTolerance, double coordinateMagnitude,
        double contactTolerance = Brep.DefaultTolerance) =>
        Math.Max(contactTolerance, Math.Max(firstTolerance, secondTolerance)) +
        CopyRoundoffFactor * Math.Abs(coordinateMagnitude);

    /// <summary>Checks the distance between objects against the shared coincidence rule.</summary>
    /// <param name="distance">The measured distance in model units.</param>
    /// <param name="firstTolerance">The first object's tolerance.</param>
    /// <param name="secondTolerance">The second object's tolerance.</param>
    /// <param name="coordinateMagnitude">The largest absolute coordinate of either geometric witness.</param>
    /// <param name="contactTolerance">The minimum tolerance for a contact.</param>
    /// <returns>Whether the distance is within the coincidence reach.</returns>
    public static bool IsWithinCoincidence(double distance, double firstTolerance, double secondTolerance,
        double coordinateMagnitude, double contactTolerance = Brep.DefaultTolerance) =>
        distance <= GetReach(firstTolerance, secondTolerance, coordinateMagnitude, contactTolerance);
}
