// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/blend/fillet_section/setback_station.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The equal setback and two support feet found for a chamfer chord at one edge station.</summary>
/// <param name="Setback">The shared setback distance in model units.</param>
/// <param name="FirstFoot">The foot on the first support.</param>
/// <param name="SecondFoot">The foot on the second support.</param>
public readonly record struct ChamferChordSetback(double Setback, ChamferSetbackFoot FirstFoot, ChamferSetbackFoot SecondFoot);

public static partial class ExactRoundBuilder
{
    /// <summary>Finds a local equal setback whose two support feet are separated by the requested chord.</summary>
    /// <param name="firstSupport">The first support surface.</param>
    /// <param name="secondSupport">The second support surface.</param>
    /// <param name="edge">The edge jet at the station. Only its position and first derivative are used.</param>
    /// <param name="edgeParameters">The support parameters at the edge station, in support order.</param>
    /// <param name="tangents">
    /// The unit tangents across the edge in support order, each pointing into its face.
    /// Use <see cref="TryGetChamferSetbackTangent"/> to compute them.
    /// </param>
    /// <param name="chord">The finite positive chord length in model units.</param>
    /// <param name="result">The shared setback and the two feet on success.</param>
    /// <returns>True when the local solve settles and the distance between the two feet grows with the setback.</returns>
    /// <exception cref="ArgumentNullException">Either support is null.</exception>
    /// <remarks>
    /// Newton's method starts with the setback for two straight sections and takes at most forty steps.
    /// This station solve tests the slope at the result. A separate enclosure is needed to prove uniqueness
    /// or certify an interval of stations. Exceptions from evaluating either support propagate to the caller.
    /// </remarks>
    public static bool TrySolveChamferChordSetback(ISurface3d firstSupport, ISurface3d secondSupport,
        CurveDerivatives3d edge, (Point2d First, Point2d Second) edgeParameters,
        (Vector3d First, Vector3d Second) tangents, double chord, out ChamferChordSetback result)
    {
        // SolidCore blend/fillet_section/setback_station.rs::chord_setback and chord_feet.
        const int maximumSteps = 40;
        const double stationStep = 1e-12;
        ArgumentNullException.ThrowIfNull(firstSupport);
        ArgumentNullException.ThrowIfNull(secondSupport);
        result = default;
        if (!(chord > 0 && double.IsFinite(chord)))
            return false;

        var halfAngle = 0.5 * Math.Acos(Math.Clamp(tangents.First.Dot(tangents.Second), -1, 1));
        var setback = chord / (2 * Math.Sin(halfAngle));
        if (!TryGetChamferSetbackSeed(firstSupport, edgeParameters.First, tangents.First, setback, out var firstSeed) ||
            !TryGetChamferSetbackSeed(secondSupport, edgeParameters.Second, tangents.Second, setback, out var secondSeed))
            return false;

        var chordSquared = chord * chord;
        for (var i = 0; i < maximumSteps; i++)
        {
            if (!TrySolveChamferChordFeet(firstSupport, secondSupport, edge, setback, (firstSeed, secondSeed), out var feet))
                return false;

            var gap = feet.First.Point.OffsetFrom(feet.Second.Point);
            var residual = gap.LengthSquared - chordSquared;
            var slope = 2 * gap.Dot(feet.First.SetbackDerivative.Subtract(feet.Second.SetbackDerivative));
            if (!(slope > 0 && double.IsFinite(slope)))
                return false;

            var step = residual / slope;
            setback -= step;
            if (!(setback > 0 && double.IsFinite(setback)))
                return false;

            firstSeed = feet.First.Parameters;
            secondSeed = feet.Second.Parameters;
            if (Math.Abs(step) > stationStep * (1 + setback))
                continue;

            if (!TrySolveChamferChordFeet(firstSupport, secondSupport, edge, setback, (firstSeed, secondSeed), out feet))
                return false;
            gap = feet.First.Point.OffsetFrom(feet.Second.Point);
            if (!(gap.Dot(feet.First.SetbackDerivative.Subtract(feet.Second.SetbackDerivative)) > 0))
                return false;

            result = new(setback, feet.First, feet.Second);
            return true;
        }

        return false;
    }

    private static bool TrySolveChamferChordFeet(ISurface3d firstSupport, ISurface3d secondSupport, CurveDerivatives3d edge,
        double setback, (Point2d First, Point2d Second) seeds, out (ChamferSetbackFoot First, ChamferSetbackFoot Second) feet)
    {
        feet = default;
        if (!TrySolveChamferSetbackFoot(firstSupport, edge, setback, seeds.First, out var first) ||
            !TrySolveChamferSetbackFoot(secondSupport, edge, setback, seeds.Second, out var second))
            return false;
        feet = (first, second);
        return true;
    }
}
