// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts RadialLaw in SolidCore's surface/procedural_sweep.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A piecewise linear displacement of a screw profile before each rotation.</summary>
/// <remarks>The first and last offsets extend as constants beyond their stations.</remarks>
public sealed class RadialSweepLaw
{
    private readonly double[] _angles;
    private readonly double[] _offsets;

    /// <summary>Creates an offset law along a fixed direction in the unrotated profile.</summary>
    /// <param name="direction">The finite nonzero displacement direction.</param>
    /// <param name="stations">One or more finite angle and offset pairs, in strictly increasing radians.</param>
    /// <exception cref="ArgumentException">The direction or stations are invalid, or a slope exceeds double precision.</exception>
    public RadialSweepLaw(Vector3d direction, ReadOnlySpan<(double Angle, double Offset)> stations)
    {
        if (!direction.TryNormalizeDirection(out var unit))
            throw new ArgumentException("An offset law needs a finite nonzero direction.", nameof(direction));
        if (stations.IsEmpty)
            throw new ArgumentException("An offset law needs at least one station.", nameof(stations));
        Direction = unit;
        _angles = new double[stations.Length];
        _offsets = new double[stations.Length];
        for (var i = 0; i < stations.Length; i++)
        {
            var (angle, offset) = stations[i];
            if (!double.IsFinite(angle) || !double.IsFinite(offset) ||
                i > 0 && (!(angle > _angles[i - 1]) || !double.IsFinite(angle - _angles[i - 1]) ||
                    !double.IsFinite((offset - _offsets[i - 1]) / (angle - _angles[i - 1]))))
                throw new ArgumentException("Stations require finite offsets and strictly increasing angles with finite slopes.", nameof(stations));
            _angles[i] = angle;
            _offsets[i] = offset;
        }
    }

    /// <summary>Gets the unit displacement direction before rotation.</summary>
    public Vector3d Direction { get; }

    /// <summary>Gets the angles in radians.</summary>
    public ReadOnlySpan<double> Angles => _angles;

    /// <summary>Gets the signed displacement at each station.</summary>
    public ReadOnlySpan<double> Offsets => _offsets;

    /// <summary>Reads the offset and its rate per radian, taking the given side at a station.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The angle is nonfinite.</exception>
    public (double Offset, double Slope) Evaluate(double angle, SplineKnotSide side = SplineKnotSide.Right)
    {
        if (!double.IsFinite(angle))
            throw new ArgumentOutOfRangeException(nameof(angle));
        var index = Array.BinarySearch(_angles, angle);
        var lower = index < 0 ? ~index - 1 : index - (side == SplineKnotSide.Left ? 1 : 0);
        if (lower < 0)
            return (_offsets[0], 0);
        if (lower >= _angles.Length - 1)
            return (_offsets[^1], 0);

        var span = _angles[lower + 1] - _angles[lower];
        var offset = index < 0
            ? double.Lerp(_offsets[lower], _offsets[lower + 1], (angle - _angles[lower]) / span)
            : _offsets[index];
        return (offset, (_offsets[lower + 1] - _offsets[lower]) / span);
    }

    // A form piece starts on or inside one law segment and ends at or before the next station.
    internal RoundedInterval GetOutgoingSlope(double angle)
    {
        var index = Array.BinarySearch(_angles, angle);
        var lower = index < 0 ? ~index - 1 : index;
        if (lower < 0 || lower >= _angles.Length - 1 || _offsets[lower + 1] == _offsets[lower])
            return default;
        return ((RoundedInterval)_offsets[lower + 1] - _offsets[lower]) /
            ((RoundedInterval)_angles[lower + 1] - _angles[lower]);
    }
}
