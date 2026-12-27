// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/surface_extend.rs::law_up_to_tools and
// solidcore-ops/src/ruled_strip.rs::up_to_target for a single stopping plane.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Extends a free spline-sheet side to the first crossing of a plane along every ruling.</summary>
    /// <param name="edge">The complete free side of the source chart.</param>
    /// <param name="radians">Tilt from the outward tangent toward the primary side's normal, from −π/2 to π/2.</param>
    /// <param name="target">A finite plane with a unit normal in either orientation.</param>
    /// <param name="cancellationToken">Cancels the reach search, strip construction and sewing.</param>
    /// <returns>The original face and its extension, sewn along the selected edge.</returns>
    /// <remarks>The plane can cross the source. Only the new strip stops at it. The initial reach is
    /// 50 times the corner-box diagonal, with a minimum size of 1e−6 before scaling. The stop must be
    /// strictly inside a constructible strip. Parallel rulings admit different lengths along the edge,
    /// including along rational spline boundaries. For varying directions, the complete fitted field
    /// must admit one common transverse parameter within model tolerance.
    /// Ruling fits and folds have the station checks of <see cref="BSplineSurface.CreateExtensionStrip"/>.</remarks>
    /// <exception cref="ArgumentException">The plane is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge, angle or probe length is invalid.</exception>
    /// <exception cref="NotSupportedException">The source, seam or plane crossing is unsupported or the target is missed.</exception>
    /// <exception cref="ArithmeticException">No strip reaching the plane can be built before a fold.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepSheetStripExtension ExtendSheetByLawStripToPlane(BrepEdgeId edge, double radians, Plane3d target,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!target.IsValid)
            throw new ArgumentException("The target requires a finite origin and a unit normal.", nameof(target));
        var (surface, side, size) = ReadSheetStripInput(edge);
        var angle = _faces[0].FirstSideIsReversed ? -radians : radians;

        // A plane on the far edge does not cut the strip. Start long and seek
        // a strict crossing between the last miss and the first folded strip.
        var reach = 50 * Math.Max(size, 1e-6);
        var folded = 0d;
        for (var i = 0; i < 60; i++)
        {
            if (Probe(reach) is { } result)
                return result;
            if (folded > reach)
            {
                for (var step = 0; step < 24; step++)
                {
                    var middle = (reach + folded) * .5;
                    if (Probe(middle) is { } hit)
                        return hit;
                    if (folded != middle)
                        reach = middle;
                }
                break;
            }
            if (folded == 0)
                throw new NotSupportedException("The strip never reaches the plane along the complete edge.");
            reach *= .5;
        }

        throw new ArithmeticException("The strip would fold over itself before it reaches the plane.");

        BrepSheetStripExtension? Probe(double length)
        {
            cancellationToken.ThrowIfCancellationRequested();
            BSplineSurface strip;
            try
            {
                strip = surface.CreateExtensionStrip(side.Side, length, angle, size, cancellationToken);
            }
            catch (ArithmeticException)
            {
                folded = length;
                return null;
            }

            var poles = strip.ControlPoints;
            var start = target.Origin.OffsetFrom(poles[0]).Dot(target.Normal);
            var shift = poles[1].OffsetFrom(poles[0]);
            var fraction = start / shift.Dot(target.Normal);
            var margin = 2 * RuledStripGeometry.GetFarEdgeTolerance(size, length);
            var uniform = true;

            // Each positive U weight is shared by the two rows. At a common V,
            // the signed plane error is a convex combination of the pole errors.
            // The common start side also rules out an earlier crossing.
            for (var i = 0; i < poles.Length; i += 2)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var gap = target.Origin.OffsetFrom(poles[i]).Dot(target.Normal);
                var advance = poles[i + 1].OffsetFrom(poles[i]).Dot(target.Normal);
                var hit = gap / advance;
                if (!(Math.CopySign(1, start) * gap > Tolerance && hit > 0 && hit < 1 && length * (1 - hit) > margin))
                    return null;
                uniform &= Math.Abs(hit - fraction) * length <= Tolerance;
            }
            return uniform ? Stop(fraction * length) : Project(strip, shift);
        }

        BrepSheetStripExtension Project(BSplineSurface strip, Vector3d shift)
        {
            // For a translation P(u) + v D, projecting onto the plane along D
            // is affine in P. It commutes with rational evaluation. Keep the
            // paired weights and U knots so both rows run on the seam clock.
            var advance = shift.Dot(target.Normal);
            // An error E in D perturbs the stop by v(E - D (E·n)/(D·n)).
            // Allow only model-space rounding, including at grazing incidence.
            var amplification = 1 + shift.Length / Math.Abs(advance);
            var net = strip.ControlPoints.ToArray();
            for (var i = 0; i < net.Length; i += 2)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var origin = net[i];
                var delta = net[i + 1].OffsetFrom(origin);
                var v = target.Origin.OffsetFrom(origin).Dot(target.Normal) / advance;
                // Positive weights bound the projected station by the control
                // stations. Check displacement, not just its normal component:
                // projecting independent far poles would distort a turning strip.
                if (!(v > 0 && v < 1 && delta.Subtract(shift).Length * amplification <= Tolerance))
                    throw new NotSupportedException("A varying-length cut requires parallel translated rulings.");
                net[i + 1] = origin.Along(shift, v);
                if (!target.Contains(net[i + 1], Tolerance))
                    throw new NotSupportedException("The projected edge cannot be resolved on the plane.");
            }
            var clipped = BSplineSurface.FromControlNet(strip.DegreeU, strip.DegreeV, net,
                strip.KnotsU, strip.KnotsV, strip.Weights);
            return SewSheetStrip(edge, side, clipped, usePiecewiseSplineProof: true, cancellationToken);
        }

        BrepSheetStripExtension Stop(double distance)
        {
            // Reuse the distance route to retain edge history, clocks and
            // tolerance. A length-dependent refit must still end on the plane.
            var result = ExtendSheetByLawStrip(edge, distance, radians, cancellationToken);
            var far = result.Body.GetFace(result.GeneratedFace).NurbsForm.ControlPoints;
            for (var i = 1; i < far.Length; i += 2)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!target.Contains(far[i], Tolerance))
                    throw new NotSupportedException("The entire fitted far edge must lie on the plane within tolerance.");
            }
            return result;
        }
    }
}
