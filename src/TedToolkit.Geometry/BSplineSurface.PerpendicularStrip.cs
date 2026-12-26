// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore eval/surface.rs::straight_square_to and SolidCraft kernel-solidcore/src/
// surface_extend.rs::law_rulings and surface_ruled.rs::{Rulings::at,Field::ruling,Sampled::of,affine}.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Checks for a straight spline ruling perpendicular to an edge tangent at one station.</summary>
    /// <param name="u">The U coordinate within the active chart.</param>
    /// <param name="v">The V coordinate within the active chart.</param>
    /// <param name="along">The edge tangent in space.</param>
    /// <param name="tilt">The maximum absolute dot product between the two unit directions.</param>
    /// <returns>True when a single linear span supplies the cross-edge direction within the requested tilt.</returns>
    /// <remarks>The V ruling takes precedence when both directions are single linear spans.
    /// A curved span can have zero curvature at this station and still bend beyond the edge.</remarks>
    public bool IsStraightAcross(double u, double v, Vector3d along, double tilt)
    {
        if (!TryStripUnit(along, out var tangent) || !(u >= DomainU.Start && u <= DomainU.End &&
            v >= DomainV.Start && v <= DomainV.End))
            return false;
        try
        {
            var (_, du, dv) = EvaluateWithDerivatives(u, v);
            var ruling = DegreeV == 1 && ControlPointCountV == 2 ? dv :
                DegreeU == 1 && ControlPointCountU == 2 ? du : default;
            return TryStripUnit(ruling, out var unit) && Math.Abs(tangent.Dot(unit)) <= tilt;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Builds a ruled strip along a boundary whose sampled rulings give a single translation.</summary>
    /// <param name="side">One untrimmed side of the parameter rectangle.</param>
    /// <param name="distance">The positive ruling length in model units, below one million.</param>
    /// <param name="radians">Signed angle from the outward tangent toward the U × V normal.
    /// Zero runs off flat. A positive or negative right angle follows or opposes the normal.</param>
    /// <param name="bodySize">The owning body's finite nonnegative size for the ruling agreement tolerance.</param>
    /// <returns>A separate strip with the edge's increasing parameter along U and the ruling along V from zero to one.</returns>
    /// <remarks>Sixteen stations decide translation using the model and ruling lengths.
    /// Changing directions can require a radial map or a fitted far curve.
    /// The strip starts on the original edge and can be joined to the source separately.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A side, length, angle or size is invalid.</exception>
    /// <exception cref="NotSupportedException">The rulings require another construction or a regular frame is unavailable.</exception>
    /// <exception cref="ArithmeticException">The boundary cannot be evaluated or the translated curve folds.</exception>
    public BSplineSurface CreateTranslatedExtensionStrip(SurfaceBoundarySides side, double distance, double radians, double bodySize)
    {
        if (!double.IsFinite(distance) || distance <= 0 || distance >= 1e6)
            throw new ArgumentOutOfRangeException(nameof(distance));
        var angle = RuledStripGeometry.GetRulingAngle(radians) ?? throw new ArgumentOutOfRangeException(nameof(radians));
        if (!double.IsFinite(bodySize) || bodySize < 0)
            throw new ArgumentOutOfRangeException(nameof(bodySize));

        var (fixedU, parameter, faceLeft) = side switch
        {
            SurfaceBoundarySides.MinimumU => (true, DomainU.Start, false),
            SurfaceBoundarySides.MaximumU => (true, DomainU.End, true),
            SurfaceBoundarySides.MinimumV => (false, DomainV.Start, true),
            SurfaceBoundarySides.MaximumV => (false, DomainV.End, false),
            _ => throw new ArgumentOutOfRangeException(nameof(side)),
        };
        var edge = fixedU ? CreateIsoCurveAtU(parameter) : CreateIsoCurveAtV(parameter);
        var (sine, cosine) = Math.SinCos(angle);
        var tolerance = 1e-9 * (1 + bodySize + distance);
        const int samples = 16;
        var first = ReadRuling(edge.DomainStart);
        for (var i = 1; i < samples; i++)
        {
            var direction = ReadRuling(Station((double)i / (samples - 1)));
            if (Math.Sqrt(direction.Subtract(first).LengthSquared) * distance > tolerance)
                throw new NotSupportedException("The far edge requires a varying displacement.");
        }

        var strip = CreateCrossBoundaryDerivativeStrip(edge, first.Scale(distance), SurfaceBoundarySides.MinimumV);
        var far = strip.CreateIsoCurveAtV(1);
        if (RuledStripGeometry.HasSampledFold(f =>
            {
                var t = Station(f);
                return (edge.EvaluateWithDerivative(t).Derivative, far.EvaluateWithDerivative(t).Derivative);
            }) != false)
            throw new ArithmeticException("The far edge stops or runs backward along the source edge.");
        return strip;

        double Station(double fraction) => edge.DomainStart + (edge.DomainEnd - edge.DomainStart) * fraction;

        Vector3d ReadRuling(double t)
        {
            var (_, du, dv) = fixedU ? EvaluateWithDerivatives(parameter, t) : EvaluateWithDerivatives(t, parameter);
            if (!TryStripUnit(edge.EvaluateWithDerivative(t).Derivative, out var tangent) ||
                !TryStripUnit(du.Cross(dv), out var normal))
                throw new NotSupportedException("The boundary requires a regular tangent and surface normal.");
            if (!TryStripUnit(faceLeft ? tangent.Cross(normal) : normal.Cross(tangent), out var outward))
                throw new NotSupportedException("The boundary has no outward direction.");

            // Project the reference normal off the edge before choosing the outward turn.
            if (!TryStripUnit(normal.Subtract(tangent.Scale(normal.Dot(tangent))), out var reference))
                throw new NotSupportedException("The surface normal runs along the boundary.");
            var turn = tangent.Cross(reference);
            if (turn.Dot(outward.Add(normal)) < 0)
                turn = turn.Scale(-1);
            var ruling = reference.Scale(cosine).Add(turn.Scale(sine));
            if (Math.Sqrt(ruling.Cross(tangent).LengthSquared) < 1e-6)
                throw new NotSupportedException("The ruling runs along the boundary.");
            return ruling;
        }
    }

    // SolidCore eval/vec.rs and solidcore-nurbs/plan/vec.rs::normalized.
    private static bool TryStripUnit(Vector3d vector, out Vector3d unit)
    {
        var length = Math.Sqrt(vector.LengthSquared);
        unit = default;
        if (!(length > 1e-9 && double.IsFinite(length)))
            return false;
        unit = vector.Divide(length);
        return true;
    }
}
