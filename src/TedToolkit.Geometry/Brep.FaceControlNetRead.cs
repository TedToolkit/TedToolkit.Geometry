// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/surface_cvs.rs::face_surface_net, face_edit_net,
// face_record_net, FaceNet::edit_refusal and net_of.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Why a face could not supply a control net within the requested point budget.</summary>
public enum FaceControlNetRefusal
{
    /// <summary>The face index is outside the body.</summary>
    NoFace,
    /// <summary>The face has no authored spline, or the requested exact conversion is unavailable.</summary>
    NotSpline,
    /// <summary>The whole control grid exceeds the requested limit.</summary>
    TooLarge,
    /// <summary>The support or its ties could not be read.</summary>
    Unreadable,
}

/// <summary>The first restriction on editing a readable face net.</summary>
public enum FaceControlNetEditRefusal
{
    /// <summary>The face uses less than its whole natural rectangle.</summary>
    Trimmed,
    /// <summary>At least one knot vector repeats over a period.</summary>
    Periodic,
    /// <summary>At least one knot vector lacks clamped ends.</summary>
    Unclamped,
}

/// <summary>The net over a face's entire support, or the diagnostic for a refused read.</summary>
/// <typeparam name="TSurface">The kernel spline or the portable spline record.</typeparam>
/// <param name="Face">The requested face ID.</param>
/// <param name="FaceCount">The number of faces available.</param>
/// <param name="MaxPoints">The requested limit on the product of the two grid dimensions.</param>
/// <param name="Kind">The original support kind, or null when there is no face.</param>
/// <param name="PointCount">The grid size on success or a size refusal, otherwise zero.</param>
/// <param name="Refusal">The read refusal, or null when the net was read.</param>
/// <param name="Surface">The whole spline form on success. V varies fastest in the control array.</param>
public sealed record FaceControlNetRead<TSurface>(BrepFaceId Face, int FaceCount, int MaxPoints, string? Kind,
    int PointCount, FaceControlNetRefusal? Refusal, TSurface? Surface) where TSurface : class
{
    /// <summary>Gets whether the net stores a weight for each point.</summary>
    public bool Rational { get; init; }

    /// <summary>Gets whether the face is trimmed on the returned support.</summary>
    public bool Trimmed { get; init; }

    /// <summary>Gets whether the first shell use follows the natural normal, or null after conversion or without a use.</summary>
    public bool? SameSense { get; init; }

    /// <summary>Gets the knot directions clamped at both ends.</summary>
    public SurfaceSeamDirections Clamped { get; init; }

    /// <summary>Gets the directions with periodic knot vectors, independently of geometric closure.</summary>
    public SurfaceSeamDirections Periodic { get; init; }

    /// <summary>Gets the seam and pole groups that move together at the body tolerance.</summary>
    public ImmutableArray<ImmutableArray<SurfaceControlPointIndex>> Ties { get; init; } = [];

    /// <summary>Gets the trim or knot restriction on a successful read. Seam and neighbor checks happen when editing.</summary>
    public FaceControlNetEditRefusal? EditRefusal => Surface is null ? null :
        Trimmed ? FaceControlNetEditRefusal.Trimmed :
        Periodic != SurfaceSeamDirections.None ? FaceControlNetEditRefusal.Periodic :
        Clamped != SurfaceSeamDirections.Both ? FaceControlNetEditRefusal.Unclamped : null;
}

public sealed partial class Brep
{
    /// <summary>Reads the authored spline behind a face, optionally preparing an exact editable form.</summary>
    /// <param name="face">The face ID in the current snapshot.</param>
    /// <param name="maxPoints">An inclusive nonnegative limit on the total number of control points.</param>
    /// <param name="convertToFreeform">Allows a planar boundary patch or the exact form of a supported analytic face.</param>
    /// <returns>The original net even when trimmed, or a refusal with the face, kind or size that stopped the read.</returns>
    /// <remarks>Conversion is tried only when the face has no authored spline. The converted net has no
    /// shell sense of its own. The read leaves the face and its analytic definition intact.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The point budget is negative.</exception>
    public FaceControlNetRead<BSplineSurface> ReadFaceControlNet(BrepFaceId face, int maxPoints, bool convertToFreeform = false)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maxPoints);
        if (face.Index < 0 || face.Index >= _faces.Length)
            return new(face, _faces.Length, maxPoints, null, 0, FaceControlNetRefusal.NoFace, null);

        var source = _faces[face.Index];
        var kind = ControlSupportKind(source);
        var converted = kind is not ("spline" or "rational_spline");
        var surface = source.NurbsForm;
        if (converted)
        {
            if (!convertToFreeform || source.ProceduralBlend is not null || source.ProceduralSweep is not null ||
                source.DraftedSurface is not null)
                return Refuse(FaceControlNetRefusal.NotSpline);
            try
            {
                surface = CreateEditableControlSheet(face).GetFace(new(0)).NurbsForm;
            }
            catch (Exception error) when (error is NotSupportedException or ArgumentException or ArithmeticException)
            {
                return Refuse(FaceControlNetRefusal.NotSpline);
            }
        }

        var count = surface.ControlPoints.Length;
        if (count > maxPoints)
            return Refuse(FaceControlNetRefusal.TooLarge, count);
        try
        {
            var clamped = SurfaceSeamDirections.None;
            var periodic = SurfaceSeamDirections.None;
            ReadEndKnots(surface.KnotsU, surface.DegreeU, SurfaceSeamDirections.U);
            ReadEndKnots(surface.KnotsV, surface.DegreeV, SurfaceSeamDirections.V);
            return new(face, _faces.Length, maxPoints, kind, count, null, surface)
            {
                Rational = !surface.Weights.IsEmpty,
                Trimmed = !converted && HasControlNetTrim(source),
                SameSense = converted ? null : ReadFirstSense(),
                Clamped = clamped,
                Periodic = periodic,
                Ties = surface.GetTiedControlPoints(Tolerance),
            };

            void ReadEndKnots(ReadOnlySpan<double> knots, int degree, SurfaceSeamDirections axis)
            {
                if (knots[0] == knots[degree] && knots[^1] == knots[^(degree + 1)])
                    clamped |= axis;
                if (SplineKnots.IsPeriodic(knots, degree))
                    periodic |= axis;
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return Refuse(FaceControlNetRefusal.Unreadable);
        }

        FaceControlNetRead<BSplineSurface> Refuse(FaceControlNetRefusal reason, int total = 0) =>
            new(face, _faces.Length, maxPoints, kind, total, reason, null);

        bool? ReadFirstSense()
        {
            foreach (var shell in Shells)
                foreach (var use in shell.AuthoredFaces)
                    if (use.Face == face)
                        return !use.IsReversed;
            return null;
        }
    }

    private static string ControlSupportKind(BrepFace face)
    {
        if (face.Plane is not null)
            return "plane";
        if (face.ProceduralBlend is not null)
            return "blend";
        if (face.ProceduralSweep is not null || face.DraftedSurface is not null)
            return "sweep";
        return face.SurfaceLabel switch
        {
            CylinderFaceLabel => "cylinder",
            ConeFaceLabel => "cone",
            SphereFaceLabel => "sphere",
            TorusFaceLabel => "torus",
            RevolutionFaceLabel => "revolution",
            BallPatchLabel => "ball_patch",
            LinearExtrusionFaceLabel => "sweep",
            null => face.NurbsForm.Weights.IsEmpty ? "spline" : "rational_spline",
            _ => "blend",
        };
    }

    // surface_cvs.rs::untrimmed_face tests side membership, not the number of
    // trim pieces per side. Reading also permits non-editable nets and knots.
    private bool HasControlNetTrim(BrepFace face)
    {
        var box = face.NurbsForm.ActiveSurfaceBounds;
        if (face.Surface.ActiveSurfaceBounds != box || face.Loops.Length != 1)
            return true;
        var loop = GetLoop(face.Loops[0]);
        for (var i = 0; i < loop.TrimCount; i++)
        {
            if (loop.GetTrim(i).ParameterCurve is not { } curve)
                return true;
            try
            {
                var uv = ReadPolynomialSplineSheetTrim(curve, new(curve.DomainStart, curve.DomainEnd));
                var points = uv.ControlPoints;
                var first = points[0];
                var alongU = first.Y == box.Min.Y || first.Y == box.Max.Y;
                var alongV = first.X == box.Min.X || first.X == box.Max.X;
                foreach (var p in points)
                {
                    alongU &= p.Y == first.Y;
                    alongV &= p.X == first.X;
                }
                if (!alongU && !alongV)
                    return true;
            }
            catch (NotSupportedException)
            {
                return true;
            }
        }
        return false;
    }
}
